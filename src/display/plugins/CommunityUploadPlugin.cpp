#include "CommunityUploadPlugin.h"

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <ArduinoJson.h>
#include <EspressoRLCore.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <algorithm>
#include <cmath>
#include <display/core/AutoTuning.h>
#include <display/core/Controller.h>
#include <display/core/EpochTime.h>
#include <display/core/PluginManager.h>
#include <display/core/StorageCoordinator.h>
#include <display/plugins/autotuning/AutoTuningTasteGoalJson.h>
#include <display/plugins/autotuning/local/LocalAutoTuningFiles.h>
#include <display/plugins/community/CommunityPayloadValidator.h>
#include <display/plugins/community/SupabaseDirectClient.h>
#include <display/util/AtomicFile.h>
#include <display/util/LittleFSUtil.h>
#include <display/util/PsramAllocator.h>
#include <display/util/PsramStlAllocator.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <string>
#include <vector>

namespace {

constexpr const char *LOG_TAG = "CommunityUpload";
constexpr const char *PENDING_INSTALL_ID = "__pending_install__";
constexpr const char *PRIOR_DIR = "/rll";
constexpr const char *PRIOR_ARTIFACT_PATH = "/rll/h3.bin";
constexpr std::uint32_t CLOUD_SYNC_STACK_BYTES = 8192u;
constexpr std::uint32_t IDLE_POLL_INTERVAL_MS = 5000u;
constexpr std::uint32_t STATUS_REFRESH_INTERVAL_MS = 20000u;
constexpr std::uint32_t INITIAL_PRIOR_DELAY_MS = 45000u;
constexpr std::int64_t PRIOR_CHECK_INTERVAL_S = 24LL * 3600LL;
constexpr std::int64_t PRIOR_ERROR_RETRY_S = 3600LL;
constexpr std::size_t MAX_UPLOADS_PER_PASS = 8u;
constexpr std::size_t MAX_FIXED_CADENCE_STEPS = 500u;

float clampFinite(float value, float lo, float hi, float fallback) {
    if (!std::isfinite(value)) {
        return fallback;
    }
    return std::clamp(value, lo, hi);
}

float roundN(float value, float scale) { return std::round(value * scale) / scale; }

float selectBeverageFlowGS(AutoTuning::ShotSample const &s) {
    return std::max(0.0f, EspressoRL::selectBeverageFlowGS(s.measuredFlow, s.flow, 0.0f));
}

bool isValidSha256Hex(std::string const &value) {
    if (value.size() != 64u) {
        return false;
    }
    for (char c : value) {
        const bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
        if (!ok) {
            return false;
        }
    }
    return true;
}

std::string maybePseudonymize(const String &installId, const char *ns, std::string const &raw) {
    if (raw.empty()) {
        return "";
    }
    if (installId.isEmpty() || installId == PENDING_INSTALL_ID) {
        return raw;
    }
    return EspressoRL::pseudonymizeUploadIdentifier(installId.c_str(), ns, raw);
}

std::int64_t retryBackoffSeconds(int attemptCount) {
    const int shift = std::clamp(attemptCount, 0, 6);
    return std::min<std::int64_t>(3600LL, 60LL << shift);
}

void stripDisallowedFreeText(JsonObject obj) {
    static constexpr const char *DISALLOWED[] = {
        "profile_label", "final_phase_name", "reference_label", "reason", "apply_error",
    };
    for (const char *key : DISALLOWED) {
        obj.remove(key);
    }
}

void coarsenKnownTimestamps(JsonObject obj) {
    static constexpr const char *TS_KEYS[] = {
        "timestamp",  "created_at", "updated_at", "expires_at",    "accepted_at",
        "ignored_at", "edited_at",  "used_at",    "superseded_at", "apply_acknowledged_at",
    };
    for (const char *key : TS_KEYS) {
        JsonVariant v = obj[key];
        if (!v.isNull() && !v.is<bool>() && v.is<std::int64_t>()) {
            obj[key] = EspressoRL::coarsenUploadTimestamp(v.as<std::int64_t>());
        }
    }
}

std::uint8_t pumpModeInt(AutoTuning::PumpTargetMode mode) {
    switch (mode) {
    case AutoTuning::PumpTargetMode::Pressure:
        return 1u;
    case AutoTuning::PumpTargetMode::Flow:
        return 2u;
    case AutoTuning::PumpTargetMode::Simple:
    default:
        return 0u;
    }
}

} // namespace

void CommunityUploadPlugin::setup(Controller *ctrl, PluginManager *pm) {
    controller = ctrl;
    pluginManager = pm;
    bootMs_ = millis();
    backlog.begin();
    backlog.recover();
    if (controller != nullptr) {
        controller->setCommunityUploadPort(this);
    }
    const auto stats = backlog.stats();
    hasWorkHint_.store(stats.pending > 0 || stats.failed > 0, std::memory_order_release);

    if (pluginManager != nullptr) {
        pluginManager->on("ota:update:start", [this](Event const &) { otaBusy_.store(true, std::memory_order_release); });
        pluginManager->on("ota:update:end", [this](Event const &) { otaBusy_.store(false, std::memory_order_release); });
        pluginManager->on("ota:check:start", [this](Event const &) { otaBusy_.store(true, std::memory_order_release); });
        pluginManager->on("ota:check:end", [this](Event const &) { otaBusy_.store(false, std::memory_order_release); });
        auto onConfigOrNet = [this](Event const &) {
            if (isOnBoardSelected()) {
                nextSyncAllowedMs_.store(0u, std::memory_order_release);
                syncRequested_.store(true, std::memory_order_release);
                // Never block loopTask/async_tcp on FlashLease during brew start or active brews.
                refreshDirectStatus("", "", true);
            }
        };
        pluginManager->on("settings:changed", onConfigOrNet);
        pluginManager->on("rl:settings:changed", onConfigOrNet);
        pluginManager->on("wifi:connected", onConfigOrNet);
        pluginManager->on("rl:community-upload:sync-now", onConfigOrNet);
    }

    if (isOnBoardSelected()) {
        refreshDirectStatus();
    }
}

void CommunityUploadPlugin::loop() {
    if (controller == nullptr || !isOnBoardSelected()) {
        return;
    }

    if (statusPublishRequested_.exchange(false, std::memory_order_acq_rel)) {
        publishDirectStatus();
    }

    const std::uint32_t nowMs = millis();
    if (lastStatusPublishMs_ == 0u || static_cast<std::uint32_t>(nowMs - lastStatusPublishMs_) >= STATUS_REFRESH_INTERVAL_MS) {
        if (!syncTaskRunning_.load(std::memory_order_acquire) && !controller->isActive() &&
            !controller->isBrewStartPending() &&
            (lastStatusAttemptMs_ == 0u || static_cast<std::uint32_t>(nowMs - lastStatusAttemptMs_) >= 1000u)) {
            lastStatusAttemptMs_ = nowMs;
            if (refreshDirectStatus("", "", true)) {
                lastStatusPublishMs_ = nowMs;
                if (statusPublishRequested_.exchange(false, std::memory_order_acq_rel)) {
                    publishDirectStatus();
                }
            }
        }
    }

    if (syncTaskRunning_.load(std::memory_order_acquire)) {
        return;
    }
    const bool forced = syncRequested_.load(std::memory_order_acquire);
    if (!forced && static_cast<std::uint32_t>(nowMs - lastIdlePollMs_) < IDLE_POLL_INTERVAL_MS) {
        return;
    }
    lastIdlePollMs_ = nowMs;

    const std::uint32_t allowedAt = nextSyncAllowedMs_.load(std::memory_order_acquire);
    if (allowedAt != 0u && static_cast<std::int32_t>(nowMs - allowedAt) < 0) {
        return;
    }

    if (otaBusy_.load(std::memory_order_acquire) || controller->isActive() || controller->isAutotuning() ||
        controller->isBrewStartPending() || WiFi.status() != WL_CONNECTED) {
        return;
    }
    const std::int64_t nowSec = EpochTime::now();
    if (nowSec < EpochTime::MIN_VALID) {
        return;
    }

    Settings const &settings = controller->getSettings();
    const bool uploadEnabled = isDirectUploadEnabled();
    const bool needsRegister = uploadEnabled && !settings.hasRLOnBoardUploadCredentials();
    const bool hasUploadWork = uploadEnabled && (hasWorkHint_.load(std::memory_order_acquire) || forced);

    const std::int64_t lastPrior = lastPriorCheckEpoch_.load(std::memory_order_acquire);
    const std::int64_t nextPriorRetry = nextPriorRetryEpoch_.load(std::memory_order_acquire);
    const bool bootSettled = static_cast<std::uint32_t>(nowMs - bootMs_) >= INITIAL_PRIOR_DELAY_MS;
    const bool priorDue = bootSettled && !settings.getEffectiveRLPriorUrl().isEmpty() && nowSec >= nextPriorRetry &&
                          (lastPrior == 0 || (nowSec - lastPrior) >= PRIOR_CHECK_INTERVAL_S);

    if (!needsRegister && !hasUploadWork && !priorDue) {
        syncRequested_.store(false, std::memory_order_release);
        return;
    }

    bool expected = false;
    if (!syncTaskRunning_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return;
    }
    syncRequested_.store(false, std::memory_order_release);

    if (xTaskCreatePinnedToCore(cloudSyncTask, "CloudSync", CLOUD_SYNC_STACK_BYTES, this, 1, nullptr, 0) != pdPASS) {
        syncTaskRunning_.store(false, std::memory_order_release);
        nextSyncAllowedMs_.store(nowMs + 60000u, std::memory_order_release);
        ESP_LOGW(LOG_TAG, "Deferred CloudSync task: low internal DRAM (largest=%u B)",
                 static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT | MALLOC_CAP_INTERNAL)));
        refreshDirectStatus("attention", "Waiting for free memory to sync while idle");
    }
}

bool CommunityUploadPlugin::isOnBoardSelected() const {
    if (controller == nullptr) {
        return false;
    }
    return AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(),
                              controller->getOptimizerTransport())
        .useOnBoardOptimizer();
}

bool CommunityUploadPlugin::isDirectUploadEnabled() const {
    return isOnBoardSelected() && controller->getSettings().isRLCommunityUploadEnabled();
}

bool CommunityUploadPlugin::shouldAbortSync() const {
    if (controller == nullptr) {
        return true;
    }
    return otaBusy_.load(std::memory_order_acquire) || controller->isActive() || controller->isAutotuning() ||
           controller->isBrewStartPending() || WiFi.status() != WL_CONNECTED;
}

bool CommunityUploadPlugin::abortCheckBridge(void *ctx) {
    return static_cast<const CommunityUploadPlugin *>(ctx)->shouldAbortSync();
}

void CommunityUploadPlugin::requestSync() {
    syncRequested_.store(true, std::memory_order_release);
    nextSyncAllowedMs_.store(0u, std::memory_order_release);
}

bool CommunityUploadPlugin::enqueueShot(AutoTuning::ShotRecord const &shot) {
    if (!isDirectUploadEnabled() || shot.utility || !shot.communityUploadEnabled || shot.shotId.empty() ||
        shot.machineId.empty() || shot.samples.empty() || !shot.recipe.doseTargetG.has_value() ||
        !shot.recipe.targetYieldG.has_value()) {
        return false;
    }

    Settings const &settings = controller->getSettings();
    const String baseUrl = settings.getEffectiveRLUploadBaseUrl();
    if (!baseUrl.startsWith("https://")) {
        return false;
    }
    const String installId = settings.hasRLOnBoardUploadCredentials() ? settings.getRLUploadInstallId()
                                                                      : String(PENDING_INSTALL_ID);
    const std::int64_t nowSec = std::max<std::int64_t>(EpochTime::now(), EpochTime::MIN_VALID);
    const std::int64_t shotTs =
        EspressoRL::coarsenUploadTimestamp(shot.timestamp >= EpochTime::MIN_VALID ? shot.timestamp : nowSec);
    const std::int64_t coarsenedNow = EspressoRL::coarsenUploadTimestamp(nowSec);

    JsonDocument doc(&psramAllocator);
    JsonObject obj = doc.to<JsonObject>();
    obj["event_type"] = "shot_record";
    obj["schema_version"] = 1;
    obj["shot_id"] = shot.shotId.c_str();
    obj["timestamp"] = shotTs;
    obj["install_id"] = installId;
    obj["machine_id"] = maybePseudonymize(installId, "m", shot.machineId).c_str();
    obj["machine_adapter"] = shot.machineAdapter.empty() ? "gaggimate" : shot.machineAdapter.c_str();
    if (!shot.recipe.beanContextId.empty()) {
        obj["bean_context_id"] = maybePseudonymize(installId, "b", shot.recipe.beanContextId).c_str();
    }
    if (!shot.recipe.grinder.contextId.empty()) {
        obj["grinder_context_id"] = maybePseudonymize(installId, "g", shot.recipe.grinder.contextId).c_str();
    }
    AutoTuning::writeTasteGoal(shot.recipe.tasteGoal.valid() ? shot.recipe.tasteGoal : AutoTuning::TasteGoal::balanced(),
                               obj["taste_goal"].to<JsonObject>());
    obj["shot_type"] = "espresso";
    obj["exclude_from_local_optimization"] = shot.excludeFromLocalOptimization;

    const float doseTarget = clampFinite(*shot.recipe.doseTargetG, 0.1f, 100.0f, 18.0f);
    const float targetYield = clampFinite(*shot.recipe.targetYieldG, 0.1f, 1000.0f, 36.0f);
    obj["dose_target_g"] = roundN(doseTarget, 10.0f);
    obj["target_yield_g"] = roundN(targetYield, 10.0f);
    obj["target_ratio"] = roundN(targetYield / doseTarget, 10000.0f);
    obj["dose_observed"] = shot.doseObserved;
    obj["dose_target_confirmed"] = shot.doseTargetConfirmed;
    if (shot.measuredDoseG.has_value() && std::isfinite(*shot.measuredDoseG) && *shot.measuredDoseG >= 0.1f &&
        *shot.measuredDoseG <= 100.0f) {
        obj["dose_in_g"] = roundN(*shot.measuredDoseG, 10.0f);
    }

    const float bevOut = clampFinite(shot.beverageOutG, 0.0f, 1000.0f, 0.0f);
    obj["beverage_out_g"] = roundN(bevOut, 10.0f);
    if (!shot.beverageOutObservation.empty()) {
        obj["beverage_out_observation"] = shot.beverageOutObservation.c_str();
    }
    if (bevOut > 0.0f && shot.hasUsableDose()) {
        const float denom =
            (shot.doseObserved && shot.measuredDoseG.has_value() && *shot.measuredDoseG > 0.1f) ? *shot.measuredDoseG
                                                                                                : doseTarget;
        if (denom >= 0.1f) {
            obj["brew_ratio"] = roundN(bevOut / denom, 10000.0f);
        }
    }
    obj["shot_time_s"] = roundN(clampFinite(shot.shotTimeS, 0.0f, 180.0f, 0.0f), 10.0f);

    obj["predictive_stop_applied"] = shot.predictiveStopApplied;
    if (shot.predictiveStopDelayMs.has_value() && std::isfinite(*shot.predictiveStopDelayMs)) {
        obj["predictive_stop_delay_ms"] = clampFinite(*shot.predictiveStopDelayMs, 0.0f, 10000.0f, 0.0f);
    }
    if (shot.predictiveStopRateGPerS.has_value() && std::isfinite(*shot.predictiveStopRateGPerS)) {
        obj["predictive_stop_rate_g_per_s"] = clampFinite(*shot.predictiveStopRateGPerS, 0.0f, 25.0f, 0.0f);
    }
    if (shot.predictiveStopLeadG.has_value() && std::isfinite(*shot.predictiveStopLeadG)) {
        obj["predictive_stop_lead_g"] = clampFinite(*shot.predictiveStopLeadG, 0.0f, 20.0f, 0.0f);
    }
    if (shot.predictedFinalBeverageOutG.has_value() && std::isfinite(*shot.predictedFinalBeverageOutG)) {
        obj["predicted_final_beverage_out_g"] = clampFinite(*shot.predictedFinalBeverageOutG, 0.0f, 1000.0f, 0.0f);
    }

    // Grinder snapshot (never emit reference_label).
    AutoTuning::GrinderSnapshot const &gr = shot.recipe.grinder;
    if (!gr.calibrationMode.empty()) {
        obj["grinder_calibration_mode"] = gr.calibrationMode.c_str();
    }
    if (!gr.adjustmentMode.empty()) {
        obj["grinder_adjustment_mode"] = gr.adjustmentMode.c_str();
    }
    if (!gr.stepDirection.empty()) {
        obj["step_direction"] = gr.stepDirection.c_str();
    }
    if (gr.micronsPerStep.has_value() && std::isfinite(*gr.micronsPerStep) && *gr.micronsPerStep >= 0.1f &&
        *gr.micronsPerStep <= 100.0f) {
        obj["microns_per_step"] = *gr.micronsPerStep;
    }
    if (gr.relativeStepsFromReference.has_value() && std::isfinite(*gr.relativeStepsFromReference)) {
        obj["relative_grind_steps_from_reference"] =
            clampFinite(*gr.relativeStepsFromReference, -10000.0f, 10000.0f, 0.0f);
    }
    if (gr.relativeMicronsFromReference.has_value() && std::isfinite(*gr.relativeMicronsFromReference)) {
        obj["relative_grind_um_from_reference"] =
            clampFinite(*gr.relativeMicronsFromReference, -1000000.0f, 1000000.0f, 0.0f);
    }
    if (gr.currentAbsoluteStep.has_value() && std::isfinite(*gr.currentAbsoluteStep)) {
        obj["current_absolute_step"] = clampFinite(*gr.currentAbsoluteStep, -10000.0f, 10000.0f, 0.0f);
    }
    if (gr.absoluteReferenceStep.has_value() && std::isfinite(*gr.absoluteReferenceStep)) {
        obj["absolute_reference_step"] = clampFinite(*gr.absoluteReferenceStep, -10000.0f, 10000.0f, 0.0f);
    }

    const bool hasGrindMeasurement = gr.relativeStepsFromReference.has_value() ||
                                     (gr.currentAbsoluteStep.has_value() && gr.absoluteReferenceStep.has_value());
    JsonObject actionObs = obj["action_observed"].to<JsonObject>();
    actionObs["grind"] = gr.observed && hasGrindMeasurement;
    actionObs["dose"] = shot.hasUsableDose();
    actionObs["target_yield"] = true;

    if (shot.recommendation.present()) {
        obj["recommendation_id"] = shot.recommendation.recommendationId.c_str();
        obj["recommended_grind_delta_steps_from_current"] =
            clampFinite(shot.recommendation.grindDeltaStepsFromCurrent, -1000.0f, 1000.0f, 0.0f);
        obj["recommended_grind_delta_um_from_current"] =
            clampFinite(shot.recommendation.grindDeltaMicronsFromCurrent, -100000.0f, 100000.0f, 0.0f);
        obj["recommended_projected_relative_step_from_reference"] =
            clampFinite(shot.recommendation.projectedRelativeStepFromReference, -10000.0f, 10000.0f, 0.0f);
        if (shot.recommendation.nextDoseG >= 0.1f && shot.recommendation.nextDoseG <= 100.0f &&
            shot.recommendation.targetYieldG >= 0.1f && shot.recommendation.targetYieldG <= 1000.0f) {
            obj["recommended_dose_g"] = roundN(shot.recommendation.nextDoseG, 10.0f);
            obj["recommended_target_yield_g"] = roundN(shot.recommendation.targetYieldG, 10.0f);
            obj["recommended_target_ratio"] =
                roundN(shot.recommendation.targetYieldG / shot.recommendation.nextDoseG, 10000.0f);
        }
    }
    if (shot.grindFollowed.has_value()) {
        obj["grind_followed"] = *shot.grindFollowed;
    }
    if (shot.doseFollowed.has_value()) {
        obj["dose_followed"] = *shot.doseFollowed;
    }
    if (shot.yieldFollowed.has_value()) {
        obj["yield_followed"] = *shot.yieldFollowed;
    }
    const auto followThrough =
        AutoTuning::deriveFollowThrough(shot.grindFollowed, shot.doseFollowed, shot.yieldFollowed);
    if (followThrough != AutoTuning::FollowThroughStatus::Unknown) {
        obj["recommendation_followed"] = AutoTuning::followThroughStatusKey(followThrough);
    }

    // Telemetry source metadata.
    if (!shot.weightSource.empty()) obj["weight_source"] = shot.weightSource.c_str();
    if (!shot.flowSource.empty()) obj["flow_source"] = shot.flowSource.c_str();
    if (!shot.flowUnits.empty()) obj["flow_units"] = shot.flowUnits.c_str();
    if (!shot.pumpFlowSource.empty()) obj["pump_flow_source"] = shot.pumpFlowSource.c_str();
    if (!shot.pumpFlowUnits.empty()) obj["pump_flow_units"] = shot.pumpFlowUnits.c_str();
    obj["pump_flow_calibration_required"] = shot.pumpFlowCalibrationRequired;

    // Profile & final phase metadata (zero free-text profile_label / final_phase_name).
    const float profileTemp = clampFinite(shot.profile.temperatureC, 0.0f, 160.0f, 93.0f);
    obj["profile_temperature_c"] = roundN(profileTemp, 10.0f);
    obj["raw_profile_available"] = shot.profile.rawProfileAvailable;
    if (isValidSha256Hex(shot.profile.rawProfileHash)) {
        obj["raw_profile_hash"] = shot.profile.rawProfileHash.c_str();
    }
    if (shot.profile.flowValid.has_value()) {
        obj["profile_flow_valid"] = *shot.profile.flowValid;
    }
    if (shot.profile.flowMasked.has_value()) {
        obj["profile_flow_masked"] = *shot.profile.flowMasked;
    }
    if (!shot.profile.id.empty()) obj["profile_id"] = shot.profile.id.c_str();
    if (!shot.profile.type.empty()) obj["profile_type"] = shot.profile.type.c_str();
    obj["profile_phase_count"] = static_cast<int>(std::min<std::size_t>(shot.profile.phaseCount, 100u));

    const float finalTemp =
        shot.finalPhase.available ? clampFinite(shot.finalPhase.temperatureC, 0.0f, 160.0f, profileTemp) : profileTemp;
    obj["final_phase_temperature_c"] = roundN(finalTemp, 10.0f);
    if (shot.finalPhase.available) {
        obj["final_phase_index"] = static_cast<int>(std::min<std::size_t>(shot.finalPhase.index, 100u));
        if (shot.finalPhase.type == "preinfusion" || shot.finalPhase.type == "brew") {
            obj["final_phase_type"] = shot.finalPhase.type.c_str();
        }
        obj["final_phase_elapsed_s"] = clampFinite(shot.finalPhase.elapsedS, 0.0f, 600.0f, 0.0f);
        if (shot.finalPhase.pumpTarget == "simple" || shot.finalPhase.pumpTarget == "pressure" ||
            shot.finalPhase.pumpTarget == "flow") {
            obj["final_pump_target"] = shot.finalPhase.pumpTarget.c_str();
        }
        if (shot.finalPhase.targetPressure.has_value() && std::isfinite(*shot.finalPhase.targetPressure)) {
            obj["final_target_pressure"] = clampFinite(*shot.finalPhase.targetPressure, 0.0f, 15.0f, 0.0f);
        }
        if (shot.finalPhase.targetFlow.has_value() && std::isfinite(*shot.finalPhase.targetFlow)) {
            obj["final_target_flow"] = clampFinite(*shot.finalPhase.targetFlow, 0.0f, 25.0f, 0.0f);
        }
        obj["final_valve_open"] = shot.finalPhase.valveOpen;
        if (shot.finalPhase.shotEndState == "finished" || shot.finalPhase.shotEndState == "manual_or_interrupted" ||
            shot.finalPhase.shotEndState == "unknown") {
            obj["shot_end_state"] = shot.finalPhase.shotEndState.c_str();
        }
    }

    // 5x100 resampled profile + optional 100-point channels (allocated in PSRAM).
    std::vector<EspressoRL::RawShotSamplePoint, PsramStlAllocator<EspressoRL::RawShotSamplePoint>> rawPts;
    rawPts.reserve(shot.samples.size());
    for (std::size_t i = 0; i < shot.samples.size(); ++i) {
        const auto &s = shot.samples[i];
        EspressoRL::RawShotSamplePoint pt;
        pt.elapsedMs = s.elapsedMs;
        pt.pressureBar = s.pressure;
        pt.targetPressureBar = s.targetPressure;
        pt.pumpFlowMlS = s.pumpFlow;
        pt.targetFlowMlS = s.targetFlow;
        pt.beverageFlowGS = selectBeverageFlowGS(s);
        pt.weightG = s.weight;
        pt.temperatureC = s.temperature;
        pt.targetTemperatureC = s.targetTemperature;
        pt.pumpTargetMode = pumpModeInt(s.pumpTargetMode);
        pt.valveOpen = s.valveOpen;
        rawPts.push_back(pt);
    }
    auto resampled = makePsramUnique<EspressoRL::ResampledShotProfile>();
    if (resampled && EspressoRL::resampleShotProfile100(rawPts.data(), rawPts.size(), *resampled)) {
        JsonArray profArr = obj["profile_resampled"].to<JsonArray>();
        for (int ch = 0; ch < 5; ++ch) {
            JsonArray chArr = profArr.add<JsonArray>();
            for (std::size_t i = 0; i < EspressoRL::UPLOAD_RESAMPLED_POINTS; ++i) {
                chArr.add(resampled->channels[ch][i]);
            }
        }
        JsonArray bevArr = obj["beverage_flow_profile"].to<JsonArray>();
        JsonArray tempArr = obj["temperature_profile"].to<JsonArray>();
        JsonArray tgtTempArr = obj["target_temperature_profile"].to<JsonArray>();
        JsonArray modeArr = obj["pump_target_mode_profile"].to<JsonArray>();
        for (std::size_t i = 0; i < EspressoRL::UPLOAD_RESAMPLED_POINTS; ++i) {
            bevArr.add(resampled->beverageFlow[i]);
            tempArr.add(resampled->temperature[i]);
            tgtTempArr.add(resampled->targetTemperature[i]);
            modeArr.add(static_cast<int>(resampled->pumpTargetMode[i]));
        }
    }

    // Fixed-cadence 250 ms sequence (2..500 steps) matching espresso-rl-ingest exactly.
    const std::size_t stepCount = std::min(rawPts.size(), MAX_FIXED_CADENCE_STEPS);
    if (stepCount >= 2u) {
        JsonObject seq = obj["fixed_cadence_sequence"].to<JsonObject>();
        seq["sample_interval_ms"] = 250;
        JsonArray pArr = seq["pressure_bar"].to<JsonArray>();
        JsonArray ptArr = seq["pressure_target_bar"].to<JsonArray>();
        JsonArray pfArr = seq["pump_flow_ml_s"].to<JsonArray>();
        JsonArray pftArr = seq["pump_flow_target_ml_s"].to<JsonArray>();
        JsonArray bfArr = seq["beverage_flow_g_s"].to<JsonArray>();
        JsonArray wArr = seq["weight_g"].to<JsonArray>();
        JsonArray tArr = seq["temperature_c"].to<JsonArray>();
        JsonArray ttArr = seq["temperature_target_c"].to<JsonArray>();
        JsonArray mArr = seq["pump_target_mode"].to<JsonArray>();
        JsonArray vArr = seq["valve_open"].to<JsonArray>();
        for (std::size_t i = 0; i < stepCount; ++i) {
            const auto &pt = rawPts[i];
            pArr.add(roundN(clampFinite(pt.pressureBar, 0.0f, 15.0f, 0.0f), 1000.0f));
            ptArr.add(roundN(clampFinite(pt.targetPressureBar, 0.0f, 15.0f, 0.0f), 1000.0f));
            pfArr.add(roundN(clampFinite(pt.pumpFlowMlS, 0.0f, 20.0f, 0.0f), 1000.0f));
            pftArr.add(roundN(clampFinite(pt.targetFlowMlS, 0.0f, 20.0f, 0.0f), 1000.0f));
            bfArr.add(roundN(clampFinite(pt.beverageFlowGS, 0.0f, 20.0f, 0.0f), 1000.0f));
            wArr.add(roundN(clampFinite(pt.weightG, -1.0f, 1000.0f, 0.0f), 100.0f));
            tArr.add(roundN(clampFinite(pt.temperatureC, 0.0f, 160.0f, profileTemp), 100.0f));
            ttArr.add(roundN(clampFinite(pt.targetTemperatureC, 0.0f, 160.0f, profileTemp), 100.0f));
            mArr.add(static_cast<int>(pt.pumpTargetMode <= 2u ? pt.pumpTargetMode : 0u));
            vArr.add(pt.valveOpen);
        }
    }

    obj["created_at"] = std::min(shotTs, coarsenedNow);
    obj["updated_at"] = std::max(shotTs, coarsenedNow);

    String payloadJson;
    String validationError;
    if (!CommunityPayloadValidator::serializeValidated(obj, "shot", shot.shotId.c_str(), payloadJson, validationError)) {
        ESP_LOGW(LOG_TAG, "Rejected local shot_record preflight (%s): %s", shot.shotId.c_str(),
                 validationError.c_str());
        return false;
    }

    const std::string hashPrefix = EspressoRL::sha256Hex(
        reinterpret_cast<const std::uint8_t *>(payloadJson.c_str()), static_cast<std::size_t>(payloadJson.length()))
                                       .substr(0, 16u);
    const String uploadId = String("shot_") + shot.shotId.c_str() + "_" + hashPrefix.c_str();
    const bool queued = backlog.enqueue(uploadId, "shot", shot.shotId.c_str(), payloadJson, baseUrl, nowSec, nowSec,
                                        /*replaceRecord=*/true);
    if (queued) {
        hasWorkHint_.store(true, std::memory_order_release);
        syncRequested_.store(true, std::memory_order_release);
        refreshDirectStatus();
    }
    return queued;
}

bool CommunityUploadPlugin::enqueueComparison(AutoTuning::PreferenceFeedback const &feedback,
                                              AutoTuning::CommunityComparisonContext const &context) {
    if (!isDirectUploadEnabled() || feedback.label == AutoTuning::PreferenceLabel::Abstain ||
        feedback.optimizationRunId.empty() || feedback.newShotId.empty() || feedback.anchorShotId.empty() ||
        feedback.newShotId == feedback.anchorShotId || feedback.comparisonMode == AutoTuning::ComparisonMode::None ||
        context.machineId.empty()) {
        return false;
    }

    Settings const &settings = controller->getSettings();
    const String baseUrl = settings.getEffectiveRLUploadBaseUrl();
    if (!baseUrl.startsWith("https://")) {
        return false;
    }
    const String installId = settings.hasRLOnBoardUploadCredentials() ? settings.getRLUploadInstallId()
                                                                      : String(PENDING_INSTALL_ID);
    const std::int64_t nowSec = std::max<std::int64_t>(EpochTime::now(), EpochTime::MIN_VALID);
    const std::int64_t createdAt = EspressoRL::coarsenUploadTimestamp(
        context.createdAt >= EpochTime::MIN_VALID ? context.createdAt : nowSec);

    const char *labelKey = AutoTuning::preferenceLabelKey(feedback.label);
    const char *modeKey = AutoTuning::comparisonModeKey(feedback.comparisonMode);
    const std::string compKey =
        feedback.optimizationRunId + "|" + feedback.newShotId + "|" + feedback.anchorShotId + "|" + labelKey;
    const std::string compId = std::string("cmp_") + EspressoRL::sha256Hex(compKey).substr(0, 20u);

    JsonDocument doc(&psramAllocator);
    JsonObject obj = doc.to<JsonObject>();
    obj["event_type"] = "comparison_record";
    obj["schema_version"] = 1;
    obj["comparison_id"] = compId.c_str();
    obj["optimization_run_id"] = feedback.optimizationRunId.c_str();
    obj["new_shot_id"] = feedback.newShotId.c_str();
    obj["anchor_shot_id"] = feedback.anchorShotId.c_str();
    obj["label"] = labelKey;
    obj["comparison_mode"] = modeKey;
    obj["created_at"] = createdAt;
    obj["install_id"] = installId;
    obj["machine_id"] = maybePseudonymize(installId, "m", context.machineId).c_str();
    obj["machine_adapter"] = "gaggimate";
    if (!feedback.recommendationId.empty()) {
        obj["recommendation_id"] = feedback.recommendationId.c_str();
    }
    if (!context.beanContextId.empty()) {
        obj["bean_context_id"] = maybePseudonymize(installId, "b", context.beanContextId).c_str();
    }
    if (!context.grinderContextId.empty()) {
        obj["grinder_context_id"] = maybePseudonymize(installId, "g", context.grinderContextId).c_str();
    }
    if (!context.profileId.empty()) {
        obj["profile_id"] = context.profileId.c_str();
    }
    if (isValidSha256Hex(context.rawProfileHash)) {
        obj["raw_profile_hash"] = context.rawProfileHash.c_str();
    }
    AutoTuning::writeTasteGoal(feedback.tasteGoal.valid() ? feedback.tasteGoal : AutoTuning::TasteGoal::balanced(),
                               obj["taste_goal"].to<JsonObject>());

    String payloadJson;
    String validationError;
    if (!CommunityPayloadValidator::serializeValidated(obj, "comparison", compId.c_str(), payloadJson,
                                                       validationError)) {
        ESP_LOGW(LOG_TAG, "Rejected comparison_record preflight (%s): %s", compId.c_str(), validationError.c_str());
        return false;
    }

    const std::string hashPrefix = EspressoRL::sha256Hex(
        reinterpret_cast<const std::uint8_t *>(payloadJson.c_str()), static_cast<std::size_t>(payloadJson.length()))
                                       .substr(0, 16u);
    const String uploadId = String("comparison_") + compId.c_str() + "_" + hashPrefix.c_str();
    const bool queued = backlog.enqueue(uploadId, "comparison", compId.c_str(), payloadJson, baseUrl, nowSec, nowSec,
                                        /*replaceRecord=*/true);
    if (queued) {
        hasWorkHint_.store(true, std::memory_order_release);
        syncRequested_.store(true, std::memory_order_release);
        refreshDirectStatus();
    }
    return queued;
}

bool CommunityUploadPlugin::enqueueRecommendation(AutoTuning::Recommendation const &rec) {
    if (!isDirectUploadEnabled() || rec.recommendationId.empty() || rec.machineId.empty() ||
        rec.optimizationRunId.empty() || rec.comparisonAnchorShotId.empty() || !rec.preferenceFeedbackRequired ||
        (rec.mode != AutoTuning::RecommendationMode::CpboBestIncumbent &&
         rec.mode != AutoTuning::RecommendationMode::CpboGlobalPrevious)) {
        return false;
    }

    Settings const &settings = controller->getSettings();
    const String baseUrl = settings.getEffectiveRLUploadBaseUrl();
    if (!baseUrl.startsWith("https://")) {
        return false;
    }
    const String installId = settings.hasRLOnBoardUploadCredentials() ? settings.getRLUploadInstallId()
                                                                      : String(PENDING_INSTALL_ID);
    const std::int64_t nowSec = std::max<std::int64_t>(EpochTime::now(), EpochTime::MIN_VALID);
    const std::int64_t createdAt =
        EspressoRL::coarsenUploadTimestamp(rec.createdAt >= EpochTime::MIN_VALID ? rec.createdAt : nowSec);
    const std::int64_t updatedAt = std::max(
        createdAt, EspressoRL::coarsenUploadTimestamp(rec.updatedAt >= EpochTime::MIN_VALID ? rec.updatedAt : nowSec));

    const float nextDose = clampFinite(rec.nextDoseG, 0.1f, 100.0f, 18.0f);
    const float targetYield = clampFinite(rec.targetYieldG, 0.1f, 1000.0f, 36.0f);

    JsonDocument doc(&psramAllocator);
    JsonObject obj = doc.to<JsonObject>();
    obj["event_type"] = "recommendation_record";
    obj["schema_version"] = 1;
    obj["recommendation_id"] = rec.recommendationId.c_str();
    obj["created_at"] = createdAt;
    obj["updated_at"] = updatedAt;
    obj["install_id"] = installId;
    obj["machine_id"] = maybePseudonymize(installId, "m", rec.machineId).c_str();
    if (!rec.beanContextId.empty()) {
        obj["bean_context_id"] = maybePseudonymize(installId, "b", rec.beanContextId).c_str();
    }
    if (!rec.grinderContextId.empty()) {
        obj["grinder_context_id"] = maybePseudonymize(installId, "g", rec.grinderContextId).c_str();
    }
    if (!rec.profileId.empty()) {
        obj["profile_id"] = rec.profileId.c_str();
    }
    if (isValidSha256Hex(rec.rawProfileHash)) {
        obj["raw_profile_hash"] = rec.rawProfileHash.c_str();
    }
    AutoTuning::writeTasteGoal(rec.tasteGoal.valid() ? rec.tasteGoal : AutoTuning::TasteGoal::balanced(),
                               obj["taste_goal"].to<JsonObject>());
    obj["grind_delta_steps_from_current"] = clampFinite(rec.grindDeltaStepsFromCurrent, -1000.0f, 1000.0f, 0.0f);
    obj["projected_relative_step_from_reference"] =
        clampFinite(rec.projectedRelativeStepFromReference, -10000.0f, 10000.0f, 0.0f);
    obj["next_dose_g"] = roundN(nextDose, 10.0f);
    obj["target_yield_g"] = roundN(targetYield, 10.0f);
    obj["target_ratio"] = roundN(targetYield / nextDose, 10000.0f);
    obj["mode"] = AutoTuning::recommendationModeKey(rec.mode);
    if (rec.confidence.has_value() && std::isfinite(*rec.confidence)) {
        obj["confidence"] = std::clamp(*rec.confidence, 0.0f, 1.0f);
    }
    obj["status"] = AutoTuning::recommendationStatusKey(
        rec.status == AutoTuning::RecommendationStatus::Unknown ? AutoTuning::RecommendationStatus::Pending
                                                                : rec.status);
    if (!rec.sourceShotId.empty()) {
        obj["source_shot_id"] = rec.sourceShotId.c_str();
    }
    obj["optimization_run_id"] = rec.optimizationRunId.c_str();
    obj["comparison_anchor_shot_id"] = rec.comparisonAnchorShotId.c_str();
    obj["comparison_mode"] =
        rec.mode == AutoTuning::RecommendationMode::CpboGlobalPrevious ? "global_previous" : "best_incumbent";
    obj["preference_feedback_required"] = true;

    String payloadJson;
    String validationError;
    if (!CommunityPayloadValidator::serializeValidated(obj, "recommendation", rec.recommendationId.c_str(), payloadJson,
                                                       validationError)) {
        ESP_LOGW(LOG_TAG, "Rejected recommendation_record preflight (%s): %s", rec.recommendationId.c_str(),
                 validationError.c_str());
        return false;
    }

    const String uploadId = String("recommendation_") + rec.recommendationId.c_str();
    const bool queued = backlog.enqueue(uploadId, "recommendation", rec.recommendationId.c_str(), payloadJson, baseUrl,
                                        nowSec, nowSec, /*replaceRecord=*/true);
    if (queued) {
        hasWorkHint_.store(true, std::memory_order_release);
        syncRequested_.store(true, std::memory_order_release);
        refreshDirectStatus();
    }
    return queued;
}

bool CommunityUploadPlugin::patchShotCorrection(AutoTuning::ShotCorrection const &correction) {
    if (!isOnBoardSelected() || correction.shotId.empty()) {
        return false;
    }
    const std::int64_t nowSec = std::max<std::int64_t>(EpochTime::now(), EpochTime::MIN_VALID);
    const std::int64_t coarsened = EspressoRL::coarsenUploadTimestamp(nowSec);
    const bool patched = backlog.patchShotCorrection(correction.shotId.c_str(), correction, coarsened, nowSec);
    if (patched) {
        hasWorkHint_.store(true, std::memory_order_release);
        syncRequested_.store(true, std::memory_order_release);
    }
    return patched;
}

bool CommunityUploadPlugin::finalizePayloadForInstall(const String &installId, const String &recordType,
                                                      const String &recordId, String &payloadJson,
                                                      String &errorOut) const {
    JsonDocument doc(&psramAllocator);
    if (deserializeJson(doc, payloadJson) != DeserializationError::Ok || !doc.is<JsonObject>()) {
        errorOut = "invalid queued JSON";
        return false;
    }
    JsonObject obj = doc.as<JsonObject>();
    stripDisallowedFreeText(obj);
    obj["install_id"] = installId;
    if (!obj["machine_id"].isNull()) {
        const std::string psM =
            EspressoRL::pseudonymizeUploadIdentifier(installId.c_str(), "m", obj["machine_id"].as<const char *>());
        if (!psM.empty()) {
            obj["machine_id"] = psM.c_str();
        }
    }
    if (!obj["bean_context_id"].isNull()) {
        const std::string psB =
            EspressoRL::pseudonymizeUploadIdentifier(installId.c_str(), "b", obj["bean_context_id"].as<const char *>());
        if (psB.empty()) {
            obj.remove("bean_context_id");
        } else {
            obj["bean_context_id"] = psB.c_str();
        }
    }
    if (!obj["grinder_context_id"].isNull()) {
        const std::string psG = EspressoRL::pseudonymizeUploadIdentifier(installId.c_str(), "g",
                                                                         obj["grinder_context_id"].as<const char *>());
        if (psG.empty()) {
            obj.remove("grinder_context_id");
        } else {
            obj["grinder_context_id"] = psG.c_str();
        }
    }
    coarsenKnownTimestamps(obj);

    String finalized;
    if (!CommunityPayloadValidator::serializeValidated(obj, recordType, recordId, finalized, errorOut)) {
        return false;
    }
    payloadJson = std::move(finalized);
    return true;
}

bool CommunityUploadPlugin::writePriorAtomically(const std::uint8_t *bytes, std::size_t len) const {
    if (bytes == nullptr || len < EspressoRL::BIN_HEADER_SIZE || len > EspressoRL::MAX_H3_BIN_BYTES) {
        return false;
    }
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!LocalAutoTuningFiles::ensureDirectory(PRIOR_DIR)) {
        return false;
    }
    const String tmpPath = AtomicFile::temporaryPath(PRIOR_ARTIFACT_PATH);
    LittleFSUtil::removeIfExists(tmpPath);
    File f = LittleFS.open(tmpPath, FILE_WRITE);
    if (!f) {
        return false;
    }
    const size_t written = f.write(bytes, len);
    f.flush();
    f.close();
    if (written != len) {
        LittleFSUtil::removeIfExists(tmpPath);
        return false;
    }
    return AtomicFile::commit(PRIOR_ARTIFACT_PATH);
}

void CommunityUploadPlugin::cloudSyncTask(void *argument) {
    auto *plugin = static_cast<CommunityUploadPlugin *>(argument);
    plugin->runDirectSyncPass();
    plugin->syncTaskRunning_.store(false, std::memory_order_release);
    vTaskDelete(nullptr);
}

void CommunityUploadPlugin::runDirectSyncPass() {
    if (controller == nullptr || shouldAbortSync()) {
        return;
    }

    Settings &settings = controller->getSettings();
    const String baseUrl = settings.getEffectiveRLUploadBaseUrl();
    std::int64_t nowSec = EpochTime::now();
    if (nowSec < EpochTime::MIN_VALID) {
        return;
    }

    String statusSummaryOverride;
    String statusKeyOverride;

    if (isDirectUploadEnabled() && baseUrl.startsWith("https://")) {
        // 1. One-time Ed25519 + 16-bit PoW registration if not yet registered.
        if (!settings.hasRLOnBoardUploadCredentials()) {
            refreshDirectStatus("syncing", "Registering device with EspressoRL cloud (Ed25519)...");
            const auto reg = SupabaseDirectClient::registerInstall(baseUrl, nowSec, abortCheckBridge, this);
            if (reg.outcome == SupabaseDirectClient::RegisterOutcome::Registered) {
                settings.setRLOnBoardUploadCredentials(reg.installId, reg.tokenId, reg.ed25519SeedHex,
                                                       reg.ed25519PubHex);
                settings.save(true);
                {
                    std::lock_guard<std::mutex> lock(statusMutex_);
                    lastAuthOrSyncError_ = "";
                }
                ESP_LOGI(LOG_TAG, "Registered on-board Ed25519 community upload install %s", reg.installId.c_str());
            } else if (reg.outcome == SupabaseDirectClient::RegisterOutcome::RateLimited) {
                const int waitS = reg.retryAfterSeconds > 0 ? reg.retryAfterSeconds : 300;
                nextSyncAllowedMs_.store(millis() + static_cast<std::uint32_t>(waitS) * 1000u,
                                         std::memory_order_release);
                statusKeyOverride = "attention";
                statusSummaryOverride = "Registration rate limited; retrying automatically while idle";
            } else if (reg.outcome == SupabaseDirectClient::RegisterOutcome::Aborted) {
                nextSyncAllowedMs_.store(millis() + 15000u, std::memory_order_release);
                refreshDirectStatus();
                return;
            } else {
                nextSyncAllowedMs_.store(millis() + 120000u, std::memory_order_release);
                statusKeyOverride = "attention";
                statusSummaryOverride =
                    reg.detail.isEmpty() ? String("Unable to register with cloud; retrying while idle") : reg.detail;
            }
        }

        // 2. Drain queued uploads one by one while idle.
        if (settings.hasRLOnBoardUploadCredentials() && !shouldAbortSync()) {
            const String installId = settings.getRLUploadInstallId();
            const String tokenId = settings.getRLUploadTokenId();
            const String edSeedHex = settings.getRLUploadEd25519Seed();
            backlog.discardMismatched(baseUrl, true, installId);

            for (std::size_t n = 0; n < MAX_UPLOADS_PER_PASS; ++n) {
                if (shouldAbortSync() || !isDirectUploadEnabled()) {
                    break;
                }
                nowSec = EpochTime::now();
                if (nowSec < EpochTime::MIN_VALID) {
                    break;
                }

                CommunityUploadQueue::Item item;
                String payloadJson;
                if (!backlog.selectReady(baseUrl, nowSec, item, payloadJson)) {
                    break;
                }

                String originalPayload = payloadJson;
                String finalizeErr;
                if (!finalizePayloadForInstall(installId, item.recordType, item.recordId, payloadJson, finalizeErr)) {
                    ESP_LOGW(LOG_TAG, "Rejecting invalid queued record %s: %s", item.uploadId.c_str(),
                             finalizeErr.c_str());
                    auto rejected = item;
                    rejected.status = CommunityUploadQueue::Status::Rejected;
                    backlog.replaceIfCurrent(item, originalPayload, rejected, originalPayload);
                    continue;
                }
                if (payloadJson != originalPayload) {
                    // Persist finalized install-bound & pseudonymized bytes so retries send identical payload + hash.
                    if (backlog.replaceIfCurrent(item, originalPayload, item, payloadJson) !=
                        CommunityUploadQueue::MutationResult::Applied) {
                        continue;
                    }
                    originalPayload = payloadJson;
                }

                const auto up = SupabaseDirectClient::uploadRecord(baseUrl, installId, tokenId, edSeedHex,
                                                                   item.uploadId, payloadJson, nowSec);
                if (up.outcome == SupabaseDirectClient::UploadOutcome::Accepted) {
                    backlog.removeIfCurrent(item, originalPayload);
                    {
                        std::lock_guard<std::mutex> lock(statusMutex_);
                        lastAuthOrSyncError_ = "";
                    }
                    ESP_LOGI(LOG_TAG, "Uploaded %s (%s) directly to Supabase (HTTP %d)", item.recordType.c_str(),
                             item.recordId.c_str(), up.httpStatus);
                    continue;
                }

                if (up.outcome == SupabaseDirectClient::UploadOutcome::SchemaRejected) {
                    ESP_LOGW(LOG_TAG, "Upload %s permanently rejected: %s", item.uploadId.c_str(), up.detail.c_str());
                    auto rejected = item;
                    rejected.status = CommunityUploadQueue::Status::Rejected;
                    rejected.attemptCount += 1;
                    backlog.replaceIfCurrent(item, originalPayload, rejected, originalPayload);
                    continue;
                }

                auto failed = item;
                failed.status = CommunityUploadQueue::Status::Failed;
                failed.attemptCount += 1;
                std::int64_t waitSec = retryBackoffSeconds(failed.attemptCount);
                if (up.outcome == SupabaseDirectClient::UploadOutcome::RateLimited && up.retryAfterSeconds > 0) {
                    waitSec = up.retryAfterSeconds;
                } else if (up.outcome == SupabaseDirectClient::UploadOutcome::AuthRejected) {
                    waitSec = 3600LL;
                    std::lock_guard<std::mutex> lock(statusMutex_);
                    lastAuthOrSyncError_ = "Upload credential rejected by server; clear/change URL to re-register";
                }
                failed.nextRetryAt = nowSec + waitSec;
                backlog.replaceIfCurrent(item, originalPayload, failed, originalPayload);
                nextSyncAllowedMs_.store(
                    millis() + static_cast<std::uint32_t>(std::min<std::int64_t>(waitSec, 300LL)) * 1000u,
                    std::memory_order_release);
                if (up.outcome == SupabaseDirectClient::UploadOutcome::AuthRejected) {
                    statusKeyOverride = "attention";
                    statusSummaryOverride = "Upload credential rejected by server";
                }
                break;
            }
        }
    }

    // 3. Daily read-only signed H3R1 preference encoder sync while idle.
    const String priorUrl = settings.getEffectiveRLPriorUrl();
    nowSec = EpochTime::now();
    const std::int64_t lastPrior = lastPriorCheckEpoch_.load(std::memory_order_acquire);
    const std::int64_t nextPriorRetry = nextPriorRetryEpoch_.load(std::memory_order_acquire);
    const bool bootSettled = static_cast<std::uint32_t>(millis() - bootMs_) >= INITIAL_PRIOR_DELAY_MS;
    if (!shouldAbortSync() && bootSettled && priorUrl.startsWith("https://") && nowSec >= EpochTime::MIN_VALID &&
        nowSec >= nextPriorRetry && (lastPrior == 0 || (nowSec - lastPrior) >= PRIOR_CHECK_INTERVAL_S)) {
        const auto prior = SupabaseDirectClient::fetchCommunityPrior(priorUrl, settings.getRLPriorEtag());
        if (prior.outcome == SupabaseDirectClient::PriorFetchOutcome::Downloaded) {
            if (writePriorAtomically(prior.bytes.data(), prior.bytes.size())) {
                if (!prior.etag.isEmpty()) {
                    settings.setRLPriorEtag(prior.etag);
                    settings.save(true);
                }
                lastPriorCheckEpoch_.store(nowSec, std::memory_order_release);
                if (auto *onBoard = controller->getOnBoardOptimizer()) {
                    onBoard->reloadCommunityPrior();
                }
                ESP_LOGI(LOG_TAG, "Updated verified community H3R1 encoder (%u B)",
                         static_cast<unsigned>(prior.bytes.size()));
            } else {
                nextPriorRetryEpoch_.store(nowSec + PRIOR_ERROR_RETRY_S, std::memory_order_release);
            }
        } else if (prior.outcome == SupabaseDirectClient::PriorFetchOutcome::NotModified ||
                   prior.outcome == SupabaseDirectClient::PriorFetchOutcome::NotFound) {
            lastPriorCheckEpoch_.store(nowSec, std::memory_order_release);
        } else {
            ESP_LOGW(LOG_TAG, "Community prior sync deferred: %s", prior.detail.c_str());
            nextPriorRetryEpoch_.store(nowSec + PRIOR_ERROR_RETRY_S, std::memory_order_release);
        }
    }

    refreshDirectStatus(statusKeyOverride, statusSummaryOverride);
}

bool CommunityUploadPlugin::refreshDirectStatus(const String &statusOverride, const String &summaryOverride,
                                                bool nonBlocking) {
    if (controller == nullptr || !isOnBoardSelected()) {
        return false;
    }
    Settings const &settings = controller->getSettings();
    const bool requested = settings.isRLCommunityUploadEnabled();
    const String baseUrl = settings.getEffectiveRLUploadBaseUrl();
    const bool urlConfigured = baseUrl.startsWith("https://");
    const bool credConfigured = settings.hasRLOnBoardUploadCredentials();
    CommunityUploadQueue::Stats stats{};
    bool storageAvail = false;
    if (nonBlocking) {
        if (!backlog.trySnapshot(stats, storageAvail)) {
            return false;
        }
    } else {
        stats = backlog.stats();
        storageAvail = backlog.storageAvailable();
    }
    hasWorkHint_.store(stats.pending > 0 || stats.failed > 0, std::memory_order_release);

    DirectStatusSnapshot snap;
    snap.requested = requested;
    snap.configured = urlConfigured && credConfigured;
    snap.effective = requested && urlConfigured;
    snap.storageAvailable = storageAvail;
    snap.pendingCount = stats.pending;
    snap.failedCount = stats.failed;
    snap.rejectedCount = stats.rejected;

    String persistedError;
    {
        std::lock_guard<std::mutex> lock(statusMutex_);
        persistedError = lastAuthOrSyncError_;
    }

    if (!requested) {
        snap.status = "disabled";
        snap.summary = "Direct on-board community upload is off";
    } else if (!urlConfigured) {
        snap.status = "attention";
        snap.summary = "Configure an HTTPS upload base URL";
    } else if (!statusOverride.isEmpty()) {
        snap.status = statusOverride;
        snap.summary = summaryOverride;
    } else if (!persistedError.isEmpty()) {
        snap.status = "attention";
        snap.summary = persistedError;
    } else if (!credConfigured) {
        snap.status = "syncing";
        snap.summary = "On-board direct upload enabled; will register Ed25519 key while idle";
    } else if (stats.failed > 0) {
        snap.status = "retrying";
        snap.summary = "On-board direct upload to Supabase (retrying while idle)";
    } else if (stats.pending > 0) {
        snap.status = "syncing";
        snap.summary = "On-board direct upload to Supabase (queued for idle sync)";
    } else {
        snap.status = "ready";
        snap.summary = "On-board direct upload to Supabase (Ed25519 signed, idle-only)";
    }

    {
        std::lock_guard<std::mutex> lock(statusMutex_);
        cachedStatus_ = std::move(snap);
    }
    statusPublishRequested_.store(true, std::memory_order_release);
    return true;
}

void CommunityUploadPlugin::publishDirectStatus() {
    if (pluginManager == nullptr || !isOnBoardSelected()) {
        return;
    }
    DirectStatusSnapshot snap;
    {
        std::lock_guard<std::mutex> lock(statusMutex_);
        snap = cachedStatus_;
    }
    Event cloud;
    cloud.id = "rl:community-upload:status";
    cloud.setInt("requested", snap.requested ? 1 : 0);
    cloud.setInt("effective", snap.effective ? 1 : 0);
    cloud.setInt("configured", snap.configured ? 1 : 0);
    cloud.setInt("storage_available", snap.storageAvailable ? 1 : 0);
    cloud.setString("storage_backend", "onboard_littlefs");
    cloud.setInt("pending_count", snap.pendingCount);
    cloud.setInt("failed_count", snap.failedCount);
    cloud.setInt("rejected_count", snap.rejectedCount);
    cloud.setString("status", snap.status);
    cloud.setString("summary", snap.summary);
    pluginManager->trigger(cloud);
}

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
