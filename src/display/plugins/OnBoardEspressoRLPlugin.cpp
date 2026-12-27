#include "OnBoardEspressoRLPlugin.h"

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <EspressoRLCore.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <display/core/AutoTuning.h>
#include <display/core/Controller.h>
#include <display/core/EpochTime.h>
#include <display/core/PluginManager.h>
#include <display/core/ProfileManager.h>
#include <display/core/RecommendationContext.h>
#include <display/core/StorageCoordinator.h>
#include <display/core/process/BrewProcess.h>
#include <display/core/system_profiles.h>
#include <display/models/shot_log_format.h>
#include <display/plugins/autotuning/AutoTuningPayloadMetadata.h>
#include <display/plugins/autotuning/AutoTuningTasteGoalJson.h>
#include <display/plugins/autotuning/local/LocalAutoTuningFiles.h>
#include <display/rlmodels/rl_models_manifest.h>
#include <display/util/AtomicFile.h>
#include <display/util/LittleFSUtil.h>
#include <esp_log.h>
#include <esp_system.h>

namespace {

constexpr const char *LOG_TAG = "OnBoardEspressoRL";
constexpr const char *PERSIST_DIR = "/rll";
constexpr const char *PERSIST_STATE_PATH = "/rll/ob_state.bin";
constexpr const char *ACTOR_MODEL_PATH = "/rll/actor.bin";
constexpr const char *H3_MODEL_PATH = "/rll/h3.bin";
constexpr const char *FV_MODEL_PATH = "/rll/fv.bin";
constexpr std::size_t MAX_CPBO_POINTS = 40;
constexpr std::size_t MAX_CPBO_COMPARISONS = 48;
constexpr uint32_t LIVE_LEASE_DURATION_MS = 500;
constexpr uint32_t CPBO_MAX_RUNTIME_MS = 25000;
constexpr uint32_t CPBO_YIELD_INTERVAL_MS = 20;

enum class YieldAbortReason : std::uint8_t {
    None = 0u,
    BrewOrOta = 1u,
    Timeout = 2u,
};

struct YieldContext {
    std::atomic<bool> *brewActive = nullptr;
    std::atomic<bool> *otaActive = nullptr;
    uint32_t startedAtMs = 0;
    uint32_t lastYieldMs = 0;
    uint32_t maxRuntimeMs = CPBO_MAX_RUNTIME_MS;
    YieldAbortReason abortReason = YieldAbortReason::None;
};

bool cooperativeYieldCallback(void *raw) {
    auto *ctx = static_cast<YieldContext *>(raw);
    if (ctx == nullptr) {
        return true;
    }
    if ((ctx->brewActive != nullptr && ctx->brewActive->load(std::memory_order_acquire)) ||
        (ctx->otaActive != nullptr && ctx->otaActive->load(std::memory_order_acquire))) {
        ctx->abortReason = YieldAbortReason::BrewOrOta;
        return false; // Immediate cooperative abort on brew start or OTA update
    }
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - ctx->startedAtMs) > ctx->maxRuntimeMs) {
        ctx->abortReason = YieldAbortReason::Timeout;
        return false;
    }
    if (static_cast<uint32_t>(now - ctx->lastYieldMs) >= CPBO_YIELD_INTERVAL_MS) {
        vTaskDelay(1);
        ctx->lastYieldMs = millis();
    }
    return true;
}

float canonicalFinerGrindSteps(const AutoTuning::GrinderSnapshot &grinder) {
    return EspressoRL::canonicalFinerGrindSteps(grinder.relativeStepsFromReference.value_or(0.0f),
                                                grinder.stepDirection == "higher_is_coarser");
}

EspressoRL::CpboRecipeDomain toCoreDomain(const AutoTuning::RecipeDomain &d) {
    EspressoRL::CpboRecipeDomain out;
    out.grindRadiusSteps = d.grindRadiusSteps;
    out.doseMinG = d.doseMinG;
    out.doseMaxG = d.doseMaxG;
    out.targetOutputMinG = d.targetOutputMinG;
    out.targetOutputMaxG = d.targetOutputMaxG;
    return out;
}

EspressoRL::GrinderHydraulicsPrior buildUnifiedGrinderPrior(const std::optional<float> &micronsPerStep) {
    EspressoRL::GrinderHydraulicsPrior prior{};
    if (micronsPerStep.has_value() && std::isfinite(*micronsPerStep) && *micronsPerStep > 0.0f) {
        prior = EspressoRL::GrinderHydraulicsPrior::fromMicronsPerStep(static_cast<double>(*micronsPerStep));
    } else {
        prior.betaGMean = EspressoRL::DEFAULT_MONOTONIC_GRINDER_SLOPE;
        prior.betaGStd = 0.25;
    }
    return prior;
}

EspressoRL::UnifiedStackelbergConfig buildUnifiedConfig(const AutoTuning::RecipeDomain &domain,
                                                        const Settings &settings, bool higherIsCoarser,
                                                        bool allowHardwareMoves) {
    EspressoRL::UnifiedStackelbergConfig cfg{};
    cfg.mode = (settings.getRLUnifiedControlMode() == 1) ? EspressoRL::UnifiedControlMode::FullAdaptive
                                                         : EspressoRL::UnifiedControlMode::ProfileLocked;
    const double gRad = std::clamp<double>(std::isfinite(domain.grindRadiusSteps) ? domain.grindRadiusSteps : 10.0, 1.0,
                                           250.0);
    cfg.grindMin = -gRad;
    cfg.grindMax = gRad;
    cfg.grindResolution = (gRad >= 2.0) ? 0.5 : std::max(0.1, gRad / 10.0);
    cfg.doseMinG = std::clamp<double>(std::isfinite(domain.doseMinG) ? domain.doseMinG : 16.0, 6.0, 29.5);
    cfg.doseMaxG = std::clamp<double>(std::isfinite(domain.doseMaxG) ? domain.doseMaxG : 20.0, cfg.doseMinG + 0.1, 30.0);
    cfg.doseResolutionG = 0.1;
    cfg.higherIsCoarser = higherIsCoarser;
    cfg.yieldMinG = std::clamp<double>(std::isfinite(domain.targetOutputMinG) ? domain.targetOutputMinG : 15.0, 10.0,
                                       110.0);
    cfg.yieldMaxG = std::clamp<double>(std::isfinite(domain.targetOutputMaxG) ? domain.targetOutputMaxG : 85.0,
                                       std::max(cfg.yieldMinG + 5.0, 20.0), 120.0);
    cfg.controlModeOverride = EspressoRL::sanitizeControlModeOverride(
        static_cast<std::uint8_t>(settings.getRLLiveAssistPumpMode()));
    if (allowHardwareMoves) {
        cfg.allowDoseOptimization = (cfg.doseMaxG > cfg.doseMinG + 0.05);
    } else {
        // Dial-In OFF (Live Assist + Taste Learning): hold hardware fixed while still optimizing live intent u.
        cfg.allowDoseOptimization = false;
        cfg.switchingCostHw = 1e6;
    }
    return cfg;
}

void extractRealizedUnifiedMetrics(const std::vector<AutoTuning::ShotSample, PsramStlAllocator<AutoTuning::ShotSample>> &samples,
                                   float doseG, float beverageOutG, float shotTimeS, bool hasRewardFeat,
                                   const EspressoRL::RewardShotFeatures22 &rewardFeat22, float &outPeakPressureBar,
                                   float &outFlowModeFrac, float &outFlowCapSaturatedFrac, float &outShotTimeS,
                                   bool &outTimedOut) {
    float lastSampleS = 0.0f;
    std::vector<float, PsramStlAllocator<float>> activePressures;
    std::vector<float, PsramStlAllocator<float>> allOpenPressures;
    std::size_t flowTicks = 0u;
    std::size_t flowActiveTicks = 0u;
    std::size_t flowCapSatTicks = 0u;
    std::size_t openTicks = 0u;

    for (const auto &s : samples) {
        if ((s.systemInfo & SYSTEM_INFO_EXTENDED_RECORDING) != 0) {
            continue;
        }
        const float elS = static_cast<float>(s.elapsedMs) / 1000.0f;
        if (std::isfinite(elS) && elS > lastSampleS) {
            lastSampleS = elS;
        }
        if (!s.valveOpen) {
            continue;
        }
        ++openTicks;
        if (s.pumpTargetMode == AutoTuning::PumpTargetMode::Flow) {
            ++flowTicks;
            if (s.elapsedMs >= 5000u) {
                ++flowActiveTicks;
                const bool pPinned = std::isfinite(s.pressure) && std::isfinite(s.targetPressure) &&
                                     s.targetPressure > 0.5f && (s.pressure >= s.targetPressure - 0.50f);
                const bool qShort = std::isfinite(s.pumpFlow) && std::isfinite(s.targetFlow) &&
                                    (s.targetFlow > s.pumpFlow + 0.50f);
                if (pPinned && qShort) {
                    ++flowCapSatTicks;
                }
            }
        }
        if (std::isfinite(s.pressure) && s.pressure >= 0.2f && s.pressure <= 13.0f) {
            allOpenPressures.push_back(s.pressure);
            if ((std::isfinite(s.weight) && s.weight >= 0.5f) || s.elapsedMs >= 4000u) {
                activePressures.push_back(s.pressure);
            }
        }
    }

    auto &pVec = (activePressures.size() >= 2u) ? activePressures : allOpenPressures;
    if (!pVec.empty()) {
        std::sort(pVec.begin(), pVec.end());
        const std::size_t p85Idx = std::min(pVec.size() - 1u, (85u * (pVec.size() - 1u)) / 100u);
        outPeakPressureBar = std::clamp(pVec[p85Idx], 0.5f, 12.5f);
    } else if (hasRewardFeat && std::isfinite(rewardFeat22[11]) && rewardFeat22[11] >= 0.2f) {
        outPeakPressureBar = std::clamp(rewardFeat22[11], 0.5f, 12.5f);
    } else {
        outPeakPressureBar = 9.0f;
    }

    outFlowModeFrac =
        (openTicks > 0u) ? std::clamp(static_cast<float>(flowTicks) / static_cast<float>(openTicks), 0.0f, 1.0f) : 0.0f;
    outFlowCapSaturatedFrac =
        (flowActiveTicks >= 4u)
            ? std::clamp(static_cast<float>(flowCapSatTicks) / static_cast<float>(flowActiveTicks), 0.0f, 1.0f)
            : 0.0f;
    const float rawTimeS = (std::isfinite(shotTimeS) && shotTimeS >= 1.0f)
                               ? shotTimeS
                               : (lastSampleS >= 1.0f ? lastSampleS : 28.0f);
    outShotTimeS = std::clamp(rawTimeS, 1.0f, 180.0f);
    outTimedOut = (outShotTimeS >= 59.0f);
    (void)doseG;
    (void)beverageOutG;
}

const char *unifiedAxisKey(EspressoRL::UnifiedDecisionAxis axis) {
    return (axis == EspressoRL::UnifiedDecisionAxis::HardwareGrindDose) ? "hardware_grind_dose" : "profile_intent";
}

LiveLeasePumpMode mapCoreToLeaseMode(EspressoRL::PumpMode m) {
    switch (m) {
    case EspressoRL::PumpMode::PRESSURE:
        return LiveLeasePumpMode::PRESSURE;
    case EspressoRL::PumpMode::FLOW:
        return LiveLeasePumpMode::FLOW;
    case EspressoRL::PumpMode::SIMPLE:
    default:
        return LiveLeasePumpMode::SIMPLE;
    }
}

EspressoRL::PumpMode mapLeaseToCoreMode(LiveLeasePumpMode m) {
    switch (m) {
    case LiveLeasePumpMode::PRESSURE:
        return EspressoRL::PumpMode::PRESSURE;
    case LiveLeasePumpMode::FLOW:
        return EspressoRL::PumpMode::FLOW;
    case LiveLeasePumpMode::SIMPLE:
    default:
        return EspressoRL::PumpMode::SIMPLE;
    }
}

std::string makeRecommendationId() {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "obrec_%08lx%08lx", static_cast<unsigned long>(esp_random()),
                  static_cast<unsigned long>(esp_random()));
    return std::string(buf);
}

std::string makeRunId(const std::string &contextKey) { return EspressoRL::makeDeterministicRunId(contextKey); }

EspressoRL::PreferenceLabel mapPreferenceLabel(AutoTuning::PreferenceLabel label) {
    switch (label) {
    case AutoTuning::PreferenceLabel::NewBetter:
        return EspressoRL::PreferenceLabel::NEW_BETTER;
    case AutoTuning::PreferenceLabel::AnchorBetter:
        return EspressoRL::PreferenceLabel::ANCHOR_BETTER;
    case AutoTuning::PreferenceLabel::Tie:
    default:
        return EspressoRL::PreferenceLabel::TIE;
    }
}

const char *trustActionName(EspressoRL::TrustRegionAction action) {
    switch (action) {
    case EspressoRL::TrustRegionAction::IMPROVED:
        return "improved";
    case EspressoRL::TrustRegionAction::NON_IMPROVEMENT:
        return "non_improvement";
    case EspressoRL::TrustRegionAction::EXPANDED:
        return "expanded";
    case EspressoRL::TrustRegionAction::CONTRACTED:
        return "contracted";
    case EspressoRL::TrustRegionAction::CONVERGED:
        return "converged";
    case EspressoRL::TrustRegionAction::NONE:
    default:
        return "none";
    }
}

std::string toLowerCopy(const String &src) {
    std::string out(src.c_str());
    for (char &ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

/// Adapter translation: map any Gaggimate Profile into a canonical EspressoRL::BrewStylePrior.
/// Honors unconstrained zero ceilings (`pressure == 0` in Flow Mode, `flow == 0` in Pressure Mode)
/// such as Big Sur Soup and Soup Pro Beta without collapsing bounds to 0.
EspressoRL::BrewStylePrior deriveStylePriorFromProfile(const Profile &prof, float nominalDoseG) {
    if (prof.id == ADAPTIVE_RL_PROFILE_ID || prof.utility || prof.phases.empty()) {
        return EspressoRL::BrewStylePrior::openAdaptive();
    }

    const std::string text = toLowerCopy(prof.label) + " " + toLowerCopy(prof.description);
    const bool hintsLowPressureSoup = (text.find("soup") != std::string::npos) ||
                                      (text.find("sprover") != std::string::npos) ||
                                      (text.find("under 1 bar") != std::string::npos) ||
                                      (text.find("less than 1 bar") != std::string::npos) ||
                                      (text.find("< 1 bar") != std::string::npos);

    std::size_t flowPhases = 0;
    std::size_t pressPhases = 0;
    float maxExplicitP = 0.0f;
    float maxExplicitQ = 0.0f;
    bool hasUnconstrainedP = false;
    bool hasUnconstrainedQ = false;

    for (const Phase &ph : prof.phases) {
        if (ph.valve <= 0) {
            continue;
        }
        if (ph.pumpIsSimple) {
            ++pressPhases;
            maxExplicitP = std::max(maxExplicitP, 9.0f);
            hasUnconstrainedQ = true;
            continue;
        }
        if (ph.pumpAdvanced.target == PumpTarget::PUMP_TARGET_FLOW) {
            ++flowPhases;
            if (ph.pumpAdvanced.flow > 0.0f) {
                maxExplicitQ = std::max(maxExplicitQ, ph.pumpAdvanced.flow);
            } else {
                hasUnconstrainedQ = true;
            }
            if (ph.pumpAdvanced.pressure > 0.0f) {
                maxExplicitP = std::max(maxExplicitP, ph.pumpAdvanced.pressure);
            } else {
                hasUnconstrainedP = true;
            }
        } else {
            ++pressPhases;
            if (ph.pumpAdvanced.pressure > 0.0f) {
                maxExplicitP = std::max(maxExplicitP, ph.pumpAdvanced.pressure);
            } else {
                hasUnconstrainedP = true;
            }
            if (ph.pumpAdvanced.flow > 0.0f) {
                maxExplicitQ = std::max(maxExplicitQ, ph.pumpAdvanced.flow);
            } else {
                hasUnconstrainedQ = true;
            }
        }
    }

    EspressoRL::StylePumpMode primaryMode = EspressoRL::StylePumpMode::Adaptive;
    if (flowPhases > 0 && pressPhases == 0) {
        primaryMode = EspressoRL::StylePumpMode::Flow;
    } else if (pressPhases > 0 && flowPhases == 0) {
        primaryMode = EspressoRL::StylePumpMode::Pressure;
    }

    float maxP = maxExplicitP;
    if (primaryMode == EspressoRL::StylePumpMode::Flow && hasUnconstrainedP) {
        maxP = std::max(maxP, hintsLowPressureSoup ? 3.5f : 10.5f);
    } else if (maxP <= 0.5f) {
        maxP = hintsLowPressureSoup ? 3.5f : 9.5f;
    }
    maxP = std::clamp(maxP + (hintsLowPressureSoup ? 0.0f : 0.75f), 1.5f, 10.5f);
    if (hintsLowPressureSoup) {
        maxP = std::min(maxP, 3.5f);
    }

    float maxQ = maxExplicitQ;
    if (hasUnconstrainedQ || maxQ <= 0.4f) {
        maxQ = std::max(maxQ, (primaryMode == EspressoRL::StylePumpMode::Flow) ? 8.0f : 6.0f);
    }
    maxQ = std::clamp(maxQ + 0.5f, 1.2f, 8.0f);

    const float minP = (maxP <= 4.0f) ? 0.5f : 1.0f;
    const float minQ = (primaryMode == EspressoRL::StylePumpMode::Flow && maxQ >= 4.5f) ? 1.0f : 0.4f;

    const float dose = (std::isfinite(prof.dose) && prof.dose >= 6.0f && prof.dose <= 30.0f)
                           ? prof.dose
                           : std::clamp(nominalDoseG, 6.0f, 30.0f);
    const float totalVol = prof.getTotalVolume();
    const float ratio = (std::isfinite(totalVol) && totalVol >= 10.0f) ? std::clamp(totalVol / dose, 1.0f, 5.0f) : 2.0f;
    const float tempC =
        (std::isfinite(prof.temperature) && prof.temperature >= 70.0f && prof.temperature <= 105.0f) ? prof.temperature
                                                                                                    : 93.0f;

    EspressoRL::BrewStylePrior sp;
    sp.minPressureBar = minP;
    sp.maxPressureBar = std::max(minP + 0.5f, maxP);
    sp.minFlowMlS = minQ;
    sp.maxFlowMlS = std::max(minQ + 0.5f, maxQ);
    sp.defaultBrewRatio = ratio;
    sp.primaryPumpMode = primaryMode;
    sp.defaultTemperatureC = tempC;
    return sp.isValid() ? sp : EspressoRL::BrewStylePrior::openAdaptive();
}

void populateRecommendationGrinderMetadata(Controller *controller, AutoTuning::Recommendation &rec) {
    if (controller == nullptr) {
        return;
    }
    const Settings &settings = controller->getSettings();
    const String activeGrinderId = settings.getRLGrinderContextId();
    if (!activeGrinderId.isEmpty() && !rec.grinderContextId.empty() && activeGrinderId.c_str() != rec.grinderContextId) {
        return;
    }
    std::string rebaseReason;
    if (AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, rec, rebaseReason)) {
        return;
    }
    auto recipe = makePsramUnique<AutoTuning::RecipeSnapshot>();
    if (!recipe) {
        return;
    }
    AutoTuningPayloadMetadata::captureRecipe(controller, *recipe);
    const auto &g = recipe->grinder;
    if (!g.contextId.empty() && !rec.grinderContextId.empty() && g.contextId != rec.grinderContextId) {
        return;
    }
    if (!g.calibrationMode.empty()) {
        rec.grinderCalibrationMode = g.calibrationMode;
    }
    if (!g.adjustmentMode.empty()) {
        rec.grinderAdjustmentMode = g.adjustmentMode;
    }
    if (!g.stepDirection.empty()) {
        rec.stepDirection = g.stepDirection;
    }
    if (!g.referenceLabel.empty()) {
        rec.referenceLabel = g.referenceLabel;
    }
    rec.micronsPerStep = g.micronsPerStep;
    rec.currentAbsoluteStep = g.currentAbsoluteStep;
    rec.absoluteReferenceStep = g.absoluteReferenceStep;
    if (g.absoluteReferenceStep.has_value() && std::isfinite(*g.absoluteReferenceStep) &&
        std::isfinite(rec.projectedRelativeStepFromReference)) {
        rec.projectedAbsoluteStep = *g.absoluteReferenceStep + rec.projectedRelativeStepFromReference;
    }
    if (g.micronsPerStep.has_value() && std::isfinite(*g.micronsPerStep) && *g.micronsPerStep > 0.0f) {
        const float dirSign = (rec.stepDirection == "higher_is_coarser") ? -1.0f : 1.0f;
        rec.grindDeltaMicronsFromCurrent = rec.grindDeltaStepsFromCurrent * (*g.micronsPerStep) * dirSign;
        rec.projectedRelativeMicronsFromReference =
            rec.projectedRelativeStepFromReference * (*g.micronsPerStep) * dirSign;
    }
}

std::uint8_t encodeRecMode(AutoTuning::RecommendationMode mode) {
    return (mode == AutoTuning::RecommendationMode::RestoreBest) ? 1u : 0u;
}

AutoTuning::RecommendationMode decodeRecMode(std::uint8_t v) {
    return (v == 1u) ? AutoTuning::RecommendationMode::RestoreBest
                     : AutoTuning::RecommendationMode::CpboBestIncumbent;
}

std::uint8_t encodeRecStatus(AutoTuning::RecommendationStatus st) {
    switch (st) {
    case AutoTuning::RecommendationStatus::Shown:
        return 1u;
    case AutoTuning::RecommendationStatus::Accepted:
        return 2u;
    case AutoTuning::RecommendationStatus::Ignored:
        return 3u;
    case AutoTuning::RecommendationStatus::Pending:
    default:
        return 0u;
    }
}

AutoTuning::RecommendationStatus decodeRecStatus(std::uint8_t v) {
    switch (v) {
    case 1u:
        return AutoTuning::RecommendationStatus::Shown;
    case 2u:
        return AutoTuning::RecommendationStatus::Accepted;
    case 3u:
        return AutoTuning::RecommendationStatus::Ignored;
    case 0u:
    default:
        return AutoTuning::RecommendationStatus::Pending;
    }
}

bool readFileToPsram(const char *path, std::size_t minBytes, std::size_t maxBytes,
                     std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> &out) {
    out.clear();
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    if (!LittleFSUtil::existsQuietly(path)) {
        return false;
    }
    File f = LittleFS.open(path, FILE_READ);
    if (!f) {
        return false;
    }
    const size_t sz = f.size();
    if (sz < minBytes || sz > maxBytes) {
        f.close();
        return false;
    }
    out.resize(sz);
    const bool ok = (f.read(out.data(), sz) == sz);
    f.close();
    if (!ok) {
        out.clear();
    }
    return ok;
}

#if defined(GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX)
bool parsePinnedPubKeyHex(const char *hexPub, std::uint8_t out[EspressoRL::ED25519_PUBLIC_KEY_BYTES]) {
    if (hexPub == nullptr || std::strlen(hexPub) != 64u) {
        return false;
    }
    auto hexVal = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
        if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
        return -1;
    };
    for (std::size_t i = 0; i < EspressoRL::ED25519_PUBLIC_KEY_BYTES; ++i) {
        const int hi = hexVal(hexPub[2u * i]);
        const int lo = hexVal(hexPub[2u * i + 1u]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}
#endif

} // namespace

struct OnBoardEspressoRLPlugin::Workspace {
    EspressoRL::PreferenceH3Encoder h3;
    EspressoRL::SequenceRbRLEncoder a3;
    EspressoRL::NeubayActorRuntime actor;
    EspressoRL::FollowerValueSurface fv;
    EspressoRL::NeubayActorWorkspace actorWs;
    EspressoRL::BrewStylePrior activeStylePrior = EspressoRL::BrewStylePrior::openAdaptive();
    std::vector<float> activeBeanContext;

    std::string activeContextKey;
    std::string optimizationRunId;
    std::string activeBeanContextId;
    std::string activeGrinderContextId;
    std::string activeProfileId;
    std::string activeProfileLabel;
    std::string activeRawProfileHash;
    AutoTuning::TasteGoal activeTasteGoal = AutoTuning::TasteGoal::balanced();

    struct CpboPoint : EspressoRL::CpboObservedPoint {
        std::string shotId;
        AutoTuning::Timestamp timestamp = 0;
        bool recipeConfirmedForCpbo = true;
        bool hasA3Embedding = false;
        std::array<float, OnBoardStateCodec::A3_EMB_DIM> a3BaseEmb{};
        std::array<float, OnBoardStateCodec::A3_PHYS_DIM> a3Phys8d{};
        float realizedPeakPressureBar = 9.0f;
        float realizedFlowModeFrac = 0.0f;
        float flowCapSaturatedFrac = 0.0f;
        float shotTimeS = 28.0f;
        bool timedOut = false;
        bool hasAppliedTargetRatio = false;
        float appliedTargetRatio = 2.0f;
        bool hasAppliedMaxPressureBar = false;
        float appliedMaxPressureBar = 9.0f;
    };

    struct StoredComparison {
        std::size_t newIdx = 0;
        std::size_t anchorIdx = 0;
        EspressoRL::PreferenceLabel label = EspressoRL::PreferenceLabel::TIE;
        bool forActorHistory = false; // True only for Stage 2 (post-dial-in / manual fine-tuning) comparisons.
    };

    OnBoardOpt::ControlMode controlMode = OnBoardOpt::ControlMode::NeubayRL2D;
    std::vector<CpboPoint> points;
    std::vector<StoredComparison> comparisons;
    EspressoRL::Level1TrustRegionState trustRegion;
    bool hasLatestRecommendation = false;
    AutoTuning::Recommendation latestRecommendation;
    bool hasLastShotRecipe = false;
    float lastShotHydraulicGrindSteps = 0.0f;
    float lastShotDoseG = 18.0f;

    std::size_t bestPointIndex = 0;
    bool hasBestPoint = false;
    std::string lastShotId;
    AutoTuning::Timestamp lastShotAt = 0;
    float lastShotTimeS = 0.0f;
    float lastShotBeverageOutG = 0.0f;
    float lastShotTargetYieldG = 0.0f;
    std::string lastRecommendationId;
    AutoTuning::Timestamp lastRecommendationAt = 0;
    int localShotCount = 0;
    uint32_t lastActorTickUs = 0;
    uint32_t lastCpboFitMs = 0;
    bool lastCpboCancelled = false;
    std::string lastOuterErrorReason;
    bool backfillAttempted = false;

    // Unified Switching-Cost Stackelberg live intent + replay hysteresis memory (persisted in V8).
    bool hasActiveUnifiedIntent = false;
    EspressoRL::UnifiedIntentPoint activeUnifiedIntent{};
    float activeUnifiedYieldMinMult = 0.88f;
    float activeUnifiedYieldMaxMult = 1.12f;
    EspressoRL::UnifiedDecisionAxis unifiedLastAxis = EspressoRL::UnifiedDecisionAxis::ProfileIntent;
    std::string unifiedLastRegime;
    EspressoRL::UnifiedReplayMemory unifiedMemory{};
    bool hasLastUnifiedProposal = false;
    EspressoRL::UnifiedStackelbergProposal lastUnifiedProposal{};

    Workspace() { resetContext("", "", "", "", "", "", AutoTuning::TasteGoal::balanced()); }

    std::size_t countActorHistoryComparisons() const {
        std::size_t n = 0;
        for (const auto &cmp : comparisons) {
            if (cmp.forActorHistory && cmp.label != EspressoRL::PreferenceLabel::TIE) {
                ++n;
            }
        }
        return n;
    }

    bool hasActiveEncoder() const {
        return actor.isLoaded() && (actor.usesSequenceA3Encoder() ? a3.isLoaded() : h3.isLoaded());
    }

    EspressoRL::SequencePrecomputedHistory buildSequencePreferenceHistory() const {
        EspressoRL::SequencePrecomputedHistory hist;
        std::vector<bool> includedPoint(points.size(), false);
        auto toPreShot = [](const CpboPoint &pt) {
            EspressoRL::SequencePrecomputedShot s;
            s.baseEmb.assign(pt.a3BaseEmb.begin(), pt.a3BaseEmb.end());
            s.phys8d = pt.a3Phys8d;
            return s;
        };
        for (const auto &cmp : comparisons) {
            if (!cmp.forActorHistory || cmp.newIdx >= points.size() || cmp.anchorIdx >= points.size()) {
                continue;
            }
            const auto &pNew = points[cmp.newIdx];
            const auto &pAnc = points[cmp.anchorIdx];
            if (!pNew.hasA3Embedding || !pAnc.hasA3Embedding) {
                continue;
            }
            if (cmp.label == EspressoRL::PreferenceLabel::NEW_BETTER) {
                hist.comparisons.push_back(EspressoRL::SequencePrecomputedPair{toPreShot(pNew), toPreShot(pAnc), 1.0f});
                includedPoint[cmp.newIdx] = true;
                includedPoint[cmp.anchorIdx] = true;
            } else if (cmp.label == EspressoRL::PreferenceLabel::ANCHOR_BETTER) {
                hist.comparisons.push_back(EspressoRL::SequencePrecomputedPair{toPreShot(pAnc), toPreShot(pNew), 1.0f});
                includedPoint[cmp.newIdx] = true;
                includedPoint[cmp.anchorIdx] = true;
            }
        }
        // Only include Stage 2 shots in priorShots so A3's e_mean anchor is never pulled
        // toward coarse/fine Stage 1 grind-exploration outliers.
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (includedPoint[i] && points[i].hasA3Embedding) {
                hist.priorShots.push_back(toPreShot(points[i]));
            }
        }
        return hist;
    }

    EspressoRL::BeanPreferenceHistory buildBeanPreferenceHistory() const {
        EspressoRL::BeanPreferenceHistory hist;
        std::vector<bool> includedPoint(points.size(), false);
        for (const auto &cmp : comparisons) {
            if (!cmp.forActorHistory || cmp.newIdx >= points.size() || cmp.anchorIdx >= points.size()) {
                continue;
            }
            const auto &pNew = points[cmp.newIdx];
            const auto &pAnc = points[cmp.anchorIdx];
            if (!pNew.hasRewardFeatures || !pAnc.hasRewardFeatures) {
                continue;
            }
            if (cmp.label == EspressoRL::PreferenceLabel::NEW_BETTER) {
                hist.comparisons.push_back(
                    EspressoRL::HistoricalPreferencePair{pNew.rewardFeatures, pAnc.rewardFeatures, 1.0f});
                includedPoint[cmp.newIdx] = true;
                includedPoint[cmp.anchorIdx] = true;
            } else if (cmp.label == EspressoRL::PreferenceLabel::ANCHOR_BETTER) {
                hist.comparisons.push_back(
                    EspressoRL::HistoricalPreferencePair{pAnc.rewardFeatures, pNew.rewardFeatures, 1.0f});
                includedPoint[cmp.newIdx] = true;
                includedPoint[cmp.anchorIdx] = true;
            }
        }
        // Only include Stage 2 shots in priorShotFeatures so H3's x_mean_std anchor is never
        // pulled toward coarse/fine Stage 1 grind-exploration outliers.
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (includedPoint[i] && points[i].hasRewardFeatures) {
                hist.priorShotFeatures.push_back(points[i].rewardFeatures);
            }
        }
        return hist;
    }

    void resetCpboRunOnly(OnBoardOpt::ControlMode mode) {
        controlMode = mode;
        const std::string runKey = activeContextKey.empty()
                                       ? ""
                                       : (activeContextKey + "|" + OnBoardOpt::controlModeKey(mode));
        optimizationRunId = runKey.empty() ? "" : makeRunId(runKey);
        points.clear();
        comparisons.clear();
        trustRegion = EspressoRL::Level1TrustRegionState{};
        trustRegion.center.assign(3u, 0.5);
        trustRegion.length = 0.45;
        hasLatestRecommendation = false;
        latestRecommendation = AutoTuning::Recommendation{};
        bestPointIndex = 0;
        hasBestPoint = false;
        localShotCount = 0;
        hasActiveUnifiedIntent = false;
        activeUnifiedIntent = EspressoRL::UnifiedIntentPoint{};
        activeUnifiedYieldMinMult = 0.88f;
        activeUnifiedYieldMaxMult = 1.12f;
        unifiedLastAxis = EspressoRL::UnifiedDecisionAxis::ProfileIntent;
        unifiedLastRegime.clear();
        unifiedMemory = EspressoRL::UnifiedReplayMemory{};
        hasLastUnifiedProposal = false;
        lastUnifiedProposal = EspressoRL::UnifiedStackelbergProposal{};
        lastCpboCancelled = false;
        lastOuterErrorReason.clear();
        backfillAttempted = false;
    }

    void resetContext(const std::string &ctxKey, const std::string &beanId, const std::string &grinderId,
                      const std::string &profileId, const std::string &profileLabel, const std::string &rawHash,
                      const AutoTuning::TasteGoal &goal,
                      OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::NeubayRL2D) {
        activeContextKey = ctxKey;
        activeBeanContextId = beanId;
        activeGrinderContextId = grinderId;
        activeProfileId = profileId;
        activeProfileLabel = profileLabel;
        activeRawProfileHash = rawHash;
        activeTasteGoal = goal;
        hasLastShotRecipe = false;
        lastShotHydraulicGrindSteps = 0.0f;
        lastShotDoseG = 18.0f;
        resetCpboRunOnly(mode);
    }

    int findPointByShotId(const std::string &shotId) const {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (points[i].shotId == shotId) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }
};

OnBoardEspressoRLPlugin OnBoardEspressoRL;

OnBoardEspressoRLPlugin::OnBoardEspressoRLPlugin() = default;
OnBoardEspressoRLPlugin::~OnBoardEspressoRLPlugin() = default;

void OnBoardEspressoRLPlugin::setup(Controller *ctrl, PluginManager *pm) {
    controller_ = ctrl;
    pluginManager_ = pm;

    if (controller_ != nullptr) {
        const Settings &s = controller_->getSettings();
        shadowModeOnly_.store(s.isRLOnBoardShadowOnly(), std::memory_order_release);
        shadowLoggingEnabled_.store(s.isRLOnBoardShadowLogging(), std::memory_order_release);
    }

    workspace_ = makePsramUnique<Workspace>();
    if (workspace_) {
        workspace_->resetCpboRunOnly(effectiveControlMode());
    }
    workspaceReady_.store(workspace_ != nullptr, std::memory_order_release);

    if (controller_ != nullptr) {
        controller_->setOnBoardOptimizer(this);
    }

    // Dedicated Core-1 background worker for model loading, between-shot CPBO optimization, and flash persistence.
    if (xTaskCreatePinnedToCore(workerTaskEntry, "OnBoardEspressoRL", 10240, this, 1, &workerTaskHandle_, 1) !=
        pdPASS) {
        workerTaskHandle_ = nullptr;
        workspaceReady_.store(false, std::memory_order_release);
        ESP_LOGE(LOG_TAG, "Failed to create Core-1 OnBoardEspressoRL worker task");
        return;
    }

    {
        WorkItem loadWork;
        loadWork.kind = WorkKind::LoadPersistedState;
        enqueueWork(std::move(loadWork));
    }

    pm->on("controller:brew:start", [this](Event const &) { brewActive_.store(true, std::memory_order_release); });
    pm->on("controller:brew:end", [this](Event const &) { brewActive_.store(false, std::memory_order_release); });
    pm->on("ota:update:start", [this](Event const &) { otaActive_.store(true, std::memory_order_release); });
    pm->on("ota:update:phase", [this](Event const &ev) {
        const int ph = ev.getInt("phase");
        if (ph == 4 || ph == 5) {
            otaActive_.store(false, std::memory_order_release);
        }
    });

    pm->on("rl:preference", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        AutoTuning::PreferenceFeedback const *pref = event.getPayload<AutoTuning::PreferenceFeedback>();
        if (pref == nullptr || pref->newShotId.empty() || pref->anchorShotId.empty() ||
            pref->newShotId == pref->anchorShotId) {
            event.setInt("decision_persisted", 0);
            return;
        }
        if (pref->label == AutoTuning::PreferenceLabel::Abstain) {
            const bool cpboActive =
                controller_ != nullptr &&
                AutoTuning::Router(controller_->getSettings().getRLOptimizerConfiguration()).optimizationActive();
            if (cpboActive) {
                WorkItem exploreWork;
                exploreWork.kind = WorkKind::ProposeExploration;
                exploreWork.explorationSourceShotId = pref->newShotId;
                enqueueWork(std::move(exploreWork));
            }
            event.setInt("decision_persisted", 1);
            return;
        }
        auto prefCopy = makePsramUnique<AutoTuning::PreferenceFeedback>(*pref);
        if (!prefCopy) {
            event.setInt("decision_persisted", 0);
            return;
        }
        WorkItem work;
        work.kind = WorkKind::ProcessPreference;
        work.preference = std::move(prefCopy);
        event.setInt("decision_persisted", enqueueWork(std::move(work)) ? 1 : 0);
    });

    pm->on("rl:recommendation:apply", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        const String recId = event.getString("recommendation_id");
        if (!recId.isEmpty()) {
            event.setInt("decision_persisted", applyLatestRecommendation(recId.c_str()) ? 1 : 0);
        }
    });

    pm->on("rl:recommendation:ignore", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        const String recId = event.getString("recommendation_id");
        if (!recId.isEmpty()) {
            event.setInt("decision_persisted", ignoreLatestRecommendation(recId.c_str()) ? 1 : 0);
        }
    });

    pm->on("rl:optimization:stop-best", [this](Event &event) { handleStopBest(event); });
    pm->on("rl:optimization:auto-converged", [this](Event const &) { handleAutoConverged(); });
    pm->on("rl:onboard:clear-taste-history", [this](Event const &) { handleClearTasteHistory(); });
    pm->on("rl:optimization:resume-exploration", [this](Event &event) { handleResumeExploration(event); });

    pm->on("rl:local:reset", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        WorkItem work;
        work.kind = WorkKind::ResetContext;
        enqueueWork(std::move(work));
    });

    pm->on("rl:status:refresh", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    });

    pm->on("rl:settings:changed", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        if (workspace_) {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            workspace_->backfillAttempted = false;
        }
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    });

    pm->on("rl:taste-goal:changed", [this](Event const &) {
        if (!isOnBoardSelected() || !workspace_) {
            return;
        }
        bool clearedAny = false;
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_->hasLatestRecommendation) {
                workspace_->hasLatestRecommendation = false;
                workspace_->latestRecommendation = AutoTuning::Recommendation{};
                clearedAny = true;
            }
        }
        if (clearedAny && pluginManager_ != nullptr) {
            Event cleared;
            cleared.id = "rl:recommendation:cleared";
            pluginManager_->trigger(cleared);
            WorkItem persistWork;
            persistWork.kind = WorkKind::PersistState;
            enqueueWork(std::move(persistWork));
        }
    });

    ESP_LOGI(LOG_TAG, "OnBoardEspressoRL ready on Core 1 (NEUBAY v6_deepsets + 2D CPBO, shadowModeOnly=%d)",
             shadowModeOnly_.load() ? 1 : 0);
}

void OnBoardEspressoRLPlugin::loop() {
    drainMainThreadEvents();
    if (!isOnBoardSelected() || brewActive_.load(std::memory_order_acquire)) {
        return;
    }
    const uint32_t now = millis();
    if (lastStatusPublishMs_ == 0 || static_cast<uint32_t>(now - lastStatusPublishMs_) >= 15000u) {
        lastStatusPublishMs_ = now;
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    }
}

bool OnBoardEspressoRLPlugin::isOnBoardSelected() const {
    if (controller_ == nullptr) {
        return false;
    }
    const AutoTuning::Router router(controller_->getSettings().getRLOptimizerConfiguration());
    return router.useOnBoardOptimizer();
}

std::string OnBoardEspressoRLPlugin::machineId() const {
    const String mac = WiFi.macAddress();
    return AutoTuning::canonicalMachineIdFromMac(mac.c_str());
}

std::string OnBoardEspressoRLPlugin::activeContextKey() const {
    if (controller_ == nullptr) {
        return "";
    }
    const Settings &s = controller_->getSettings();
    const String bean = s.getRLBeanContextId();
    const String grinder = s.getRLGrinderContextId();
    String profId;
    if (auto *pm = controller_->getProfileManager()) {
        profId = pm->getSelectedProfile().id;
    }
    return std::string(bean.c_str()) + "|" + std::string(grinder.c_str()) + "|" + std::string(profId.c_str());
}

bool OnBoardEspressoRLPlugin::enqueueWork(WorkItem item) {
    if (!workspaceReady_.load(std::memory_order_acquire)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(workQueueMutex_);
    if (workQueue_.size() >= 24) {
        return false;
    }
    workQueue_.push_back(std::move(item));
    return true;
}

void OnBoardEspressoRLPlugin::queueMainThreadEvent(Event event) {
    std::lock_guard<std::mutex> lock(mainEventMutex_);
    if (mainThreadEvents_.size() < 32) {
        mainThreadEvents_.push_back(std::move(event));
    }
}

void OnBoardEspressoRLPlugin::drainMainThreadEvents() {
    if (pluginManager_ == nullptr) {
        return;
    }
    for (int i = 0; i < 8; ++i) {
        Event ev;
        {
            std::lock_guard<std::mutex> lock(mainEventMutex_);
            if (mainThreadEvents_.empty()) {
                return;
            }
            ev = std::move(mainThreadEvents_.front());
            mainThreadEvents_.pop_front();
        }
        pluginManager_->trigger(ev);
    }
}

void OnBoardEspressoRLPlugin::setShadowModeOnly(bool shadowOnly) {
    shadowModeOnly_.store(shadowOnly, std::memory_order_release);
    if (workspaceReady_.load(std::memory_order_acquire)) {
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    }
}

AutoTuning::OnBoardRuntimeTelemetry OnBoardEspressoRLPlugin::runtimeTelemetry() const {
    std::lock_guard<std::mutex> lock(telemetryMutex_);
    AutoTuning::OnBoardRuntimeTelemetry out = cachedTelemetry_;
    out.shadowModeOnly = shadowModeOnly_.load(std::memory_order_acquire);
    out.shadowLoggingEnabled = shadowLoggingEnabled_.load(std::memory_order_acquire);
    out.controlMode = static_cast<std::uint8_t>(effectiveControlMode());
    return out;
}

bool OnBoardEspressoRLPlugin::onLiveShotStarted(AutoTuning::LiveShotStarted const &event) {
    if (!isOnBoardSelected() || !workspace_) {
        return false;
    }
    brewActive_.store(true, std::memory_order_release);
    liveSampleCount_ = 0;
    maxLiveWeightG_ = 0.0f;
    liveValveLatchStarted_ = false;
    liveIsAdaptiveProfile_ = false;
    liveUseFullEnvelope_ = false;
    liveHasTightYieldCorridor_ = false;
    liveYieldMinMult_ = -1.0f;
    liveYieldMaxMult_ = -1.0f;
    currentLiveShotId_ = event.shotId;

    if (!isLiveRlEvaluationEnabled() || !modelsLoaded_.load(std::memory_order_acquire)) {
        return false;
    }

    EspressoRL::BrewStylePrior stylePrior = EspressoRL::BrewStylePrior::openAdaptive();
    float dose = 18.0f;
    float yieldHint = 36.0f;

    if (controller_ != nullptr) {
        AutoTuning::RecipeSnapshot recipe;
        AutoTuningPayloadMetadata::captureRecipe(controller_, recipe);
        const Settings &s = controller_->getSettings();
        dose = recipe.doseTargetG.value_or(static_cast<float>(s.getTargetGrindVolume()));
        if (!std::isfinite(dose) || dose <= 1.0f) {
            dose = 0.0f;
        }
        if (auto *pm = controller_->getProfileManager()) {
            const Profile &sel = pm->getSelectedProfile();
            if (sel.utility) {
                return false;
            }
            liveIsAdaptiveProfile_ = (sel.id == ADAPTIVE_RL_PROFILE_ID);
            if (dose <= 1.0f && std::isfinite(sel.dose) && sel.dose > 1.0f) {
                dose = sel.dose;
            }
            if (dose <= 1.0f) {
                dose = 18.0f;
            }
            stylePrior = deriveStylePriorFromProfile(sel, dose);
            stylePrior = EspressoRL::applyControlModeOverride(
                stylePrior, EspressoRL::sanitizeControlModeOverride(
                                static_cast<std::uint8_t>(controller_->getSettings().getRLLiveAssistPumpMode())));
            // On [RL] Adaptive Espresso, never feed back the EMA-updated fallback volumetric stop
            // weight as yieldHint; always pass the neutral training nominal (2.0 * dose). Standard
            // profiles keep their explicit target yield (e.g. 58 g Soup, 28 g Ristretto).
            yieldHint = EspressoRL::resolveTargetYieldHintG(liveIsAdaptiveProfile_, sel.getTotalVolume(), dose,
                                                            stylePrior);
        } else {
            if (dose <= 1.0f) {
                dose = 18.0f;
            }
            stylePrior = EspressoRL::applyControlModeOverride(
                stylePrior, EspressoRL::sanitizeControlModeOverride(
                                static_cast<std::uint8_t>(controller_->getSettings().getRLLiveAssistPumpMode())));
            yieldHint = stylePrior.suggestedYieldG(dose);
        }
    }

    liveDoseG_ = dose;
    liveTargetYieldG_ = std::clamp(yieldHint, 15.0f, 85.0f);
    {
        const EspressoRL::InitialLiveTargets initPreview = EspressoRL::resolveInitialLiveTargets(
            true, stylePrior, EspressoRL::PolicySafetyConfig{}, EspressoRL::PumpMode::PRESSURE, 0.0f, 0.0f);
        livePrevPressureTargetBar_ = initPreview.pressureTargetBar;
        livePrevFlowTargetMlS_ = initPreview.flowTargetMlS;
        livePrevPumpMode_ = static_cast<std::uint8_t>(initPreview.pumpMode);
    }
    livePrevYieldStopG_ = liveTargetYieldG_;

    std::string activeBeanId;
    bool cpboDialInActive = false;
    bool tasteLearningEnabled = false;
    bool isFullAdaptiveMode = false;
    EspressoRL::StylePumpMode pumpModeOverride = EspressoRL::StylePumpMode::Adaptive;
    if (controller_ != nullptr) {
        const Settings &s = controller_->getSettings();
        activeBeanId = s.getRLBeanContextId().c_str();
        cpboDialInActive = AutoTuning::Router(s.getRLOptimizerConfiguration()).optimizationActive();
        tasteLearningEnabled = s.isRLOnBoardTasteLearning();
        isFullAdaptiveMode = (s.getRLUnifiedControlMode() == 1);
        pumpModeOverride =
            EspressoRL::sanitizeControlModeOverride(static_cast<std::uint8_t>(s.getRLLiveAssistPumpMode()));
    }

    liveUseFullEnvelope_ = liveIsAdaptiveProfile_;

    std::unique_lock<std::mutex> lock(workspaceMutex_, std::try_to_lock);
    if (lock.owns_lock() && workspace_->hasActiveEncoder()) {
        const bool hasMatchingBean = !activeBeanId.empty() && workspace_->activeBeanContextId == activeBeanId;
        const bool useUnifiedIntent = isFullAdaptiveMode && hasMatchingBean && workspace_->hasActiveUnifiedIntent &&
                                      workspace_->activeUnifiedIntent.isValid();
        if (useUnifiedIntent) {
            double uYieldHint = static_cast<double>(liveTargetYieldG_);
            stylePrior = EspressoRL::unifiedIntentToStylePrior(workspace_->activeUnifiedIntent,
                                                               static_cast<double>(liveDoseG_), uYieldHint, 4.2, 89.0,
                                                               pumpModeOverride, true);
            liveTargetYieldG_ = std::clamp(static_cast<float>(uYieldHint), 15.0f, 85.0f);
            livePrevYieldStopG_ = liveTargetYieldG_;
            const EspressoRL::InitialLiveTargets uInit = EspressoRL::resolveInitialLiveTargets(
                true, stylePrior, EspressoRL::PolicySafetyConfig{}, EspressoRL::PumpMode::PRESSURE, 0.0f, 0.0f);
            livePrevPressureTargetBar_ = uInit.pressureTargetBar;
            livePrevFlowTargetMlS_ = uInit.flowTargetMlS;
            livePrevPumpMode_ = static_cast<std::uint8_t>(uInit.pumpMode);
            liveUseFullEnvelope_ = true;
            liveHasTightYieldCorridor_ = true;
            liveYieldMinMult_ = workspace_->activeUnifiedYieldMinMult;
            liveYieldMaxMult_ = workspace_->activeUnifiedYieldMaxMult;
        }

        workspace_->activeStylePrior = stylePrior;
        liveAppliedShotId_ = currentLiveShotId_;
        liveAppliedTargetRatio_ = std::clamp(liveTargetYieldG_ / std::max(liveDoseG_, 1.0f), 0.4f, 8.0f);
        liveAppliedMaxPressureBar_ = std::clamp(stylePrior.maxPressureBar, 0.5f, 13.0f);
        liveAppliedEnvelopeConfirmed_ = false;
        workspace_->actorWs.resetHidden();
        // Zero-trust staged bean history gating:
        // - In Full-Adaptive mode with an explicit unified intent, u=(ratio, max_P) steers stylePrior + tight
        //   yield corridor directly while the frozen inner actor runs with empty H_bean (verified 6/6 GPU parity).
        // - In Profile-Locked mode, preserve staged Stage 1/2 H_bean gating.
        const bool useBeanHistory =
            !useUnifiedIntent &&
            EspressoRL::shouldUseActorPreferenceHistory(hasMatchingBean, cpboDialInActive,
                                                        workspace_->trustRegion.locallyConverged, tasteLearningEnabled);
        bool ctxOk = false;
        if (workspace_->actor.usesSequenceA3Encoder()) {
            const EspressoRL::SequencePrecomputedHistory seqHist =
                useBeanHistory ? workspace_->buildSequencePreferenceHistory() : EspressoRL::SequencePrecomputedHistory{};
            ctxOk = workspace_->actor.buildRuntimeBeanContextSequence(
                workspace_->a3, seqHist, liveDoseG_, liveTargetYieldG_, 0.0f, &workspace_->activeStylePrior,
                workspace_->activeBeanContext);
        } else {
            const EspressoRL::BeanPreferenceHistory hist =
                useBeanHistory ? workspace_->buildBeanPreferenceHistory() : EspressoRL::BeanPreferenceHistory{};
            ctxOk = workspace_->actor.buildRuntimeBeanContext(workspace_->h3, hist, liveDoseG_, liveTargetYieldG_, 0.0f,
                                                              &workspace_->activeStylePrior,
                                                              workspace_->activeBeanContext);
        }
        if (!ctxOk) {
            workspace_->activeBeanContext.clear();
            return false;
        }
    }
    return true;
}

bool OnBoardEspressoRLPlugin::onLiveShotSample(AutoTuning::LiveShotSample const &event) {
    if (!isOnBoardSelected() || !isLiveRlEvaluationEnabled() || !modelsLoaded_.load(std::memory_order_acquire) ||
        !workspace_ || controller_ == nullptr) {
        return false;
    }
    // Never block the 4 Hz brew loop if Core-1 worker holds the workspace lock briefly.
    std::unique_lock<std::mutex> lock(workspaceMutex_, std::try_to_lock);
    if (!lock.owns_lock() || !workspace_->actor.isLoaded() || workspace_->activeBeanContext.empty()) {
        return false;
    }

    const AutoTuning::ShotSample &smp = event.sample;
    if ((smp.systemInfo & SYSTEM_INFO_EXTENDED_RECORDING) != 0) {
        return true;
    }
    if (shouldSkipLiveSampleForCupRemoval(smp.weight, maxLiveWeightG_)) {
        return true;
    }

    // Step only once brew valve opens (`valve_open: 0 -> 1`).
    if (!liveValveLatchStarted_ && !smp.valveOpen) {
        return true;
    }

    LiveLeasePumpMode phaseBaseMode = LiveLeasePumpMode::SIMPLE;
    float basePressureBar = 0.0f;
    float baseFlowMlS = 0.0f;
    {
        std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
        Process *proc = controller_->getProcess();
        if (proc != nullptr && proc->getType() == MODE_BREW) {
            auto *bp = static_cast<BrewProcess *>(proc);
            if (bp->isAdvancedPump()) {
                phaseBaseMode = (bp->getBasePumpTarget() == PumpTarget::PUMP_TARGET_FLOW)
                                    ? LiveLeasePumpMode::FLOW
                                    : LiveLeasePumpMode::PRESSURE;
                basePressureBar = bp->getBasePumpPressure();
                baseFlowMlS = bp->getBasePumpFlow();
            }
        }
    }

    if (!liveValveLatchStarted_) {
        liveValveLatchStarted_ = true;
        const EspressoRL::InitialLiveTargets initTargets = EspressoRL::resolveInitialLiveTargets(
            liveUseFullEnvelope_, workspace_->activeStylePrior, workspace_->actor.safetyConfig(),
            mapLeaseToCoreMode(phaseBaseMode), basePressureBar, baseFlowMlS);
        livePrevPressureTargetBar_ = initTargets.pressureTargetBar;
        livePrevFlowTargetMlS_ = initTargets.flowTargetMlS;
        livePrevPumpMode_ = static_cast<std::uint8_t>(initTargets.pumpMode);
    }

    EspressoRL::LivePolicyTelemetry tel;
    tel.pressureBar = std::isfinite(smp.pressure) ? std::max(0.0f, smp.pressure) : 0.0f;
    tel.pumpFlowMlS = std::isfinite(smp.pumpFlow) ? std::max(0.0f, smp.pumpFlow) : 0.0f;
    tel.beverageFlowGS = AutoTuning::selectBeverageFlowGS(smp);
    tel.weightG = std::isfinite(smp.weight) ? std::max(0.0f, smp.weight) : 0.0f;
    tel.waterPumpedMl = std::max(0.0f, smp.waterPumped.value_or(0.0f));
    tel.temperatureC = (std::isfinite(smp.temperature) && smp.temperature >= 60.0f && smp.temperature <= 115.0f)
                           ? smp.temperature
                           : workspace_->activeStylePrior.defaultTemperatureC;
    tel.elapsedS = static_cast<float>(smp.elapsedMs) / 1000.0f;
    tel.prevPressureTargetBar = livePrevPressureTargetBar_;
    tel.prevFlowTargetMlS = livePrevFlowTargetMlS_;
    tel.prevYieldStopG = livePrevYieldStopG_;
    tel.targetYieldHintG = liveTargetYieldG_;
    tel.prevPumpMode = static_cast<EspressoRL::PumpMode>(livePrevPumpMode_);

    EspressoRL::ControlCommand cmd{};
    const uint32_t t0Us = micros();
    const bool ok = workspace_->actor.actSafeWithYieldCorridor(
        tel, workspace_->activeBeanContext.data(), workspace_->activeBeanContext.size(), &workspace_->activeStylePrior,
        liveHasTightYieldCorridor_ ? liveYieldMinMult_ : -1.0f, liveHasTightYieldCorridor_ ? liveYieldMaxMult_ : -1.0f,
        workspace_->actorWs, cmd, 0.25f);
    workspace_->lastActorTickUs = static_cast<uint32_t>(micros() - t0Us);
    if (!ok || cmd.fallbackUsed) {
        return true;
    }

    livePrevPressureTargetBar_ = cmd.pressureTargetBar;
    livePrevFlowTargetMlS_ = cmd.flowTargetMlS;
    livePrevYieldStopG_ = cmd.yieldStopG;
    livePrevPumpMode_ = static_cast<std::uint8_t>(cmd.pumpMode);
    ++liveSampleCount_;

    const bool shadow = shadowModeOnly_.load(std::memory_order_acquire);

    LiveBrewLeaseCommand leaseCmd;
    leaseCmd.mode =
        resolveStandardProfileLeaseMode(mapCoreToLeaseMode(cmd.pumpMode), phaseBaseMode, liveUseFullEnvelope_);
    leaseCmd.pressureTargetBar = cmd.pressureTargetBar;
    leaseCmd.flowTargetMlS = cmd.flowTargetMlS;
    leaseCmd.leaseDurationMs = LIVE_LEASE_DURATION_MS;
    leaseCmd.shadowOnly = shadow;
    leaseCmd.fullEnvelopeMode = liveUseFullEnvelope_;
    leaseCmd.hasYieldStopTarget = liveUseFullEnvelope_;
    leaseCmd.yieldStopTargetG = cmd.yieldStopG;
    controller_->applyLeasedLiveBrewTarget(leaseCmd, shadow);

    if ((liveSampleCount_ % 4u) == 0u) {
        ESP_LOGI(LOG_TAG, "[%s] t=%.1fs mode=%u rlP=%.2f rlQ=%.2f rlY=%.1f dt=%luus",
                 shadow ? "SHADOW" : "LIVE", tel.elapsedS, static_cast<unsigned>(leaseCmd.mode), cmd.pressureTargetBar,
                 cmd.flowTargetMlS, cmd.yieldStopG, static_cast<unsigned long>(workspace_->lastActorTickUs));

        LiveBrewLeaseDiagnostics leaseDiag{};
        float effectiveP = cmd.pressureTargetBar;
        float effectiveQ = cmd.flowTargetMlS;
        {
            std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
            Process *proc = controller_->getProcess();
            if (proc != nullptr && proc->getType() == MODE_BREW) {
                auto *bp = static_cast<BrewProcess *>(proc);
                leaseDiag = bp->getLiveLeaseDiagnostics();
                if (bp->isAdvancedPump()) {
                    basePressureBar = bp->getBasePumpPressure();
                    baseFlowMlS = bp->getBasePumpFlow();
                    if (leaseDiag.currentlyActive) {
                        effectiveP = bp->getPumpPressure();
                        effectiveQ = bp->getPumpFlow();
                    }
                }
            }
        }
        AutoTuning::OnBoardRuntimeTelemetry tele;
        tele.ready = workspaceReady_.load(std::memory_order_acquire);
        tele.shadowModeOnly = shadow;
        tele.shadowLoggingEnabled = shadowLoggingEnabled_.load(std::memory_order_acquire);
        tele.controlMode = static_cast<std::uint8_t>(effectiveControlMode());
        tele.persistedStateLoaded = persistedStateLoaded_.load(std::memory_order_acquire);
        tele.persistenceAvailable = persistenceAvailable_.load(std::memory_order_acquire);
        tele.priorLoaded = modelsLoaded_.load(std::memory_order_acquire);
        tele.cpboPointCount = workspace_->points.size();
        tele.cpboComparisonCount = workspace_->comparisons.size();
        tele.lastMpcFitUs = workspace_->lastActorTickUs;
        tele.lastCpboFitMs = workspace_->lastCpboFitMs;
        tele.lastLiveActive = true;
        tele.lastLiveMode = static_cast<std::uint8_t>(leaseCmd.mode);
        tele.lastBasePressureBar = basePressureBar;
        tele.lastMpcPressureBar = shadow ? cmd.pressureTargetBar : effectiveP;
        tele.lastBaseFlowMlS = baseFlowMlS;
        tele.lastMpcFlowMlS = shadow ? cmd.flowTargetMlS : effectiveQ;
        tele.lastKfOffset = cmd.yieldStopG;
        tele.leaseEvaluatedCount = leaseDiag.evaluatedCount;
        tele.leaseShadowCount = leaseDiag.shadowCount;
        tele.leaseAppliedCount = leaseDiag.appliedCount;
        tele.leaseRejectedCount = leaseDiag.rejectedCount;
        tele.leaseExpiredCount = leaseDiag.expiredCount;
        {
            std::lock_guard<std::mutex> tLock(telemetryMutex_);
            cachedTelemetry_ = tele;
        }
        publishLiveTelemetryEvent(tele);
    }
    return true;
}

bool OnBoardEspressoRLPlugin::onLiveShotEnded(AutoTuning::LiveShotEnded const &) {
    brewActive_.store(false, std::memory_order_release);
    liveValveLatchStarted_ = false;
    LiveBrewLeaseDiagnostics leaseDiag{};
    if (controller_ != nullptr) {
        std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
        Process *last = controller_->getLastProcess();
        if (last != nullptr && last->getType() == MODE_BREW) {
            auto *bp = static_cast<BrewProcess *>(last);
            bp->clearLiveControlLease();
            leaseDiag = bp->getLiveLeaseDiagnostics();
            if (leaseDiag.evaluatedCount > 0) {
                ESP_LOGI(LOG_TAG, "Shot lease summary: eval=%lu shadow=%lu applied=%lu rej=%lu exp=%lu",
                         static_cast<unsigned long>(leaseDiag.evaluatedCount),
                         static_cast<unsigned long>(leaseDiag.shadowCount),
                         static_cast<unsigned long>(leaseDiag.appliedCount),
                         static_cast<unsigned long>(leaseDiag.rejectedCount),
                         static_cast<unsigned long>(leaseDiag.expiredCount));
            }
        }
    }

    liveAppliedEnvelopeConfirmed_ = (leaseDiag.appliedCount > 0u);

    AutoTuning::OnBoardRuntimeTelemetry tele = runtimeTelemetry();
    tele.lastLiveActive = false;
    tele.leaseEvaluatedCount = leaseDiag.evaluatedCount;
    tele.leaseShadowCount = leaseDiag.shadowCount;
    tele.leaseAppliedCount = leaseDiag.appliedCount;
    tele.leaseRejectedCount = leaseDiag.rejectedCount;
    tele.leaseExpiredCount = leaseDiag.expiredCount;
    {
        std::lock_guard<std::mutex> tLock(telemetryMutex_);
        cachedTelemetry_ = tele;
    }
    publishLiveTelemetryEvent(tele);
    return true;
}

AutoTuning::ShotSubmissionResult OnBoardEspressoRLPlugin::submitShot(AutoTuning::ShotRecord const &shot,
                                                                     AutoTuning::ShotDeliveryAttempt const &attempt) {
    if (!ready() || !isOnBoardSelected()) {
        return {AutoTuning::ShotSubmissionOutcome::NotConnected, "on_board_optimizer_unavailable"};
    }
    auto workShot = makePsramUnique<PendingShotWork>();
    workShot->shotId = shot.shotId;
    workShot->machineId = shot.machineId;
    workShot->beanContextId = shot.recipe.beanContextId;
    workShot->grinderContextId = shot.recipe.grinder.contextId;
    workShot->profileId = shot.profile.id;
    workShot->profileLabel = shot.profile.label;
    workShot->rawProfileHash = shot.profile.rawProfileHash;
    workShot->tasteGoal = shot.recipe.tasteGoal;
    workShot->contextKey =
        workShot->beanContextId + "|" + workShot->grinderContextId + "|" + workShot->profileId;
    workShot->recordRevision = attempt.recordRevision;
    workShot->timestamp = shot.timestamp > 0 ? shot.timestamp : EpochTime::now();
    workShot->relativeGrindSteps = shot.recipe.grinder.relativeStepsFromReference.value_or(0.0f);
    workShot->hydraulicGrindSteps = canonicalFinerGrindSteps(shot.recipe.grinder);
    workShot->higherIsCoarser = (shot.recipe.grinder.stepDirection == "higher_is_coarser");
    workShot->micronsPerStep = shot.recipe.grinder.micronsPerStep;
    workShot->doseG = shot.measuredDoseG.value_or(shot.recipe.doseTargetG.value_or(18.0f));
    workShot->targetYieldG = shot.recipe.targetYieldG.value_or(36.0f);
    workShot->beverageOutG = shot.beverageOutG;
    workShot->shotTimeS = shot.shotTimeS;
    workShot->hasUsableDose = shot.hasUsableDose();
    const bool cpboActive =
        shot.localOptimizationEnabled ||
        (controller_ != nullptr &&
         AutoTuning::Router(controller_->getSettings().getRLOptimizerConfiguration()).optimizationActive());
    const bool tasteOnlyActive =
        !cpboActive && controller_ != nullptr &&
        AutoTuning::Router(controller_->getSettings().getRLOptimizerConfiguration()).tasteLearningActive();
    workShot->localOptimizationEnabled = cpboActive;
    workShot->tasteLearningOnly = tasteOnlyActive;
    workShot->excludeFromOptimization = shot.excludeFromLocalOptimization || shot.utility;
    if (liveAppliedEnvelopeConfirmed_ && !liveAppliedShotId_.empty() && shot.shotId == liveAppliedShotId_) {
        workShot->hasAppliedTargetRatio = true;
        workShot->appliedTargetRatio = liveAppliedTargetRatio_;
        workShot->hasAppliedMaxPressureBar = true;
        workShot->appliedMaxPressureBar = liveAppliedMaxPressureBar_;
        liveAppliedEnvelopeConfirmed_ = false;
        liveAppliedShotId_.clear();
    }
    workShot->samples.assign(shot.samples.begin(), shot.samples.end());

    WorkItem item;
    item.kind = WorkKind::IngestShot;
    item.shot = std::move(workShot);
    if (!enqueueWork(std::move(item))) {
        return {AutoTuning::ShotSubmissionOutcome::RetryableFailure, "on_board_queue_full"};
    }
    return {AutoTuning::ShotSubmissionOutcome::Submitted, "queued_on_board"};
}

bool OnBoardEspressoRLPlugin::submitHydraulicShot(AutoTuning::ShotRecord const &) {
    // VFE Nyström GP has been superseded by the off-board-trained NEUBAY RL Actor + H3 Encoder.
    return false;
}

void OnBoardEspressoRLPlugin::workerTaskEntry(void *arg) {
    static_cast<OnBoardEspressoRLPlugin *>(arg)->workerLoop();
}

void OnBoardEspressoRLPlugin::workerLoop() {
    for (;;) {
        WorkItem item;
        bool hasWork = false;
        {
            std::lock_guard<std::mutex> lock(workQueueMutex_);
            if (!workQueue_.empty()) {
                item = std::move(workQueue_.front());
                workQueue_.pop_front();
                hasWork = true;
            }
        }
        if (hasWork) {
            processWorkItem(item);
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

void OnBoardEspressoRLPlugin::processWorkItem(WorkItem &item) {
    switch (item.kind) {
    case WorkKind::LoadPersistedState:
        loadNeuralModels();
        loadPersistedState();
        maybeBackfillInitialRecommendation();
        publishStatusEvent();
        break;
    case WorkKind::ReloadModels:
        loadNeuralModels();
        publishStatusEvent();
        break;
    case WorkKind::InstallModelOverride:
        if (item.modelOverride) {
            handleInstallModelOverride(*item.modelOverride);
        }
        break;
    case WorkKind::ClearModelOverride:
        handleClearModelOverride(item.clearModelKind);
        break;
    case WorkKind::IngestShot:
        if (item.shot) {
            handleIngestShot(*item.shot);
        }
        break;
    case WorkKind::ProcessPreference:
        if (item.preference) {
            handleProcessPreference(*item.preference);
        }
        break;
    case WorkKind::ProposeExploration:
        proposeExplorationFallback(item.explorationSourceShotId, "_abstain_probe", true);
        break;
    case WorkKind::PersistState:
        savePersistedState();
        break;
    case WorkKind::ResetContext:
        if (workspace_) {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            workspace_->resetContext("", "", "", "", "", "", AutoTuning::TasteGoal::balanced(),
                                     effectiveControlMode());
            syncCachedTelemetryLocked();
        }
        clearPersistedState();
        publishStatusEvent();
        break;
    case WorkKind::RefreshStatus:
        if (workspace_) {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            syncCachedTelemetryLocked();
        }
        maybeBackfillInitialRecommendation();
        publishStatusEvent();
        break;
    }
}

void OnBoardEspressoRLPlugin::syncCachedTelemetryLocked() {
    if (!workspace_) {
        return;
    }
    std::lock_guard<std::mutex> tLock(telemetryMutex_);
    cachedTelemetry_.ready = workspaceReady_.load(std::memory_order_acquire);
    cachedTelemetry_.shadowModeOnly = shadowModeOnly_.load(std::memory_order_acquire);
    cachedTelemetry_.shadowLoggingEnabled = shadowLoggingEnabled_.load(std::memory_order_acquire);
    cachedTelemetry_.controlMode = static_cast<std::uint8_t>(effectiveControlMode());
    cachedTelemetry_.persistedStateLoaded = persistedStateLoaded_.load(std::memory_order_acquire);
    cachedTelemetry_.persistenceAvailable = persistenceAvailable_.load(std::memory_order_acquire);
    cachedTelemetry_.priorLoaded = modelsLoaded_.load(std::memory_order_acquire);
    cachedTelemetry_.bundledModelsAvailable = RlModelBundle::BUNDLED;
    cachedTelemetry_.actorOverrideInstalled = actorOverrideInstalled_.load(std::memory_order_acquire);
    cachedTelemetry_.h3OverrideInstalled = h3OverrideInstalled_.load(std::memory_order_acquire);
    cachedTelemetry_.activeActorBytes = activeActorBytes_.load(std::memory_order_acquire);
    cachedTelemetry_.activeH3Bytes = activeH3Bytes_.load(std::memory_order_acquire);
    cachedTelemetry_.priorConfidence = modelsLoaded_.load(std::memory_order_acquire) ? 1.0f : 0.0f;
    cachedTelemetry_.activeSplineDelta = {0.0f, 0.0f, 0.0f};
    cachedTelemetry_.hasPendingSplineDelta = false;
    cachedTelemetry_.pendingSplineDelta = {0.0f, 0.0f, 0.0f};
    cachedTelemetry_.vfeSampleCount = 0;
    cachedTelemetry_.cpboPointCount = workspace_->points.size();
    cachedTelemetry_.cpboComparisonCount = workspace_->comparisons.size();
    cachedTelemetry_.lastMpcFitUs = workspace_->lastActorTickUs;
    cachedTelemetry_.lastCpboFitMs = workspace_->lastCpboFitMs;
}

void OnBoardEspressoRLPlugin::loadNeuralModels() {
    if (!workspace_) {
        return;
    }
    std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> actorBuf;
    std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> h3Buf;
    const bool hasFsActor = readFileToPsram(ACTOR_MODEL_PATH, EspressoRL::BIN_HEADER_SIZE,
                                            EspressoRL::MAX_ACTOR_BIN_BYTES, actorBuf);
    const bool hasFsH3 =
        readFileToPsram(H3_MODEL_PATH, EspressoRL::BIN_HEADER_SIZE, EspressoRL::MAX_H3_BIN_BYTES, h3Buf);

    const EspressoRL::NeubayModelSource fsActorSrc{hasFsActor ? actorBuf.data() : nullptr,
                                                   hasFsActor ? actorBuf.size() : 0u};
    const EspressoRL::NeubayModelSource fsH3Src{hasFsH3 ? h3Buf.data() : nullptr, hasFsH3 ? h3Buf.size() : 0u};
    const EspressoRL::NeubayModelSource bundledActorSrc{RlModelBundle::actorData(), RlModelBundle::actorSize()};
    const EspressoRL::NeubayModelSource bundledH3Src{RlModelBundle::h3Data(), RlModelBundle::h3Size()};

    auto decodedH3 = makePsramUnique<EspressoRL::PreferenceH3Encoder>();
    auto decodedA3 = makePsramUnique<EspressoRL::SequenceRbRLEncoder>();
    auto decodedActor = makePsramUnique<EspressoRL::NeubayActorRuntime>();
    if (!decodedH3 || !decodedA3 || !decodedActor) {
        modelsLoaded_.store(false, std::memory_order_release);
        return;
    }

    const std::uint8_t *pubKeyPtr = nullptr;
    bool requireSig = false;
#if defined(GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX)
    std::uint8_t pinnedPubKey[EspressoRL::ED25519_PUBLIC_KEY_BYTES]{};
    if (!parsePinnedPubKeyHex(GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX, pinnedPubKey)) {
        modelsLoaded_.store(false, std::memory_order_release);
        ESP_LOGW(LOG_TAG, "Invalid compiled GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX; falling back to 2D BO only");
        return;
    }
    pubKeyPtr = pinnedPubKey;
    requireSig = true;
#endif

    // Load optional Stackelberg Follower Value Surface (`fv.bin`, FVS1) independently of Actor+Encoder
    // so 2D [grind, dose] Candidate A prior-mean BO works whether Live Assist is ON or OFF.
    {
        std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> fvBuf;
        const bool hasFsFv =
            readFileToPsram(FV_MODEL_PATH, EspressoRL::BIN_HEADER_SIZE, EspressoRL::MAX_FV_BIN_BYTES, fvBuf);
        auto decodedFv = makePsramUnique<EspressoRL::FollowerValueSurface>();
        bool fvLoaded = false;
        bool fvFromOverride = false;
        std::size_t fvBytes = 0u;
        if (decodedFv) {
            if (hasFsFv && decodedFv->loadFromBinary(fvBuf.data(), fvBuf.size(), pubKeyPtr, requireSig)) {
                fvLoaded = true;
                fvFromOverride = true;
                fvBytes = fvBuf.size();
            } else if (RlModelBundle::fvData() != nullptr && RlModelBundle::fvSize() > 0u &&
                       decodedFv->loadFromBinary(RlModelBundle::fvData(), RlModelBundle::fvSize(), pubKeyPtr,
                                                 requireSig)) {
                fvLoaded = true;
                fvFromOverride = false;
                fvBytes = RlModelBundle::fvSize();
            }
        }
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (fvLoaded) {
                workspace_->fv = std::move(*decodedFv);
            } else {
                workspace_->fv.clear();
            }
        }
        if (fvLoaded) {
            ESP_LOGI(LOG_TAG, "Loaded verified Follower Value Surface FVS1 (%u B, %s, in=%u, H=%u)",
                     static_cast<unsigned>(fvBytes), fvFromOverride ? "LittleFS override" : "bundled Flash",
                     static_cast<unsigned>(workspace_->fv.inputDim()),
                     static_cast<unsigned>(workspace_->fv.hiddenDim()));
        } else {
            ESP_LOGI(LOG_TAG, "No verified FVS1 fv.bin available; 2D Stackelberg BO will use Darcy fallback prior");
        }
    }

    EspressoRL::NeubayPairLoadResult loadRes{};
    if (!EspressoRL::loadVerifiedNeubayWithEncoder(fsActorSrc, bundledActorSrc, fsH3Src, bundledH3Src, *decodedActor,
                                                   *decodedH3, *decodedA3, loadRes, pubKeyPtr, requireSig)) {
        modelsLoaded_.store(false, std::memory_order_release);
        actorOverrideInstalled_.store(false, std::memory_order_release);
        h3OverrideInstalled_.store(false, std::memory_order_release);
        activeActorBytes_.store(0u, std::memory_order_release);
        activeH3Bytes_.store(0u, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            syncCachedTelemetryLocked();
        }
        ESP_LOGI(LOG_TAG,
                 "No verified NEUBAY Actor+Encoder pair available (fsActor=%d fsEnc=%d bundled=%d); 2D BO fallback active",
                 hasFsActor ? 1 : 0, hasFsH3 ? 1 : 0, RlModelBundle::BUNDLED ? 1 : 0);
        return;
    }

    actorOverrideInstalled_.store(loadRes.usedActorOverride, std::memory_order_release);
    h3OverrideInstalled_.store(loadRes.usedH3Override, std::memory_order_release);
    activeActorBytes_.store(static_cast<std::uint32_t>(loadRes.activeActorBytes), std::memory_order_release);
    activeH3Bytes_.store(static_cast<std::uint32_t>(loadRes.activeH3Bytes), std::memory_order_release);
    modelsLoaded_.store(true, std::memory_order_release);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        workspace_->h3 = std::move(*decodedH3);
        workspace_->a3 = std::move(*decodedA3);
        workspace_->actor = std::move(*decodedActor);
        workspace_->actor.initWorkspace(workspace_->actorWs);
        syncCachedTelemetryLocked();
    }
    const unsigned embDim = loadRes.usedSequenceA3 ? static_cast<unsigned>(workspace_->a3.embDim())
                                                   : static_cast<unsigned>(workspace_->h3.embDim());
    ESP_LOGI(LOG_TAG, "Loaded verified NEUBAY Actor (%u KB, %s, obs=%u, mode=%u) + %s (%u KB, %s, emb=%u)",
             static_cast<unsigned>(loadRes.activeActorBytes / 1024u),
             loadRes.usedActorOverride ? "LittleFS override" : "bundled Flash",
             static_cast<unsigned>(workspace_->actor.obsDim()),
             static_cast<unsigned>(workspace_->actor.historyEncodingMode()),
             loadRes.usedSequenceA3 ? "A3E1" : "H3R1",
             static_cast<unsigned>(loadRes.activeH3Bytes / 1024u),
             loadRes.usedH3Override ? "LittleFS override" : "bundled Flash",
             embDim);
}

bool OnBoardEspressoRLPlugin::installNeuralModelOverride(const char *kind, const std::uint8_t *bytes, std::size_t len,
                                                         std::string &errorOut) {
    errorOut.clear();
    if (!workspaceReady_.load(std::memory_order_acquire) || !workspace_) {
        errorOut = "On-board RL runtime is not ready";
        return false;
    }
    if (brewActive_.load(std::memory_order_acquire)) {
        errorOut = "Cannot update RL models while brewing";
        return false;
    }
    if (otaActive_.load(std::memory_order_acquire)) {
        errorOut = "Cannot update RL models during firmware update";
        return false;
    }
    if (kind == nullptr || bytes == nullptr) {
        errorOut = "Missing model kind or payload";
        return false;
    }
    const bool isActor = (std::strcmp(kind, "actor") == 0);
    const bool isH3 = (std::strcmp(kind, "h3") == 0);
    if (!isActor && !isH3) {
        errorOut = "Model kind must be 'actor' or 'h3'";
        return false;
    }

    const std::size_t maxBytes = isActor ? EspressoRL::MAX_ACTOR_BIN_BYTES : EspressoRL::MAX_H3_BIN_BYTES;
    if (len < EspressoRL::BIN_HEADER_SIZE || len > maxBytes) {
        errorOut = "Model binary size is out of allowed bounds";
        return false;
    }

    const std::uint8_t *pubKeyPtr = nullptr;
    bool requireSig = false;
#if defined(GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX)
    std::uint8_t pinnedPubKey[EspressoRL::ED25519_PUBLIC_KEY_BYTES]{};
    if (!parsePinnedPubKeyHex(GAGGIMATE_ESPRESSORL_MODEL_PUBKEY_HEX, pinnedPubKey)) {
        errorOut = "Invalid compiled signing key";
        return false;
    }
    pubKeyPtr = pinnedPubKey;
    requireSig = true;
#endif

    // Zero-trust synchronous verification in PSRAM before accepting the HTTP upload or touching Flash.
    if (isActor) {
        auto testActor = makePsramUnique<EspressoRL::NeubayActorRuntime>();
        if (!testActor) {
            errorOut = "Out of PSRAM";
            return false;
        }
        if (!testActor->loadFromBinary(bytes, len, pubKeyPtr, requireSig)) {
            errorOut = "actor.bin failed ACT1 magic/CRC32/signature/schema verification";
            return false;
        }
    } else {
        const std::uint32_t encMagic = static_cast<std::uint32_t>(bytes[0]) |
                                       (static_cast<std::uint32_t>(bytes[1]) << 8u) |
                                       (static_cast<std::uint32_t>(bytes[2]) << 16u) |
                                       (static_cast<std::uint32_t>(bytes[3]) << 24u);
        if (encMagic == EspressoRL::A3_BIN_MAGIC) {
            auto testA3 = makePsramUnique<EspressoRL::SequenceRbRLEncoder>();
            if (!testA3) {
                errorOut = "Out of PSRAM";
                return false;
            }
            if (!testA3->loadFromBinary(bytes, len, pubKeyPtr, requireSig)) {
                errorOut = "h3.bin failed A3E1 magic/CRC32/signature/schema verification";
                return false;
            }
        } else {
            auto testH3 = makePsramUnique<EspressoRL::PreferenceH3Encoder>();
            if (!testH3) {
                errorOut = "Out of PSRAM";
                return false;
            }
            if (!testH3->loadFromBinary(bytes, len, pubKeyPtr, requireSig)) {
                errorOut = "h3.bin failed H3R1/A3E1 magic/CRC32/signature/schema verification";
                return false;
            }
        }
    }

    auto pending = makePsramUnique<PendingModelOverride>();
    if (!pending) {
        errorOut = "Out of PSRAM";
        return false;
    }
    pending->kind = kind;
    pending->bytes.assign(bytes, bytes + len);

    WorkItem item;
    item.kind = WorkKind::InstallModelOverride;
    item.modelOverride = std::move(pending);
    if (!enqueueWork(std::move(item))) {
        errorOut = "On-board worker queue is full";
        return false;
    }
    return true;
}

bool OnBoardEspressoRLPlugin::clearNeuralModelOverride(const char *kind, std::string &errorOut) {
    errorOut.clear();
    if (!workspaceReady_.load(std::memory_order_acquire) || !workspace_) {
        errorOut = "On-board RL runtime is not ready";
        return false;
    }
    if (brewActive_.load(std::memory_order_acquire)) {
        errorOut = "Cannot modify RL models while brewing";
        return false;
    }
    if (otaActive_.load(std::memory_order_acquire)) {
        errorOut = "Cannot modify RL models during firmware update";
        return false;
    }
    if (kind == nullptr ||
        (std::strcmp(kind, "actor") != 0 && std::strcmp(kind, "h3") != 0 && std::strcmp(kind, "all") != 0)) {
        errorOut = "Model kind must be 'actor', 'h3', or 'all'";
        return false;
    }
    WorkItem item;
    item.kind = WorkKind::ClearModelOverride;
    item.clearModelKind = kind;
    if (!enqueueWork(std::move(item))) {
        errorOut = "On-board worker queue is full";
        return false;
    }
    return true;
}

void OnBoardEspressoRLPlugin::handleInstallModelOverride(PendingModelOverride const &overrideData) {
    if (brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire) ||
        overrideData.bytes.empty()) {
        return;
    }
    const char *targetPath = (overrideData.kind == "actor") ? ACTOR_MODEL_PATH : H3_MODEL_PATH;
    bool committed = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        if (LocalAutoTuningFiles::ensureDirectory(PERSIST_DIR)) {
            const String tmpPath = AtomicFile::temporaryPath(targetPath);
            LittleFSUtil::removeIfExists(tmpPath);
            File f = LittleFS.open(tmpPath, FILE_WRITE);
            if (f) {
                std::size_t writtenTotal = 0u;
                bool ok = true;
                while (writtenTotal < overrideData.bytes.size()) {
                    if (brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire)) {
                        ok = false;
                        break;
                    }
                    const std::size_t chunk = std::min<std::size_t>(StorageCoordinator::MAX_FLASH_QUANTUM_BYTES,
                                                                    overrideData.bytes.size() - writtenTotal);
                    if (f.write(overrideData.bytes.data() + writtenTotal, chunk) != chunk) {
                        ok = false;
                        break;
                    }
                    writtenTotal += chunk;
                    if (writtenTotal < overrideData.bytes.size()) {
                        flashLease.checkpoint();
                    }
                }
                f.flush();
                f.close();
                if (ok && writtenTotal == overrideData.bytes.size()) {
                    committed = AtomicFile::commit(targetPath);
                } else {
                    LittleFSUtil::removeIfExists(tmpPath);
                }
            }
        }
    }
    if (committed) {
        ESP_LOGI(LOG_TAG, "Installed verified LittleFS override at %s (%u B)", targetPath,
                 static_cast<unsigned>(overrideData.bytes.size()));
    } else {
        ESP_LOGW(LOG_TAG, "Failed or aborted writing LittleFS override at %s", targetPath);
    }
    loadNeuralModels();
    publishStatusEvent();
}

void OnBoardEspressoRLPlugin::handleClearModelOverride(std::string const &kind) {
    if (brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire)) {
        return;
    }
    auto removeModelFiles = [](const char *path) {
        LittleFSUtil::removeIfExists(path);
        LittleFSUtil::removeIfExists(AtomicFile::temporaryPath(path));
        LittleFSUtil::removeIfExists(AtomicFile::backupPath(path));
    };
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        if (kind == "actor" || kind == "all") {
            removeModelFiles(ACTOR_MODEL_PATH);
        }
        if (kind == "h3" || kind == "all") {
            removeModelFiles(H3_MODEL_PATH);
        }
    }
    ESP_LOGI(LOG_TAG, "Cleared LittleFS RL model override(s): %s", kind.c_str());
    loadNeuralModels();
    publishStatusEvent();
}

bool OnBoardEspressoRLPlugin::runUnifiedOuterStepAndPublish(const std::string &sourceShotId, const char *reasonSuffix,
                                                            bool onlyIfNoActiveRec, bool allowHardwareMoves) {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected()) {
        return false;
    }
    const Settings &settings = controller_->getSettings();
    const bool isFullAdaptive = (settings.getRLUnifiedControlMode() == 1);
    if (!allowHardwareMoves && !isFullAdaptive) {
        return false;
    }
    auto *profiles = controller_->getProfileManager();
    if (profiles == nullptr) {
        return false;
    }

    struct UnifiedSnapshot {
        AutoTuning::RecipeDomain domain{};
        AutoTuning::TasteGoal activeGoal = AutoTuning::TasteGoal::balanced();
        std::string selectedProfileId;
        std::string curMachineId;
        OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::NeubayRL2D;
        bool higherIsCoarser = false;
        std::optional<float> micronsPerStep;
        EspressoRL::BrewStylePrior stylePrior = EspressoRL::BrewStylePrior::openAdaptive();
        std::vector<Workspace::CpboPoint> pointsCopy;
        std::vector<Workspace::StoredComparison> compsCopy;
        EspressoRL::UnifiedReplayMemory memCopy{};
        bool hasBestPoint = false;
        std::size_t bestIdx = 0u;
        std::string runId, beanId, grinderId, profileId, rawHash, resolvedSourceId;
        AutoTuning::TasteGoal goal = AutoTuning::TasteGoal::balanced();
    };
    auto snap = makePsramUnique<UnifiedSnapshot>();
    if (!snap) {
        return false;
    }
    snap->domain = settings.getRLRecipeDomain();
    if (!AutoTuning::activeTasteGoal(settings, snap->activeGoal)) {
        return false;
    }
    const Profile &selProf = profiles->getSelectedProfile();
    snap->selectedProfileId = selProf.id.c_str();
    snap->curMachineId = machineId();

    if (auto recipe = makePsramUnique<AutoTuning::RecipeSnapshot>()) {
        AutoTuningPayloadMetadata::captureRecipe(controller_, *recipe);
        snap->higherIsCoarser = (recipe->grinder.stepDirection == "higher_is_coarser");
        snap->micronsPerStep = recipe->grinder.micronsPerStep;
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (onlyIfNoActiveRec && (workspace_->hasLatestRecommendation || workspace_->hasLastUnifiedProposal ||
                                  workspace_->hasActiveUnifiedIntent)) {
            return false;
        }
        if (workspace_->points.empty() || !workspace_->hasBestPoint ||
            workspace_->bestPointIndex >= workspace_->points.size()) {
            return false;
        }
        snap->mode = effectiveControlMode();
        snap->pointsCopy = workspace_->points;
        snap->compsCopy = workspace_->comparisons;
        snap->memCopy = workspace_->unifiedMemory;
        snap->hasBestPoint = workspace_->hasBestPoint;
        snap->bestIdx = workspace_->bestPointIndex;
        const auto &anchorPt = workspace_->points[workspace_->bestPointIndex];
        snap->stylePrior = EspressoRL::applyControlModeOverride(
            deriveStylePriorFromProfile(selProf, static_cast<float>(anchorPt.doseG)),
            EspressoRL::sanitizeControlModeOverride(static_cast<std::uint8_t>(settings.getRLLiveAssistPumpMode())));
        snap->runId = workspace_->optimizationRunId;
        snap->beanId = workspace_->activeBeanContextId;
        snap->grinderId = workspace_->activeGrinderContextId;
        snap->profileId = workspace_->activeProfileId;
        snap->rawHash = workspace_->activeRawProfileHash;
        snap->goal = workspace_->activeTasteGoal;
        snap->resolvedSourceId =
            !sourceShotId.empty() ? sourceShotId
                                  : (!workspace_->lastShotId.empty() ? workspace_->lastShotId : anchorPt.shotId);
    }

    const EspressoRL::UnifiedStackelbergConfig uniCfg =
        buildUnifiedConfig(snap->domain, settings, snap->higherIsCoarser, allowHardwareMoves);
    const EspressoRL::GrinderHydraulicsPrior gPrior = buildUnifiedGrinderPrior(snap->micronsPerStep);
    EspressoRL::KalmanHydraulicsConfig kCfg{};
    kCfg.referenceDoseG = 18.0;

    auto uniObs = makePsramUnique<std::vector<EspressoRL::UnifiedShotObservation>>();
    auto uniCmps = makePsramUnique<std::vector<EspressoRL::UnifiedComparison>>();
    auto prop = makePsramUnique<EspressoRL::UnifiedStackelbergProposal>();
    if (!uniObs || !uniCmps || !prop) {
        return false;
    }

    // Zero-trust filter: in ProfileLocked or Dial-In hardware mode, require confirmed recipes for hardware observations;
    // in FullAdaptive Taste-Learning-only mode (allowHardwareMoves=false), all valid shots enter intent search.
    std::vector<int> oldToNew(snap->pointsCopy.size(), -1);
    uniObs->reserve(snap->pointsCopy.size());
    for (std::size_t i = 0; i < snap->pointsCopy.size(); ++i) {
        const auto &pt = snap->pointsCopy[i];
        if (allowHardwareMoves && !pt.recipeConfirmedForCpbo) {
            continue;
        }
        EspressoRL::UnifiedShotObservation o{};
        o.timestampS = (pt.timestamp > 0) ? static_cast<double>(pt.timestamp)
                                          : (std::isfinite(pt.timestampS) ? pt.timestampS : 0.0);
        o.actualGrindStep = std::clamp(pt.grindSteps, uniCfg.grindMin, uniCfg.grindMax);
        o.actualDoseG = std::clamp(pt.doseG, 6.0, 30.0);
        if (pt.hasObservedLogG0 && std::isfinite(pt.observedLogG0)) {
            o.hasObservedLogG0 = true;
            o.observedLogG0 = std::clamp(pt.observedLogG0, EspressoRL::PUCK_LOG_G0_MIN, EspressoRL::PUCK_LOG_G0_MAX);
        } else if (pt.hasObservedConductance && std::isfinite(pt.observedConductance) &&
                   pt.observedConductance > 0.02 && pt.observedConductance <= 14.0) {
            o.hasObservedLogG0 = true;
            o.observedLogG0 = std::clamp(std::log(pt.observedConductance), EspressoRL::PUCK_LOG_G0_MIN,
                                         EspressoRL::PUCK_LOG_G0_MAX);
        } else {
            o.hasObservedLogG0 = false;
        }
        const double realYield = (pt.beverageOutG > 1.0) ? pt.beverageOutG : pt.targetYieldG;
        o.realizedRatio = std::clamp(realYield / std::max(o.actualDoseG, 1.0), 0.4, 8.0);
        o.realizedPeakPressureBar =
            std::clamp(static_cast<double>(std::isfinite(pt.realizedPeakPressureBar) ? pt.realizedPeakPressureBar : 9.0f),
                       0.2, 13.0);
        o.realizedFlowModeFrac =
            std::clamp(static_cast<double>(std::isfinite(pt.realizedFlowModeFrac) ? pt.realizedFlowModeFrac : 0.0f), 0.0,
                       1.0);
        o.flowCapSaturatedFrac =
            std::clamp(static_cast<double>(std::isfinite(pt.flowCapSaturatedFrac) ? pt.flowCapSaturatedFrac : 0.0f), 0.0,
                       1.0);
        o.shotTimeS =
            std::clamp(static_cast<double>(std::isfinite(pt.shotTimeS) ? pt.shotTimeS : 28.0f), 1.0, 180.0);
        o.timedOut = pt.timedOut || (o.shotTimeS >= 59.0);
        o.abortedOrIgnored = false;
        o.temperatureC = std::clamp(static_cast<double>(snap->stylePrior.defaultTemperatureC), 70.0, 105.0);
        if (pt.hasAppliedTargetRatio && std::isfinite(pt.appliedTargetRatio) && pt.appliedTargetRatio >= 0.4f &&
            pt.appliedTargetRatio <= 8.0f) {
            o.hasAppliedTargetRatio = true;
            o.appliedTargetRatio = static_cast<double>(pt.appliedTargetRatio);
        }
        if (pt.hasAppliedMaxPressureBar && std::isfinite(pt.appliedMaxPressureBar) &&
            pt.appliedMaxPressureBar >= 0.5f && pt.appliedMaxPressureBar <= 13.0f) {
            o.hasAppliedMaxPressureBar = true;
            o.appliedMaxPressureBar = static_cast<double>(pt.appliedMaxPressureBar);
        }
        oldToNew[i] = static_cast<int>(uniObs->size());
        uniObs->push_back(o);
    }

    if (uniObs->empty()) {
        return false;
    }

    uniCmps->reserve(snap->compsCopy.size());
    for (const auto &c : snap->compsCopy) {
        if (c.newIdx < oldToNew.size() && c.anchorIdx < oldToNew.size() && oldToNew[c.newIdx] >= 0 &&
            oldToNew[c.anchorIdx] >= 0 && oldToNew[c.newIdx] != oldToNew[c.anchorIdx]) {
            uniCmps->push_back(EspressoRL::UnifiedComparison{static_cast<std::size_t>(oldToNew[c.newIdx]),
                                                             static_cast<std::size_t>(oldToNew[c.anchorIdx]), c.label,
                                                             1.0});
        }
    }

    const std::string anchorShotId =
        (snap->hasBestPoint && snap->bestIdx < snap->pointsCopy.size()) ? snap->pointsCopy[snap->bestIdx].shotId : "";

    // Free snapshot copies before running the outer optimizer to keep internal SRAM headroom generous on ESP32-S3.
    snap->pointsCopy.clear();
    snap->pointsCopy.shrink_to_fit();
    snap->compsCopy.clear();
    snap->compsCopy.shrink_to_fit();

    const int mappedInc = (snap->hasBestPoint && snap->bestIdx < oldToNew.size()) ? oldToNew[snap->bestIdx] : -1;
    const bool hasInc = (mappedInc >= 0);
    const std::size_t incIdx = hasInc ? static_cast<std::size_t>(mappedInc) : 0u;
    const double initGrind = std::clamp((*uniObs)[0].actualGrindStep, uniCfg.grindMin, uniCfg.grindMax);
    const double initDose = std::clamp((*uniObs)[0].actualDoseG, uniCfg.doseMinG, uniCfg.doseMaxG);
    const AutoTuning::Timestamp nowSec = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);

    YieldContext yCtx;
    yCtx.brewActive = &brewActive_;
    yCtx.otaActive = &otaActive_;
    yCtx.startedAtMs = millis();
    yCtx.lastYieldMs = yCtx.startedAtMs;

    const EspressoRL::FollowerValueSurface *fvPtr = workspace_->fv.isLoaded() ? &workspace_->fv : nullptr;
    const bool stepOk = EspressoRL::runUnifiedStackelbergStep(
        uniObs->data(), uniObs->size(), uniCmps->data(), uniCmps->size(), hasInc, incIdx, snap->memCopy, uniCfg,
        initGrind, initDose, &snap->stylePrior, fvPtr, gPrior, kCfg, true, static_cast<double>(nowSec), *prop,
        cooperativeYieldCallback, &yCtx);
    const uint32_t fitMs = static_cast<uint32_t>(millis() - yCtx.startedAtMs);

    if (!stepOk || !prop->valid || prop->cancelled) {
        const char *errReason = "cpbo_fit_failed";
        if (prop->cancelled) {
            errReason = (yCtx.abortReason == YieldAbortReason::Timeout) ? "cpbo_timeout" : "aborted_for_brew";
        }
        ESP_LOGW(LOG_TAG,
                 "Unified Stackelberg step incomplete (%s, fitMs=%lu, cancelled=%d, valid=%d, obs=%u, cmps=%u, mode=%s)",
                 errReason, static_cast<unsigned long>(fitMs), prop->cancelled ? 1 : 0, prop->valid ? 1 : 0,
                 static_cast<unsigned>(uniObs->size()), static_cast<unsigned>(uniCmps->size()),
                 isFullAdaptive ? "full_adaptive" : "profile_locked");
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            workspace_->lastCpboFitMs = fitMs;
            workspace_->lastCpboCancelled = prop->cancelled;
            workspace_->lastOuterErrorReason = errReason;
            if (onlyIfNoActiveRec && yCtx.abortReason != YieldAbortReason::BrewOrOta) {
                workspace_->backfillAttempted = true;
            }
            syncCachedTelemetryLocked();
        }
        publishStatusEvent();
        return false;
    }

    const bool hasHardwareChange =
        allowHardwareMoves && (prop->axis == EspressoRL::UnifiedDecisionAxis::HardwareGrindDose) &&
        (std::fabs(prop->grindDeltaSteps) >= 0.25 || std::fabs(prop->doseDeltaG) >= 0.05);

    std::unique_ptr<AutoTuning::Recommendation, PsramDeleter<AutoTuning::Recommendation>> validatedRec;
    if (hasHardwareChange) {
        auto targetCheck = makePsramUnique<AutoTuning::RecommendationTargets>();
        auto rec = makePsramUnique<AutoTuning::Recommendation>();
        if (targetCheck && rec) {
            const float safeDose = std::clamp(static_cast<float>(prop->doseG), snap->domain.doseMinG, snap->domain.doseMaxG);
            const float safeYield = std::clamp(static_cast<float>(prop->targetYieldHintG),
                                               snap->domain.targetOutputMinG, snap->domain.targetOutputMaxG);
            targetCheck->nextDoseG = safeDose;
            targetCheck->targetYieldG = safeYield;
            targetCheck->targetRatio = safeYield / std::max(safeDose, 0.1f);
            targetCheck->grindDeltaStepsFromCurrent = static_cast<float>(prop->grindDeltaSteps);
            std::string rejectReason;
            if (AutoTuning::validateRecommendationTargets(*targetCheck, snap->domain, rejectReason)) {
                rec->recommendationId = makeRecommendationId();
                rec->sourceShotId = snap->resolvedSourceId;
                rec->installId = "on_board_esp32s3";
                rec->machineId = snap->curMachineId;
                rec->beanContextId = snap->beanId;
                rec->grinderContextId = snap->grinderId;
                rec->profileId = snap->profileId;
                rec->rawProfileHash = snap->rawHash;
                rec->tasteGoal = snap->goal;
                rec->createdAt = nowSec;
                rec->updatedAt = nowSec;
                rec->mode = AutoTuning::RecommendationMode::CpboBestIncumbent;
                rec->status = AutoTuning::RecommendationStatus::Pending;
                rec->reason = std::string("on_board_unified_") +
                              (prop->acquisitionRegime != nullptr ? prop->acquisitionRegime : "hw_move") +
                              (reasonSuffix != nullptr ? reasonSuffix : "");
                rec->optimizationRunId = snap->runId;
                rec->comparisonAnchorShotId = anchorShotId;
                rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                rec->preferenceFeedbackRequired = true;
                rec->grindDeltaStepsFromCurrent = targetCheck->grindDeltaStepsFromCurrent;
                rec->projectedRelativeStepFromReference = static_cast<float>(prop->grindStep);
                rec->nextDoseG = targetCheck->nextDoseG;
                rec->targetYieldG = targetCheck->targetYieldG;
                rec->targetRatio = targetCheck->targetRatio;
                rec->confidence = prop->usedFollowerValue ? 0.85f : 0.65f;
                populateRecommendationGrinderMetadata(controller_, *rec);
                if (AutoTuning::recommendationContextMatches(*rec, snap->curMachineId,
                                                             settings.getRLBeanContextId().c_str(),
                                                             settings.getRLGrinderContextId().c_str(),
                                                             snap->selectedProfileId, snap->activeGoal)) {
                    validatedRec = std::move(rec);
                }
            } else {
                ESP_LOGW(LOG_TAG, "Unified Stackelberg hardware proposal rejected by safety validator: %s",
                         rejectReason.c_str());
            }
        }
    }

    bool clearedOldRec = false;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_ || workspace_->optimizationRunId != snap->runId) {
            return false;
        }
        workspace_->lastCpboFitMs = fitMs;
        workspace_->lastCpboCancelled = false;
        workspace_->lastOuterErrorReason.clear();
        workspace_->backfillAttempted = false;
        workspace_->unifiedLastAxis = prop->axis;
        workspace_->unifiedLastRegime = (prop->acquisitionRegime != nullptr) ? prop->acquisitionRegime : "";
        workspace_->lastUnifiedProposal = *prop;
        workspace_->hasLastUnifiedProposal = true;

        if (isFullAdaptive && prop->intent.isValid()) {
            workspace_->activeUnifiedIntent = prop->intent;
            workspace_->activeUnifiedYieldMinMult = static_cast<float>(prop->yieldCorridorMinMult);
            workspace_->activeUnifiedYieldMaxMult = static_cast<float>(prop->yieldCorridorMaxMult);
            workspace_->hasActiveUnifiedIntent = true;
        }

        if (validatedRec) {
            workspace_->latestRecommendation = *validatedRec;
            workspace_->hasLatestRecommendation = true;
            workspace_->lastRecommendationId = validatedRec->recommendationId;
            workspace_->lastRecommendationAt = nowSec;
        } else if (workspace_->hasLatestRecommendation &&
                   workspace_->latestRecommendation.mode != AutoTuning::RecommendationMode::RestoreBest) {
            workspace_->hasLatestRecommendation = false;
            workspace_->latestRecommendation = AutoTuning::Recommendation{};
            clearedOldRec = true;
        }
        syncCachedTelemetryLocked();
    }

    ESP_LOGI(LOG_TAG,
             "Unified Stackelberg (%s, axis=%s, regime=%s) done in %lu ms (fv=%d, theta0=%.3f, betaG=%.4f, dGrind=%.2f, dose=%.1f, ratio=%.2f, maxP=%.1f, unlock=%d)",
             isFullAdaptive ? "full_adaptive" : "profile_locked", unifiedAxisKey(prop->axis),
             prop->acquisitionRegime != nullptr ? prop->acquisitionRegime : "", static_cast<unsigned long>(fitMs),
             prop->usedFollowerValue ? 1 : 0, prop->kalmanTheta0, prop->kalmanBetaG, prop->grindDeltaSteps, prop->doseG,
             prop->intent.targetRatio, prop->intent.maxPressureBar, prop->triggeredCorridorUnlock ? 1 : 0);

    if (validatedRec) {
        if (auto *store = controller_->getAutoTuningRecordStore()) {
            store->storeRecommendation(*validatedRec);
        }
        Event recEv;
        recEv.id = "rl:recommendation:received";
        recEv.setPayload(std::move(*validatedRec));
        queueMainThreadEvent(std::move(recEv));
    } else if (clearedOldRec) {
        Event cleared;
        cleared.id = "rl:recommendation:cleared";
        queueMainThreadEvent(std::move(cleared));
    }

    savePersistedState();
    publishStatusEvent();
    return true;
}

bool OnBoardEspressoRLPlugin::proposeExplorationFallback(const std::string &sourceShotId, const char *reasonSuffix,
                                                         bool onlyIfNoActiveRec) {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected()) {
        return false;
    }
    const Settings &settings = controller_->getSettings();
    const bool dialInActive = settings.isRLLocalOptimizationEnabled() && !settings.isRLOptimizationPaused();
    const bool isFullAdaptive = (settings.getRLUnifiedControlMode() == 1);
    if (!dialInActive && !(isFullAdaptive && settings.isRLOnBoardTasteLearning())) {
        return false;
    }
    return runUnifiedOuterStepAndPublish(sourceShotId, reasonSuffix, onlyIfNoActiveRec, dialInActive);
}

void OnBoardEspressoRLPlugin::maybeBackfillInitialRecommendation() {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected()) {
        return;
    }
    const bool isFullAdaptive = (controller_->getSettings().getRLUnifiedControlMode() == 1);
    bool needsBackfill = false;
    std::string sourceShotId;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const bool initialEmptyCase = workspace_->comparisons.empty() && workspace_->lastRecommendationId.empty();
        const bool missingUnifiedIntentCase = isFullAdaptive;
        needsBackfill = !workspace_->points.empty() && !workspace_->backfillAttempted &&
                        (initialEmptyCase || missingUnifiedIntentCase) &&
                        !workspace_->hasLatestRecommendation && !workspace_->hasLastUnifiedProposal &&
                        !workspace_->hasActiveUnifiedIntent &&
                        workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size() &&
                        !workspace_->activeContextKey.empty() && workspace_->activeContextKey == activeContextKey();
        if (needsBackfill) {
            sourceShotId = !workspace_->lastShotId.empty() ? workspace_->lastShotId
                                                           : workspace_->points[workspace_->bestPointIndex].shotId;
        }
    }
    if (needsBackfill) {
        proposeExplorationFallback(sourceShotId, "_initial_probe", true);
    }
}

bool OnBoardEspressoRLPlugin::applyLatestRecommendation(const std::string &recommendationId) {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected() || recommendationId.empty() ||
        controller_->isActive()) {
        return false;
    }

    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasLatestRecommendation ||
            workspace_->latestRecommendation.recommendationId != recommendationId) {
            return false;
        }
        *rec = workspace_->latestRecommendation;
    }

    if (rec->status != AutoTuning::RecommendationStatus::Pending &&
        rec->status != AutoTuning::RecommendationStatus::Shown) {
        return false;
    }

    const Settings &settings = controller_->getSettings();
    AutoTuning::TasteGoal goal;
    auto *profiles = controller_->getProfileManager();
    if (!profiles || !AutoTuning::activeTasteGoal(settings, goal) ||
        !AutoTuning::recommendationContextMatches(*rec, machineId(), settings.getRLBeanContextId().c_str(),
                                                   settings.getRLGrinderContextId().c_str(),
                                                   profiles->getSelectedProfile().id.c_str(), goal)) {
        ESP_LOGW(LOG_TAG,
                 "Refused on-board recommendation apply: context mismatch (rec.machine=%s cur.machine=%s rec.bean=%s cur.bean=%s rec.grinder=%s cur.grinder=%s rec.profile=%s cur.profile=%s)",
                 rec->machineId.c_str(), machineId().c_str(), rec->beanContextId.c_str(),
                 settings.getRLBeanContextId().c_str(), rec->grinderContextId.c_str(),
                 settings.getRLGrinderContextId().c_str(), rec->profileId.c_str(),
                 profiles ? profiles->getSelectedProfile().id.c_str() : "");
        return false;
    }

    std::string reason;
    if (!AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, *rec, reason) &&
        reason != "active grinder position is unavailable") {
        ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: %s", reason.c_str());
        return false;
    }

    AutoTuning::RecommendationTargets check;
    check.nextDoseG = rec->nextDoseG;
    check.targetYieldG = rec->targetYieldG;
    check.targetRatio = rec->targetRatio;
    check.grindDeltaStepsFromCurrent = rec->grindDeltaStepsFromCurrent;
    reason.clear();
    if (!AutoTuning::validateRecommendationTargets(check, settings.getRLRecipeDomain(), reason)) {
        ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: %s", reason.c_str());
        return false;
    }

    // 2D [grind, dose] outer BO always keeps the user's profile target yield intact.

    auto &mutableSettings = controller_->getSettings();
    AutoTuningPayloadMetadata::stageIntendedGrinderPosition(mutableSettings, *rec);
    if (rec->nextDoseG > 0.0f) {
        controller_->setTargetGrindVolume(rec->nextDoseG);
    }
    rec->status = AutoTuning::RecommendationStatus::Accepted;
    rec->updatedAt = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
    AutoTuningPayloadMetadata::persistRecommendationView(mutableSettings, *rec);
    mutableSettings.setRLRecipeChangedAt(EpochTime::now());
    mutableSettings.save(true);
    if (pluginManager_ != nullptr) {
        pluginManager_->trigger("rl:recipe:changed");
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            workspace_->latestRecommendation = *rec;
        }
    }

    if (pluginManager_ != nullptr) {
        Event accepted;
        accepted.id = "rl:recommendation:received";
        accepted.setPayload(*rec);
        pluginManager_->trigger(accepted);
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    return true;
}

bool OnBoardEspressoRLPlugin::ignoreLatestRecommendation(const std::string &recommendationId) {
    if (!workspace_ || !isOnBoardSelected() || recommendationId.empty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasLatestRecommendation ||
            workspace_->latestRecommendation.recommendationId != recommendationId) {
            return false;
        }
        workspace_->latestRecommendation.status = AutoTuning::RecommendationStatus::Ignored;
        workspace_->hasLatestRecommendation = false;
    }
    if (controller_ != nullptr) {
        auto &mutableSettings = controller_->getSettings();
        const String before = mutableSettings.getRLSavedRecommendationJson();
        AutoTuningPayloadMetadata::clearSavedRecommendationViewIfMatches(mutableSettings, recommendationId);
        if (before != mutableSettings.getRLSavedRecommendationJson()) {
            mutableSettings.save(true);
        }
    }
    if (pluginManager_ != nullptr) {
        Event cleared;
        cleared.id = "rl:recommendation:cleared";
        pluginManager_->trigger(cleared);
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    return true;
}

void OnBoardEspressoRLPlugin::handleStopBest(Event &event) {
    if (!isOnBoardSelected()) {
        return;
    }
    if (!workspace_ || controller_ == nullptr) {
        event.setInt("control_persisted", 0);
        event.setString("error", "On-board optimizer is not ready");
        return;
    }
    if (controller_->isActive()) {
        event.setInt("control_persisted", 0);
        event.setString("error", "Stop brewing before restoring the best recipe");
        return;
    }

    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        event.setInt("control_persisted", 0);
        event.setString("error", "Unable to allocate restore recommendation");
        return;
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasBestPoint || workspace_->bestPointIndex >= workspace_->points.size()) {
            event.setInt("control_persisted", 0);
            event.setString("error", "No recorded best shot is available in this session");
            return;
        }
        const auto &bestPt = workspace_->points[workspace_->bestPointIndex];
        rec->sourceShotId = bestPt.shotId;
        rec->comparisonAnchorShotId = bestPt.shotId;
        rec->projectedRelativeStepFromReference = static_cast<float>(bestPt.grindSteps);
        rec->nextDoseG = static_cast<float>(bestPt.doseG);
        rec->targetYieldG = static_cast<float>(bestPt.targetYieldG);
        rec->targetRatio = static_cast<float>(bestPt.targetYieldG / std::max(bestPt.doseG, 0.1));
        rec->optimizationRunId = workspace_->optimizationRunId;
        rec->beanContextId = workspace_->activeBeanContextId;
        rec->grinderContextId = workspace_->activeGrinderContextId;
        rec->profileId = workspace_->activeProfileId;
        rec->rawProfileHash = workspace_->activeRawProfileHash;
        rec->tasteGoal = workspace_->activeTasteGoal;
    }

    auto &settings = controller_->getSettings();

    const AutoTuning::Timestamp nowSec = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
    rec->recommendationId = makeRecommendationId();
    rec->installId = "on_board_esp32s3";
    rec->machineId = machineId();
    rec->createdAt = nowSec;
    rec->updatedAt = nowSec;
    rec->mode = AutoTuning::RecommendationMode::RestoreBest;
    rec->status = AutoTuning::RecommendationStatus::Accepted;
    rec->reason =
        (event.getInt("auto_converged") > 0) ? "on_board_cpbo_converged_restore_best" : "on_board_restore_best";
    rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
    rec->preferenceFeedbackRequired = false;
    rec->grindDeltaStepsFromCurrent = 0.0f;

    std::string reason;
    if (!AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, *rec, reason) &&
        reason != "active grinder position is unavailable") {
        event.setInt("control_persisted", 0);
        event.setString("error", reason.c_str());
        return;
    }

    AutoTuning::RecommendationTargets targetCheck;
    targetCheck.nextDoseG = rec->nextDoseG;
    targetCheck.targetYieldG = rec->targetYieldG;
    targetCheck.targetRatio = rec->targetRatio;
    targetCheck.grindDeltaStepsFromCurrent = rec->grindDeltaStepsFromCurrent;
    reason.clear();
    if (!AutoTuning::validateRecommendationTargets(targetCheck, settings.getRLRecipeDomain(), reason)) {
        event.setInt("control_persisted", 0);
        event.setString("error", reason.c_str());
        return;
    }

    // 2D [grind, dose] restore keeps the user's profile target yield intact.

    AutoTuningPayloadMetadata::stageIntendedGrinderPosition(settings, *rec);
    if (targetCheck.nextDoseG > 0.0f) {
        controller_->setTargetGrindVolume(targetCheck.nextDoseG);
    }
    settings.setRLRecipeChangedAt(EpochTime::now());
    AutoTuningPayloadMetadata::persistRecommendationView(settings, *rec);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            workspace_->latestRecommendation = *rec;
            workspace_->hasLatestRecommendation = true;
            workspace_->lastRecommendationId = rec->recommendationId;
            workspace_->lastRecommendationAt = nowSec;
        }
    }

    settings.setRLLocalOptimizationEnabled(false);
    settings.setRLOptimizationPaused(true);
    settings.setRLRestoreBestStatus("restored");
    // Stage 1 -> Stage 2 handoff: automatically enable Taste Learning when Live Assist is on and a bean is active.
    if (!settings.isRLOnBoardShadowOnly() && !settings.getRLBeanContextId().isEmpty()) {
        settings.setRLOnBoardTasteLearning(true);
    }
    settings.save(true);

    if (pluginManager_ != nullptr) {
        pluginManager_->trigger("rl:recipe:changed");
        Event recEv;
        recEv.id = "rl:recommendation:received";
        recEv.setPayload(*rec);
        pluginManager_->trigger(recEv);
        pluginManager_->trigger("rl:restore:state");
        pluginManager_->trigger("rl:prompts:invalidated");
    }

    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    event.setInt("control_persisted", 1);
}

void OnBoardEspressoRLPlugin::handleAutoConverged() {
    if (!isOnBoardSelected() || controller_ == nullptr) {
        return;
    }
    Event stopEv;
    stopEv.id = "rl:optimization:stop-best";
    stopEv.setInt("auto_converged", 1);
    handleStopBest(stopEv);
    if (stopEv.getInt("control_persisted") == 0) {
        // Even if the machine is busy or no restore recommendation could be staged, pause Dial-In
        // so CPBO never proposes further grind/dose jumps once locally converged.
        auto &settings = controller_->getSettings();
        settings.setRLLocalOptimizationEnabled(false);
        settings.setRLOptimizationPaused(true);
        if (!settings.isRLOnBoardShadowOnly() && !settings.getRLBeanContextId().isEmpty()) {
            settings.setRLOnBoardTasteLearning(true);
        }
        settings.save(true);
        if (pluginManager_ != nullptr) {
            pluginManager_->trigger("rl:restore:state");
            pluginManager_->trigger("rl:prompts:invalidated");
        }
    }
    WorkItem refresh;
    refresh.kind = WorkKind::RefreshStatus;
    enqueueWork(std::move(refresh));
    ESP_LOGI(LOG_TAG, "CPBO locally converged: automatically paused Dial-In and handed off to Stage 2 Actor fine-tuning");
}

void OnBoardEspressoRLPlugin::handleClearTasteHistory() {
    if (!isOnBoardSelected() || !workspace_) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        for (auto &cmp : workspace_->comparisons) {
            cmp.forActorHistory = false;
        }
        workspace_->hasActiveUnifiedIntent = false;
        workspace_->activeUnifiedIntent = EspressoRL::UnifiedIntentPoint{};
        workspace_->activeUnifiedYieldMinMult = 0.88f;
        workspace_->activeUnifiedYieldMaxMult = 1.12f;
        workspace_->unifiedLastRegime.clear();
        workspace_->unifiedMemory = EspressoRL::UnifiedReplayMemory{};
        workspace_->hasLastUnifiedProposal = false;
        workspace_->lastUnifiedProposal = EspressoRL::UnifiedStackelbergProposal{};
        workspace_->backfillAttempted = false;
        syncCachedTelemetryLocked();
    }
    if (pluginManager_ != nullptr) {
        pluginManager_->trigger("rl:prompts:invalidated");
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    WorkItem refresh;
    refresh.kind = WorkKind::RefreshStatus;
    enqueueWork(std::move(refresh));
    ESP_LOGI(LOG_TAG, "Cleared Stage 2 Actor taste history (H_bean reset to empty; CPBO history preserved)");
}

void OnBoardEspressoRLPlugin::handleResumeExploration(Event &event) {
    if (!isOnBoardSelected() || controller_ == nullptr) {
        return;
    }
    if (workspace_) {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_->trustRegion.locallyConverged) {
            workspace_->trustRegion.locallyConverged = false;
            workspace_->trustRegion.failureCount = 0;
            if (workspace_->trustRegion.length < 0.25) {
                workspace_->trustRegion.length = 0.25;
            }
            workspace_->trustRegion.lastAction = EspressoRL::TrustRegionAction::NONE;
            syncCachedTelemetryLocked();
        }
    }
    auto &settings = controller_->getSettings();
    settings.setRLLocalOptimizationEnabled(true);
    settings.setRLOptimizationPaused(false);
    settings.setRLOnBoardTasteLearning(false);
    settings.setRLRestoreBestStatus("");
    settings.setRLRestoreBestRequestId("");
    settings.save(true);
    if (pluginManager_ != nullptr) {
        pluginManager_->trigger("rl:restore:state");
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    WorkItem refresh;
    refresh.kind = WorkKind::RefreshStatus;
    enqueueWork(std::move(refresh));
    event.setInt("control_persisted", 1);
}

void OnBoardEspressoRLPlugin::loadPersistedState() {
    if (!workspace_) {
        return;
    }
    std::vector<std::uint8_t> raw;
    bool filePresent = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        const bool dirReady = LocalAutoTuningFiles::ensureDirectory(PERSIST_DIR);
        persistenceAvailable_.store(dirReady, std::memory_order_release);
        if (!dirReady) {
            return;
        }
        const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
        if (LittleFSUtil::existsQuietly(tmpPath)) {
            bool tmpValid = false;
            File tf = LittleFS.open(tmpPath, FILE_READ);
            if (tf) {
                const size_t sz = tf.size();
                if (sz >= OnBoardStateCodec::HEADER_SIZE && sz <= OnBoardStateCodec::MAX_ENCODED_BYTES) {
                    std::vector<std::uint8_t> tmpBuf(sz);
                    if (tf.read(tmpBuf.data(), sz) == sz) {
                        OnBoardStateCodec::PersistedState check;
                        tmpValid = OnBoardStateCodec::decode(tmpBuf.data(), tmpBuf.size(), check);
                    }
                }
                tf.close();
            }
            AtomicFile::recoverPending(PERSIST_STATE_PATH, tmpValid);
        }
        if (LittleFSUtil::existsQuietly(PERSIST_STATE_PATH)) {
            File f = LittleFS.open(PERSIST_STATE_PATH, FILE_READ);
            if (f) {
                const size_t sz = f.size();
                if (sz >= OnBoardStateCodec::HEADER_SIZE && sz <= OnBoardStateCodec::MAX_ENCODED_BYTES) {
                    raw.resize(sz);
                    filePresent = (f.read(raw.data(), sz) == sz);
                }
                f.close();
            }
        }
    }

    if (!filePresent || raw.empty()) {
        return;
    }
    OnBoardStateCodec::PersistedState st;
    if (!OnBoardStateCodec::decode(raw.data(), raw.size(), st)) {
        ESP_LOGW(LOG_TAG, "Persisted on-board state failed V8 CRC/schema check; starting fresh");
        return;
    }

    std::unique_ptr<AutoTuning::Recommendation, PsramDeleter<AutoTuning::Recommendation>> restoredRec;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const OnBoardOpt::ControlMode configuredMode = effectiveControlMode();
        const OnBoardOpt::ControlMode persistedMode = OnBoardOpt::controlModeFromByte(st.controlMode);

        workspace_->activeContextKey = st.activeContextKey;
        workspace_->activeBeanContextId = st.activeBeanContextId;
        workspace_->activeGrinderContextId = st.activeGrinderContextId;
        workspace_->activeProfileId = st.activeProfileId;
        workspace_->activeProfileLabel = st.activeProfileLabel;
        workspace_->activeRawProfileHash = st.activeRawProfileHash;

        AutoTuning::TasteGoal goal;
        goal.mode = (st.tasteGoalMode == 1u) ? AutoTuning::TasteGoalMode::Custom : AutoTuning::TasteGoalMode::Balanced;
        for (std::size_t i = 0; i < AutoTuning::TASTE_GOAL_ATTRIBUTE_COUNT; ++i) {
            goal.targets[i] = static_cast<AutoTuning::TasteLevel>(st.tasteGoalTargets[i]);
        }
        workspace_->activeTasteGoal = goal.valid() ? goal : AutoTuning::TasteGoal::balanced();

        workspace_->hasLastShotRecipe = st.hasLastShotRecipe;
        workspace_->lastShotHydraulicGrindSteps = st.lastShotHydraulicGrindSteps;
        workspace_->lastShotDoseG = st.lastShotDoseG;

        if (persistedMode == configuredMode) {
            workspace_->controlMode = configuredMode;
            workspace_->optimizationRunId = st.optimizationRunId;
            workspace_->trustRegion.center.assign(st.trustCenter.begin(), st.trustCenter.end());
            workspace_->trustRegion.length = st.trustLength;
            workspace_->trustRegion.successCount = st.trustSuccesses;
            workspace_->trustRegion.failureCount = st.trustFailures;
            workspace_->trustRegion.locallyConverged = st.trustConverged;
            workspace_->trustRegion.lastAction = static_cast<EspressoRL::TrustRegionAction>(st.trustLastAction);

            workspace_->hasBestPoint = st.hasBestPoint;
            workspace_->bestPointIndex = st.bestPointIndex;
            workspace_->localShotCount = st.localShotCount;
            workspace_->lastShotId = st.lastShotId;
            workspace_->lastShotAt = st.lastShotAt;
            workspace_->lastShotTimeS = st.lastShotTimeS;
            workspace_->lastShotBeverageOutG = st.lastShotBeverageOutG;
            workspace_->lastShotTargetYieldG = st.lastShotTargetYieldG;
            workspace_->lastRecommendationId = st.lastRecommendationId;
            workspace_->lastRecommendationAt = st.lastRecommendationAt;

            workspace_->points.clear();
            workspace_->points.reserve(st.points.size());
            for (const auto &sp : st.points) {
                Workspace::CpboPoint pt;
                pt.shotId = sp.shotId;
                pt.grindSteps = sp.grindSteps;
                pt.doseG = sp.doseG;
                pt.targetYieldG = sp.targetYieldG;
                pt.beverageOutG = sp.beverageOutG;
                pt.normX = sp.normX;
                pt.hasObservedConductance = sp.hasObservedConductance;
                pt.observedConductance = sp.observedConductance;
                pt.hasRewardFeatures = sp.hasRewardFeatures;
                pt.rewardFeatures = sp.rewardFeatures;
                pt.recipeConfirmedForCpbo = sp.recipeConfirmedForCpbo;
                pt.hasA3Embedding = sp.hasA3Embedding;
                pt.a3BaseEmb = sp.a3BaseEmb;
                pt.a3Phys8d = sp.a3Phys8d;
                pt.timestamp = sp.timestampS;
                pt.timestampS = static_cast<double>(sp.timestampS);
                pt.hasObservedLogG0 = sp.hasObservedLogG0;
                pt.observedLogG0 = sp.observedLogG0;
                pt.realizedPeakPressureBar = sp.realizedPeakPressureBar;
                pt.realizedFlowModeFrac = sp.realizedFlowModeFrac;
                pt.flowCapSaturatedFrac = sp.flowCapSaturatedFrac;
                pt.shotTimeS = sp.shotTimeS;
                pt.timedOut = sp.timedOut;
                pt.hasAppliedTargetRatio = sp.hasAppliedTargetRatio;
                pt.appliedTargetRatio = sp.appliedTargetRatio;
                pt.hasAppliedMaxPressureBar = sp.hasAppliedMaxPressureBar;
                pt.appliedMaxPressureBar = sp.appliedMaxPressureBar;
                workspace_->points.push_back(std::move(pt));
            }
            workspace_->comparisons.clear();
            workspace_->comparisons.reserve(st.comparisons.size());
            for (const auto &sc : st.comparisons) {
                workspace_->comparisons.push_back(Workspace::StoredComparison{
                    sc.newIndex, sc.anchorIndex, static_cast<EspressoRL::PreferenceLabel>(sc.label),
                    sc.forActorHistory});
            }

            workspace_->hasActiveUnifiedIntent = st.hasActiveUnifiedIntent;
            workspace_->activeUnifiedIntent.targetRatio = static_cast<double>(st.unifiedIntentRatio);
            workspace_->activeUnifiedIntent.maxPressureBar = static_cast<double>(st.unifiedIntentMaxPressureBar);
            workspace_->activeUnifiedIntent.flowModeBias = static_cast<double>(st.unifiedIntentFlowModeBias);
            workspace_->activeUnifiedIntent.temperatureC = static_cast<double>(st.unifiedIntentTemperatureC);
            workspace_->activeUnifiedYieldMinMult = st.unifiedYieldMinMult;
            workspace_->activeUnifiedYieldMaxMult = st.unifiedYieldMaxMult;
            workspace_->unifiedLastAxis = (st.unifiedLastAxis == 0u)
                                              ? EspressoRL::UnifiedDecisionAxis::HardwareGrindDose
                                              : EspressoRL::UnifiedDecisionAxis::ProfileIntent;
            workspace_->unifiedMemory = EspressoRL::UnifiedReplayMemory{};
            workspace_->unifiedMemory.lastHwMoveLost = st.unifiedLastHwMoveLost;
            workspace_->unifiedMemory.pendingPostUnlockIntentProbe = st.unifiedPendingPostUnlock;
            workspace_->unifiedMemory.pendingUnlockDirection = st.unifiedPendingUnlockDirection;
            workspace_->unifiedMemory.postUnlockEuboRemaining = st.unifiedPostUnlockEuboRemaining;
            workspace_->unifiedMemory.shotsSinceIncumbentChange = st.unifiedShotsSinceIncumbentChange;
            workspace_->unifiedMemory.requestedIntentsAtCurHw.clear();
            for (const auto &req : st.unifiedRequestedIntents) {
                workspace_->unifiedMemory.requestedIntentsAtCurHw.push_back(
                    {static_cast<double>(req[0]), static_cast<double>(req[1])});
            }
            workspace_->hasLastUnifiedProposal = false;
            workspace_->lastUnifiedProposal = EspressoRL::UnifiedStackelbergProposal{};

            if (st.hasLatestRecommendation) {
                const auto &pr = st.latestRecommendation;
                const auto recMode = decodeRecMode(pr.mode);
                const auto recStatus = decodeRecStatus(pr.status);
                const bool restorableStatus =
                    (recStatus == AutoTuning::RecommendationStatus::Pending ||
                     recStatus == AutoTuning::RecommendationStatus::Shown ||
                     (recStatus == AutoTuning::RecommendationStatus::Accepted &&
                      recMode == AutoTuning::RecommendationMode::RestoreBest));
                if (restorableStatus) {
                    auto rec = makePsramUnique<AutoTuning::Recommendation>();
                    if (rec) {
                        rec->recommendationId = pr.recommendationId;
                        rec->sourceShotId = pr.sourceShotId;
                        rec->installId = "on_board_esp32s3";
                        rec->machineId = machineId();
                        rec->beanContextId = workspace_->activeBeanContextId;
                        rec->grinderContextId = workspace_->activeGrinderContextId;
                        rec->profileId = workspace_->activeProfileId;
                        rec->rawProfileHash = workspace_->activeRawProfileHash;
                        rec->tasteGoal = workspace_->activeTasteGoal;
                        rec->createdAt = pr.createdAt;
                        rec->updatedAt = pr.updatedAt;
                        rec->mode = recMode;
                        rec->status = recStatus;
                        rec->reason = pr.reason;
                        rec->optimizationRunId = workspace_->optimizationRunId;
                        rec->comparisonAnchorShotId = pr.comparisonAnchorShotId;
                        rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                        rec->preferenceFeedbackRequired = pr.preferenceFeedbackRequired;
                        rec->grindDeltaStepsFromCurrent = pr.grindDeltaStepsFromCurrent;
                        rec->projectedRelativeStepFromReference = pr.projectedRelativeStepFromReference;
                        rec->nextDoseG = pr.nextDoseG;
                        rec->targetYieldG = pr.targetYieldG;
                        rec->targetRatio = pr.targetRatio;
                        rec->confidence = pr.confidence;
                        restoredRec = std::move(rec);
                    }
                }
            }
        } else {
            workspace_->resetCpboRunOnly(configuredMode);
        }
        syncCachedTelemetryLocked();
    }

    if (restoredRec && controller_ != nullptr) {
        const Settings &settings = controller_->getSettings();
        auto *profiles = controller_->getProfileManager();
        AutoTuning::TasteGoal activeGoal;
        AutoTuning::RecommendationTargets targetCheck;
        targetCheck.nextDoseG = restoredRec->nextDoseG;
        targetCheck.targetYieldG = restoredRec->targetYieldG;
        targetCheck.targetRatio = restoredRec->targetRatio;
        targetCheck.grindDeltaStepsFromCurrent = restoredRec->grindDeltaStepsFromCurrent;
        std::string rejectReason;
        const bool contextOk =
            profiles != nullptr && AutoTuning::activeTasteGoal(settings, activeGoal) &&
            AutoTuning::recommendationContextMatches(*restoredRec, machineId(), settings.getRLBeanContextId().c_str(),
                                                     settings.getRLGrinderContextId().c_str(),
                                                     profiles->getSelectedProfile().id.c_str(), activeGoal);
        const bool targetsOk =
            AutoTuning::validateRecommendationTargets(targetCheck, settings.getRLRecipeDomain(), rejectReason);
        if (contextOk && targetsOk) {
            populateRecommendationGrinderMetadata(controller_, *restoredRec);
            {
                std::lock_guard<std::mutex> lock(workspaceMutex_);
                if (workspace_) {
                    workspace_->latestRecommendation = *restoredRec;
                    workspace_->hasLatestRecommendation = true;
                }
            }
            if (isOnBoardSelected()) {
                Event recEv;
                recEv.id = "rl:recommendation:received";
                recEv.setPayload(*restoredRec);
                queueMainThreadEvent(std::move(recEv));
            }
        }
    }

    persistedStateLoaded_.store(true, std::memory_order_release);
    ESP_LOGI(LOG_TAG, "Restored on-board state (%u CPBO points, %u comparisons)",
             static_cast<unsigned>(st.points.size()), static_cast<unsigned>(st.comparisons.size()));
}

bool OnBoardEspressoRLPlugin::savePersistedState() {
    if (!workspace_ || brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire)) {
        return false;
    }

    OnBoardStateCodec::PersistedState st;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        st.activeContextKey = workspace_->activeContextKey;
        st.optimizationRunId = workspace_->optimizationRunId;
        st.activeBeanContextId = workspace_->activeBeanContextId;
        st.activeGrinderContextId = workspace_->activeGrinderContextId;
        st.activeProfileId = workspace_->activeProfileId;
        st.activeProfileLabel = workspace_->activeProfileLabel;
        st.activeRawProfileHash = workspace_->activeRawProfileHash;

        st.controlMode = static_cast<std::uint8_t>(workspace_->controlMode);
        st.tasteGoalMode = (workspace_->activeTasteGoal.mode == AutoTuning::TasteGoalMode::Custom) ? 1u : 0u;
        for (std::size_t i = 0; i < AutoTuning::TASTE_GOAL_ATTRIBUTE_COUNT; ++i) {
            st.tasteGoalTargets[i] = static_cast<std::uint8_t>(workspace_->activeTasteGoal.targets[i]);
        }

        st.hasLastShotRecipe = workspace_->hasLastShotRecipe;
        st.lastShotHydraulicGrindSteps = workspace_->lastShotHydraulicGrindSteps;
        st.lastShotDoseG = workspace_->lastShotDoseG;

        st.trustCenter.fill(0.5);
        for (std::size_t d = 0; d < std::min<std::size_t>(3u, workspace_->trustRegion.center.size()); ++d) {
            st.trustCenter[d] = workspace_->trustRegion.center[d];
        }
        st.trustLength = workspace_->trustRegion.length;
        st.trustSuccesses = workspace_->trustRegion.successCount;
        st.trustFailures = workspace_->trustRegion.failureCount;
        st.trustConverged = workspace_->trustRegion.locallyConverged;
        st.trustLastAction = static_cast<std::uint8_t>(workspace_->trustRegion.lastAction);

        st.hasBestPoint = workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size();
        st.bestPointIndex = st.hasBestPoint ? static_cast<std::uint16_t>(workspace_->bestPointIndex) : 0u;
        st.localShotCount = workspace_->localShotCount;
        st.lastShotId = workspace_->lastShotId;
        st.lastShotAt = workspace_->lastShotAt;
        st.lastShotTimeS = workspace_->lastShotTimeS;
        st.lastShotBeverageOutG = workspace_->lastShotBeverageOutG;
        st.lastShotTargetYieldG = workspace_->lastShotTargetYieldG;
        st.lastRecommendationId = workspace_->lastRecommendationId;
        st.lastRecommendationAt = workspace_->lastRecommendationAt;

        st.points.reserve(workspace_->points.size());
        for (const auto &pt : workspace_->points) {
            OnBoardStateCodec::PersistedPoint sp;
            sp.shotId = pt.shotId;
            sp.grindSteps = pt.grindSteps;
            sp.doseG = pt.doseG;
            sp.targetYieldG = pt.targetYieldG;
            sp.beverageOutG = pt.beverageOutG;
            sp.normX = pt.normX;
            sp.phi0.fill(0.0);
            sp.hasObservedConductance = pt.hasObservedConductance;
            sp.observedConductance = pt.observedConductance;
            sp.hasRewardFeatures = pt.hasRewardFeatures;
            sp.rewardFeatures = pt.rewardFeatures;
            sp.recipeConfirmedForCpbo = pt.recipeConfirmedForCpbo;
            sp.hasA3Embedding = pt.hasA3Embedding;
            sp.a3BaseEmb = pt.a3BaseEmb;
            sp.a3Phys8d = pt.a3Phys8d;
            sp.timestampS = (pt.timestamp > 0) ? pt.timestamp : static_cast<std::int64_t>(pt.timestampS);
            sp.hasObservedLogG0 = pt.hasObservedLogG0;
            sp.observedLogG0 = pt.observedLogG0;
            sp.realizedPeakPressureBar = pt.realizedPeakPressureBar;
            sp.realizedFlowModeFrac = pt.realizedFlowModeFrac;
            sp.flowCapSaturatedFrac = pt.flowCapSaturatedFrac;
            sp.shotTimeS = pt.shotTimeS;
            sp.timedOut = pt.timedOut;
            sp.hasAppliedTargetRatio = pt.hasAppliedTargetRatio;
            sp.appliedTargetRatio = pt.appliedTargetRatio;
            sp.hasAppliedMaxPressureBar = pt.hasAppliedMaxPressureBar;
            sp.appliedMaxPressureBar = pt.appliedMaxPressureBar;
            st.points.push_back(std::move(sp));
        }
        st.comparisons.reserve(workspace_->comparisons.size());
        for (const auto &cmp : workspace_->comparisons) {
            st.comparisons.push_back(OnBoardStateCodec::PersistedComparison{
                static_cast<std::uint16_t>(cmp.newIdx), static_cast<std::uint16_t>(cmp.anchorIdx),
                static_cast<std::uint8_t>(cmp.label), cmp.forActorHistory});
        }

        st.hasActiveUnifiedIntent = workspace_->hasActiveUnifiedIntent && workspace_->activeUnifiedIntent.isValid();
        st.unifiedIntentRatio = static_cast<float>(workspace_->activeUnifiedIntent.targetRatio);
        st.unifiedIntentMaxPressureBar = static_cast<float>(workspace_->activeUnifiedIntent.maxPressureBar);
        st.unifiedIntentFlowModeBias = static_cast<float>(workspace_->activeUnifiedIntent.flowModeBias);
        st.unifiedIntentTemperatureC = static_cast<float>(workspace_->activeUnifiedIntent.temperatureC);
        st.unifiedYieldMinMult = workspace_->activeUnifiedYieldMinMult;
        st.unifiedYieldMaxMult = workspace_->activeUnifiedYieldMaxMult;
        st.unifiedLastAxis =
            (workspace_->unifiedLastAxis == EspressoRL::UnifiedDecisionAxis::HardwareGrindDose) ? 0u : 1u;
        st.unifiedLastHwMoveLost = workspace_->unifiedMemory.lastHwMoveLost;
        st.unifiedPendingPostUnlock = workspace_->unifiedMemory.pendingPostUnlockIntentProbe;
        st.unifiedPendingUnlockDirection = workspace_->unifiedMemory.pendingUnlockDirection;
        st.unifiedPostUnlockEuboRemaining = workspace_->unifiedMemory.postUnlockEuboRemaining;
        st.unifiedShotsSinceIncumbentChange = workspace_->unifiedMemory.shotsSinceIncumbentChange;
        st.unifiedRequestedIntents.clear();
        for (const auto &req : workspace_->unifiedMemory.requestedIntentsAtCurHw) {
            if (st.unifiedRequestedIntents.size() >= OnBoardStateCodec::MAX_UNIFIED_REQUESTED_INTENTS) {
                break;
            }
            st.unifiedRequestedIntents.push_back({static_cast<float>(req[0]), static_cast<float>(req[1])});
        }

        const auto &lr = workspace_->latestRecommendation;
        const bool persistRec =
            workspace_->hasLatestRecommendation && !lr.recommendationId.empty() &&
            (lr.status == AutoTuning::RecommendationStatus::Pending ||
             lr.status == AutoTuning::RecommendationStatus::Shown ||
             lr.status == AutoTuning::RecommendationStatus::Accepted);
        st.hasLatestRecommendation = persistRec;
        if (persistRec) {
            auto &pr = st.latestRecommendation;
            pr.recommendationId = lr.recommendationId;
            pr.sourceShotId = lr.sourceShotId;
            pr.comparisonAnchorShotId = lr.comparisonAnchorShotId;
            pr.reason = lr.reason;
            pr.createdAt = lr.createdAt;
            pr.updatedAt = lr.updatedAt;
            pr.mode = encodeRecMode(lr.mode);
            pr.status = encodeRecStatus(lr.status);
            pr.grindDeltaStepsFromCurrent = lr.grindDeltaStepsFromCurrent;
            pr.projectedRelativeStepFromReference = lr.projectedRelativeStepFromReference;
            pr.nextDoseG = lr.nextDoseG;
            pr.targetYieldG = lr.targetYieldG;
            pr.targetRatio = lr.targetRatio;
            pr.confidence = std::clamp(lr.confidence.value_or(0.0f), 0.0f, 1.0f);
            pr.preferenceFeedbackRequired = lr.preferenceFeedbackRequired;
        }
    }

    std::vector<std::uint8_t> bytes;
    if (!OnBoardStateCodec::encode(st, bytes)) {
        ESP_LOGW(LOG_TAG, "Failed to encode V8 on-board state for persistence");
        return false;
    }

    bool ok = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        if (LocalAutoTuningFiles::ensureDirectory(PERSIST_DIR)) {
            const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
            File f = LittleFS.open(tmpPath, FILE_WRITE);
            if (f) {
                const size_t written = f.write(bytes.data(), bytes.size());
                f.flush();
                f.close();
                if (written == bytes.size()) {
                    ok = AtomicFile::commit(PERSIST_STATE_PATH);
                } else {
                    LittleFS.remove(tmpPath);
                }
            }
        }
    }
    persistenceAvailable_.store(ok, std::memory_order_release);
    if (ok) {
        persistedStateLoaded_.store(true, std::memory_order_release);
    }
    return ok;
}

void OnBoardEspressoRLPlugin::clearPersistedState() {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
    const String bakPath = AtomicFile::backupPath(PERSIST_STATE_PATH);
    if (LittleFSUtil::existsQuietly(PERSIST_STATE_PATH)) {
        LittleFS.remove(PERSIST_STATE_PATH);
    }
    if (LittleFSUtil::existsQuietly(tmpPath)) {
        LittleFS.remove(tmpPath);
    }
    if (LittleFSUtil::existsQuietly(bakPath)) {
        LittleFS.remove(bakPath);
    }
    persistedStateLoaded_.store(false, std::memory_order_release);
}

void OnBoardEspressoRLPlugin::updateAdaptiveFallbackProfileIfApplicable(PendingShotWork const &shot) {
    if (controller_ == nullptr || shot.profileId != ADAPTIVE_RL_PROFILE_ID || shot.samples.size() < 8u ||
        shot.excludeFromOptimization || brewActive_.load(std::memory_order_acquire)) {
        return;
    }
    auto *profiles = controller_->getProfileManager();
    if (profiles == nullptr) {
        return;
    }
    Profile prof{};
    if (!profiles->loadProfile(ADAPTIVE_RL_PROFILE_ID, prof) || prof.phases.size() < 4u) {
        return;
    }

    // Compute 4 time-binned realized average pressures to smoothly EMA-update the deadman fallback curve
    // without EVER mutating profile.id ("espressorl_adaptive") or setting utility=true.
    std::array<double, 4> pSum{0.0, 0.0, 0.0, 0.0};
    std::array<std::size_t, 4> pCnt{0u, 0u, 0u, 0u};
    const std::size_t n = shot.samples.size();
    for (std::size_t i = 0; i < n; ++i) {
        const auto &s = shot.samples[i];
        if (!s.valveOpen || (s.systemInfo & SYSTEM_INFO_EXTENDED_RECORDING) != 0 || !std::isfinite(s.pressure)) {
            continue;
        }
        const std::size_t bin = std::min<std::size_t>(3u, (i * 4u) / n);
        pSum[bin] += std::clamp(static_cast<double>(s.pressure), 0.5, 10.5);
        ++pCnt[bin];
    }

    constexpr float kAlpha = 0.40f;
    for (std::size_t b = 0; b < 4u; ++b) {
        if (pCnt[b] > 0u) {
            const float realizedP = static_cast<float>(pSum[b] / static_cast<double>(pCnt[b]));
            const float curP = prof.phases[b].pumpAdvanced.pressure;
            const float blendedP = std::clamp(kAlpha * realizedP + (1.0f - kAlpha) * curP, 0.5f, 10.5f);
            prof.phases[b].pumpIsSimple = false;
            prof.phases[b].pumpAdvanced.target = PumpTarget::PUMP_TARGET_PRESSURE;
            prof.phases[b].pumpAdvanced.pressure = std::round(blendedP * 10.0f) / 10.0f;
        }
    }
    if (std::isfinite(shot.beverageOutG) && shot.beverageOutG >= 15.0f && shot.beverageOutG <= 85.0f) {
        const float targetY = std::round(shot.beverageOutG * 2.0f) / 2.0f;
        bool updatedAny = false;
        for (Phase &phase : prof.phases) {
            if (phase.hasVolumetricTarget()) {
                for (Target &t : phase.targets) {
                    if (t.type == TargetType::TARGET_TYPE_VOLUMETRIC && t.value > 0.0f) {
                        t.value = targetY;
                        updatedAny = true;
                    }
                }
            }
        }
        if (!updatedAny) {
            prof.setFinalVolumetricTarget(targetY, shot.doseG);
        }
    }
    prof.id = ADAPTIVE_RL_PROFILE_ID;
    prof.utility = false;
    profiles->saveProfile(prof);
}

void OnBoardEspressoRLPlugin::publishLiveTelemetryEvent(const AutoTuning::OnBoardRuntimeTelemetry &t) {
    if (!isOnBoardSelected()) {
        return;
    }
    Event ev;
    ev.id = "rl:onboard:live";
    ev.setInt("shadow_only", t.shadowModeOnly ? 1 : 0);
    ev.setInt("active", t.lastLiveActive ? 1 : 0);
    ev.setInt("mode", static_cast<int>(t.lastLiveMode));
    ev.setFloat("base_p", t.lastBasePressureBar);
    ev.setFloat("mpc_p", t.lastMpcPressureBar);
    ev.setFloat("base_q", t.lastBaseFlowMlS);
    ev.setFloat("mpc_q", t.lastMpcFlowMlS);
    ev.setFloat("kf_offset", t.lastKfOffset);
    ev.setInt("mpc_us", static_cast<int>(t.lastMpcFitUs));
    ev.setInt("eval_count", static_cast<int>(t.leaseEvaluatedCount));
    ev.setInt("shadow_count", static_cast<int>(t.leaseShadowCount));
    ev.setInt("applied_count", static_cast<int>(t.leaseAppliedCount));
    ev.setInt("rejected_count", static_cast<int>(t.leaseRejectedCount));
    ev.setInt("expired_count", static_cast<int>(t.leaseExpiredCount));
    queueMainThreadEvent(std::move(ev));
}

void OnBoardEspressoRLPlugin::handleIngestShot(PendingShotWork const &shot) {
    if (!workspace_ || controller_ == nullptr) {
        return;
    }
    auto prefReq = makePsramUnique<AutoTuning::PreferenceRequest>();
    bool hasPrefReq = false;
    bool runInitialUnifiedStep = false;
    bool initialAllowHwMoves = false;
    const OnBoardOpt::ControlMode effectiveMode = effectiveControlMode();
    const bool isFullAdaptiveMode = (controller_->getSettings().getRLUnifiedControlMode() == 1);

    // Extract canonical 22D H3 reward features, 2 Hz A3 trajectory, Darcy conductance, Darcy-Forchheimer log(G_0),
    // and realized extraction pressure / flow-mode fraction / duration for the Unified Stackelberg Controller.
    EspressoRL::RewardShotFeatures22 rewardFeat22{};
    bool hasRewardFeat = false;
    EspressoRL::SequenceShotObservation seqObs{};
    bool hasSeqObs = false;
    double obsConductance = -1.0;
    double obsLogG0 = EspressoRL::PUCK_LOG_G0_DEFAULT;
    bool hasObsLogG0 = false;
    float realizedPeakPressureBar = 9.0f;
    float realizedFlowModeFrac = 0.0f;
    float realizedFlowCapSaturatedFrac = 0.0f;
    float realizedShotTimeS = 28.0f;
    bool realizedTimedOut = false;
    if (shot.samples.size() >= 2u && !shot.excludeFromOptimization) {
        std::uint8_t seqFeatureVersion = 1u;
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_->a3.isLoaded()) {
                seqFeatureVersion = workspace_->a3.featureVersion();
            }
        }
        std::vector<EspressoRL::RewardTrajectorySample, PsramStlAllocator<EspressoRL::RewardTrajectorySample>> rSamples(
            shot.samples.size());
        for (std::size_t i = 0; i < shot.samples.size(); ++i) {
            const auto &s = shot.samples[i];
            rSamples[i].elapsedS = static_cast<float>(s.elapsedMs) / 1000.0f;
            rSamples[i].pressureBar = s.pressure;
            rSamples[i].pressureTargetBar = s.targetPressure;
            rSamples[i].beverageFlowGS = AutoTuning::selectBeverageFlowGS(s);
            rSamples[i].weightG = s.weight;
            rSamples[i].temperatureC = s.temperature;
            rSamples[i].valveOpen = s.valveOpen;
            rSamples[i].systemInfo = static_cast<std::uint8_t>(s.systemInfo & 0xFFu);
            rSamples[i].pumpFlowMlS = s.pumpFlow;
        }
        hasRewardFeat = EspressoRL::extractRewardFeatures22d(rSamples.data(), rSamples.size(), shot.doseG, rewardFeat22,
                                                             0.0f, shot.beverageOutG, shot.shotTimeS, true);
        if (hasRewardFeat) {
            // Index 4 = mean_flow_gs, Index 10 = mean_pressure_bar, Index 14 = mean_conductance
            obsConductance = EspressoRL::computeShotConductance(rewardFeat22[4], rewardFeat22[10]);
            if (obsConductance <= 0.0 && rewardFeat22[14] > 0.02f && rewardFeat22[14] <= 10.0f) {
                obsConductance = static_cast<double>(rewardFeat22[14]);
            }
        }
        hasObsLogG0 = EspressoRL::computeDarcyForchheimerLogG0(rSamples.data(), rSamples.size(), obsLogG0);
        if (rSamples.size() >= 4u) {
            hasSeqObs = EspressoRL::extractSequenceTrajectory(rSamples.data(), rSamples.size(), shot.doseG, seqObs,
                                                              0.0f, seqFeatureVersion);
        }
    }
    extractRealizedUnifiedMetrics(shot.samples, shot.doseG, shot.beverageOutG, shot.shotTimeS, hasRewardFeat,
                                  rewardFeat22, realizedPeakPressureBar, realizedFlowModeFrac,
                                  realizedFlowCapSaturatedFrac, realizedShotTimeS, realizedTimedOut);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        EspressoRL::SequencePrecomputedShot a3EncodedShot{};
        bool hasA3Emb = false;
        if (hasSeqObs && workspace_->a3.isLoaded() && workspace_->a3.embDim() == OnBoardStateCodec::A3_EMB_DIM) {
            hasA3Emb = workspace_->a3.encodeTrajectory(seqObs, a3EncodedShot);
        }
        const AutoTuning::Timestamp prevLastShotAt = workspace_->lastShotAt;
        const bool ingestEnabled = shot.localOptimizationEnabled || shot.tasteLearningOnly;
        if (ingestEnabled) {
            if (workspace_->activeContextKey != shot.contextKey) {
                workspace_->resetContext(shot.contextKey, shot.beanContextId, shot.grinderContextId, shot.profileId,
                                         shot.profileLabel, shot.rawProfileHash, shot.tasteGoal, effectiveMode);
            } else if (shot.localOptimizationEnabled && workspace_->controlMode != effectiveMode) {
                workspace_->resetCpboRunOnly(effectiveMode);
            }

            workspace_->lastShotId = shot.shotId;
            workspace_->lastShotAt = shot.timestamp;
            workspace_->lastShotTimeS = shot.shotTimeS;
            workspace_->lastShotBeverageOutG = shot.beverageOutG;
            workspace_->lastShotTargetYieldG = shot.targetYieldG;
        }
        workspace_->hasLastShotRecipe = true;
        workspace_->lastShotHydraulicGrindSteps = shot.hydraulicGrindSteps;
        workspace_->lastShotDoseG = shot.doseG;

        const bool canIngestPoint =
            !shot.excludeFromOptimization && workspace_->findPointByShotId(shot.shotId) < 0 &&
            (shot.localOptimizationEnabled ? shot.hasUsableDose
                                           : (shot.tasteLearningOnly && (hasRewardFeat || hasA3Emb) && shot.doseG > 1.0f));
        if (canIngestPoint) {
            const AutoTuning::RecipeDomain domain = controller_->getSettings().getRLRecipeDomain();
            auto pt = makePsramUnique<Workspace::CpboPoint>();
            const double safeTargetYield =
                (std::isfinite(shot.targetYieldG) && shot.targetYieldG > 1.0)
                    ? shot.targetYieldG
                    : std::max(15.0, static_cast<double>(shot.beverageOutG > 1.0f ? shot.beverageOutG : 36.0f));
            const bool pointBuilt =
                pt && EspressoRL::buildCpboObservedPoint(effectiveMode, toCoreDomain(domain), shot.relativeGrindSteps,
                                                         shot.higherIsCoarser, shot.doseG, safeTargetYield,
                                                         shot.beverageOutG, *pt);
            if (pointBuilt) {
                pt->shotId = shot.shotId;
                pt->timestamp = shot.timestamp;
                pt->timestampS = static_cast<double>(shot.timestamp);
                pt->recipeConfirmedForCpbo = shot.localOptimizationEnabled && shot.hasUsableDose;
                pt->hasObservedConductance = (obsConductance > 0.02 && obsConductance <= 10.0);
                pt->observedConductance = pt->hasObservedConductance ? obsConductance : 0.0;
                pt->hasObservedLogG0 = hasObsLogG0;
                pt->observedLogG0 = hasObsLogG0 ? obsLogG0 : EspressoRL::PUCK_LOG_G0_DEFAULT;
                pt->hasRewardFeatures = hasRewardFeat;
                if (hasRewardFeat) {
                    pt->rewardFeatures = rewardFeat22;
                }
                pt->hasA3Embedding = hasA3Emb && a3EncodedShot.baseEmb.size() == OnBoardStateCodec::A3_EMB_DIM;
                if (pt->hasA3Embedding) {
                    std::copy_n(a3EncodedShot.baseEmb.begin(), OnBoardStateCodec::A3_EMB_DIM, pt->a3BaseEmb.begin());
                    pt->a3Phys8d = a3EncodedShot.phys8d;
                }
                pt->realizedPeakPressureBar = realizedPeakPressureBar;
                pt->realizedFlowModeFrac = realizedFlowModeFrac;
                pt->flowCapSaturatedFrac = realizedFlowCapSaturatedFrac;
                pt->shotTimeS = realizedShotTimeS;
                pt->timedOut = realizedTimedOut;
                pt->hasAppliedTargetRatio = shot.hasAppliedTargetRatio;
                pt->appliedTargetRatio = shot.appliedTargetRatio;
                pt->hasAppliedMaxPressureBar = shot.hasAppliedMaxPressureBar;
                pt->appliedMaxPressureBar = shot.appliedMaxPressureBar;

                if (workspace_->points.size() >= MAX_CPBO_POINTS) {
                    workspace_->points.erase(workspace_->points.begin());
                    if (workspace_->bestPointIndex > 0) {
                        --workspace_->bestPointIndex;
                    }
                    std::vector<Workspace::StoredComparison> shifted;
                    shifted.reserve(workspace_->comparisons.size());
                    for (const auto &c : workspace_->comparisons) {
                        if (c.newIdx > 0 && c.anchorIdx > 0) {
                            shifted.push_back({c.newIdx - 1u, c.anchorIdx - 1u, c.label, c.forActorHistory});
                        }
                    }
                    workspace_->comparisons.swap(shifted);
                }
                const bool isFirstValidShot = !workspace_->hasBestPoint;
                const std::size_t newIdx = workspace_->points.size();
                workspace_->points.push_back(*pt);
                workspace_->localShotCount += 1;
                workspace_->backfillAttempted = false;

                const EspressoRL::UnifiedStackelbergConfig memCfg = buildUnifiedConfig(
                    domain, controller_->getSettings(), shot.higherIsCoarser, shot.localOptimizationEnabled);
                EspressoRL::updateUnifiedMemoryOnShot(
                    workspace_->unifiedMemory,
                    workspace_->hasLastUnifiedProposal ? &workspace_->lastUnifiedProposal : nullptr, memCfg,
                    isFirstValidShot);

                if (isFirstValidShot) {
                    workspace_->bestPointIndex = newIdx;
                    workspace_->hasBestPoint = true;
                    workspace_->trustRegion.center.assign(pt->normX.begin(), pt->normX.end());

                    if (shot.localOptimizationEnabled || (shot.tasteLearningOnly && isFullAdaptiveMode)) {
                        runInitialUnifiedStep = true;
                        initialAllowHwMoves = shot.localOptimizationEnabled;
                    }
                } else if (workspace_->bestPointIndex < workspace_->points.size() &&
                           workspace_->bestPointIndex != newIdx && prefReq) {
                    const auto &anchor = workspace_->points[workspace_->bestPointIndex];
                    *prefReq = AutoTuning::PreferenceRequest{};
                    prefReq->recommendationId = workspace_->lastRecommendationId;
                    prefReq->installId = "on_board_esp32s3";
                    prefReq->optimizationRunId = workspace_->optimizationRunId;
                    prefReq->newShotId = shot.shotId;
                    prefReq->anchorShotId = anchor.shotId;
                    prefReq->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                    prefReq->tasteGoal = workspace_->activeTasteGoal;
                    auto ancSum = makePsramUnique<AutoTuning::PreferenceAnchorSummary>();
                    if (ancSum) {
                        ancSum->timestamp = (anchor.timestamp > 0) ? anchor.timestamp : prevLastShotAt;
                        ancSum->relativeGrindSteps = static_cast<float>(anchor.grindSteps);
                        ancSum->doseG = static_cast<float>(anchor.doseG);
                        ancSum->targetYieldG = static_cast<float>(anchor.targetYieldG);
                        if (anchor.beverageOutG > 0.0) {
                            ancSum->beverageOutG = static_cast<float>(anchor.beverageOutG);
                        }
                        ancSum->profileLabel = workspace_->activeProfileLabel;
                        prefReq->anchor = *ancSum;
                    }
                    if (prefReq->valid()) {
                        workspace_->hasLatestRecommendation = false;
                        hasPrefReq = true;
                    }
                }
            }
        }
        syncCachedTelemetryLocked();
    }

    // Update [RL] Adaptive Espresso fallback preview curve smoothly on-board without mutating profile.id.
    updateAdaptiveFallbackProfileIfApplicable(shot);

    if (auto ack = makePsramUnique<AutoTuning::ShotDeliveryAcknowledgement>()) {
        ack->shotId = shot.shotId;
        ack->machineId = shot.machineId.empty() ? machineId() : shot.machineId;
        ack->recordRevision = shot.recordRevision;
        ack->outcome = "accepted";
        ack->reason = "ingested_on_board";
        ack->timestamp = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
        if (hasPrefReq && prefReq) {
            ack->preferenceRequest = *prefReq;
        }

        Event ackEv;
        ackEv.id = "rl:shot:delivery:ack";
        ackEv.setString("shot_id", ack->shotId.c_str());
        ackEv.setString("outcome", ack->outcome.c_str());
        ackEv.setString("reason", ack->reason.c_str());
        ackEv.setInt("retryable", 0);
        ackEv.setInt64("timestamp", ack->timestamp);
        ackEv.setPayload(std::move(*ack));
        queueMainThreadEvent(std::move(ackEv));
    }

    if (runInitialUnifiedStep) {
        if (runUnifiedOuterStepAndPublish(shot.shotId, "_initial_probe", false, initialAllowHwMoves)) {
            return;
        }
    }

    savePersistedState();
    publishStatusEvent();
}

void OnBoardEspressoRLPlugin::handleProcessPreference(AutoTuning::PreferenceFeedback const &feedback) {
    if (!workspace_ || controller_ == nullptr) {
        return;
    }

    const Settings &settings = controller_->getSettings();
    const AutoTuning::Router router(settings.getRLOptimizerConfiguration());
    const bool cpboActive = router.optimizationActive();
    const bool tasteLearningActive = router.tasteLearningActive();
    const bool isFullAdaptive = (settings.getRLUnifiedControlMode() == 1);

    std::size_t pointCount = 0u;
    std::size_t compCount = 0u;
    bool convergedHandoffTriggered = false;

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const int newIdx = workspace_->findPointByShotId(feedback.newShotId);
        const int ancIdx = workspace_->findPointByShotId(feedback.anchorShotId);
        if (newIdx < 0 || ancIdx < 0 || newIdx == ancIdx) {
            ESP_LOGW(LOG_TAG, "Skipping preference comparison: shot not found in active on-board run");
            return;
        }
        const EspressoRL::PreferenceLabel lbl = mapPreferenceLabel(feedback.label);

        // In Profile-Locked mode, Stage 1 comparisons guide grind/dose only, while Stage 2 feeds Actor H_bean.
        // In Full-Adaptive mode, the Unified Switching-Cost Stackelberg Controller governs both axes cleanly
        // with NO legacy hard Stage 1 / Stage 2 gate.
        const bool isStage2ActorHistory = !isFullAdaptive && (!cpboActive || workspace_->trustRegion.locallyConverged);
        if (workspace_->comparisons.size() >= MAX_CPBO_COMPARISONS) {
            workspace_->comparisons.erase(workspace_->comparisons.begin());
        }
        workspace_->comparisons.push_back(Workspace::StoredComparison{
            static_cast<std::size_t>(newIdx), static_cast<std::size_t>(ancIdx), lbl, isStage2ActorHistory});
        workspace_->backfillAttempted = false;

        const bool anchorIsIncumbent =
            workspace_->hasBestPoint && (static_cast<std::size_t>(ancIdx) == workspace_->bestPointIndex);
        const bool newShotIsLatest =
            !workspace_->points.empty() && (static_cast<std::size_t>(newIdx) == workspace_->points.size() - 1u);
        EspressoRL::updateUnifiedMemoryOnComparison(
            workspace_->unifiedMemory, workspace_->hasLastUnifiedProposal ? &workspace_->lastUnifiedProposal : nullptr,
            lbl, newShotIsLatest, anchorIsIncumbent);

        if (lbl == EspressoRL::PreferenceLabel::NEW_BETTER && (!workspace_->hasBestPoint || anchorIsIncumbent)) {
            workspace_->bestPointIndex = static_cast<std::size_t>(newIdx);
            workspace_->hasBestPoint = true;
        } else if (lbl == EspressoRL::PreferenceLabel::ANCHOR_BETTER && !workspace_->hasBestPoint) {
            workspace_->bestPointIndex = static_cast<std::size_t>(ancIdx);
            workspace_->hasBestPoint = true;
        }

        // Only maintain legacy trust-region convergence tracking in Profile-Locked mode.
        if (!isFullAdaptive && cpboActive && !workspace_->trustRegion.locallyConverged) {
            const EspressoRL::TrustRegionConfig trCfg;
            auto nextTr = makePsramUnique<EspressoRL::Level1TrustRegionState>();
            const auto &newPt = workspace_->points[static_cast<std::size_t>(newIdx)];
            std::vector<double> newCenter(newPt.normX.begin(), newPt.normX.end());
            if (workspace_->trustRegion.center.size() != 3u) {
                workspace_->trustRegion.center.assign(3u, 0.5);
            }
            if (nextTr && EspressoRL::updateLevel1TrustRegion(workspace_->trustRegion, lbl, newCenter, trCfg, *nextTr)) {
                workspace_->trustRegion = *nextTr;
            }
        }
        convergedHandoffTriggered = !isFullAdaptive && cpboActive && workspace_->trustRegion.locallyConverged;
        pointCount = workspace_->points.size();
        compCount = workspace_->comparisons.size();
        syncCachedTelemetryLocked();
    }

    savePersistedState();

    if (pointCount < 2u || compCount == 0u) {
        publishStatusEvent();
        return;
    }

    if (!cpboActive && !(isFullAdaptive && tasteLearningActive)) {
        ESP_LOGI(LOG_TAG, "Recorded Stage 2 taste comparison for on-board Actor H_bean (%u total pairs; Dial-In off)",
                 static_cast<unsigned>(compCount));
        publishStatusEvent();
        return;
    }

    if (convergedHandoffTriggered) {
        Event convEv;
        convEv.id = "rl:optimization:auto-converged";
        queueMainThreadEvent(std::move(convEv));
        publishStatusEvent();
        return;
    }

    runUnifiedOuterStepAndPublish(feedback.newShotId, shadowModeOnly_.load() ? "_shadow" : "_live", false, cpboActive);
}

void OnBoardEspressoRLPlugin::publishStatusEvent() {
    if (!workspace_ || !isOnBoardSelected()) {
        return;
    }
    const bool shadow = shadowModeOnly_.load(std::memory_order_acquire);
    const bool shadowLogging = shadowLoggingEnabled_.load(std::memory_order_acquire);
    const bool persisted = persistenceAvailable_.load(std::memory_order_acquire);
    const bool modelsReady = modelsLoaded_.load(std::memory_order_acquire);
    Event ev;
    ev.id = "rl:status:received";
    ev.setInt("seen", 1);
    ev.setInt("addon_online", 1);
    ev.setInt64("timestamp", EpochTime::now());
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        ev.setString("last_shot_id", workspace_->lastShotId.c_str());
        ev.setInt64("last_shot_at", workspace_->lastShotAt);
        ev.setString("last_shot_type", "espresso");
        ev.setInt("last_shot_time_s_x10", static_cast<int>(std::lround(workspace_->lastShotTimeS * 10.0f)));
        ev.setInt("last_shot_beverage_out_g_x10", static_cast<int>(std::lround(workspace_->lastShotBeverageOutG * 10.0f)));
        ev.setInt("last_shot_target_yield_g_x10", static_cast<int>(std::lround(workspace_->lastShotTargetYieldG * 10.0f)));
        ev.setInt64("last_recommendation_at", workspace_->lastRecommendationAt);
        ev.setString("last_recommendation_id", workspace_->lastRecommendationId.c_str());
        ev.setString("mode", !modelsReady ? "on_board_cpbo_fallback" : (shadow ? "on_board_shadow" : "on_board_live"));
        ev.setString("optimizer_profile_id", workspace_->activeProfileId.c_str());
        ev.setString("optimizer_profile_label", workspace_->activeProfileLabel.c_str());
        const OnBoardOpt::ControlMode activeMode = effectiveControlMode();
        ev.setString("optimizer_configured_mode", OnBoardOpt::controlModeKey(activeMode));
        const AutoTuning::Router statusRouter =
            (controller_ != nullptr)
                ? AutoTuning::Router(controller_->getSettings().getRLOptimizerConfiguration())
                : AutoTuning::Router(AutoTuning::OptimizerConfiguration{});
        const bool cpboOn = statusRouter.optimizationActive();
        const bool tasteLearnOnly = statusRouter.liveAssistOnlyActive() && statusRouter.tasteLearningActive();
        const bool liveNoLearning = statusRouter.liveAssistOnlyActive() && !statusRouter.tasteLearningActive();
        const bool convergedStage2 = tasteLearnOnly && workspace_->trustRegion.locallyConverged;
        const bool stoppedStage2 =
            tasteLearnOnly && !convergedStage2 && controller_ != nullptr &&
            controller_->getSettings().getRLRestoreBestStatus() == "restored";
        const std::size_t actorHistoryPairs = workspace_->countActorHistoryComparisons();

        ev.setString("optimizer_effective_mode",
                     !modelsReady
                         ? "on_board_2d_bo_fallback"
                         : (!shadow ? (cpboOn ? "on_board_neubay_live"
                                              : (tasteLearnOnly ? "on_board_live_taste_learning"
                                                                : "on_board_live_no_learning"))
                                    : (cpboOn ? "on_board_dial_in_only_2d" : "on_board_neubay_shadow")));
        ev.setString("optimizer_fallback_reason",
                     !modelsReady ? "models_not_loaded"
                                  : (!workspace_->lastOuterErrorReason.empty()
                                         ? workspace_->lastOuterErrorReason.c_str()
                                         : (workspace_->lastCpboCancelled ? "aborted_for_brew" : "")));
        const bool isFullAdaptive =
            (controller_ != nullptr && controller_->getSettings().getRLUnifiedControlMode() == 1);
        ev.setString("cpbo_profile_name",
                     isFullAdaptive ? "unified_stackelberg_full_adaptive" : "unified_stackelberg_profile_locked");
        ev.setString("cpbo_comparison_mode", "best_incumbent");
        ev.setString("cpbo_optimization_run_id", workspace_->optimizationRunId.c_str());
        ev.setInt("cpbo_locally_converged", (!isFullAdaptive && workspace_->trustRegion.locallyConverged) ? 1 : 0);
        ev.setInt("cpbo_stopped_by_user", stoppedStage2 ? 1 : 0);
        if (workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size()) {
            ev.setString("cpbo_best_shot_id", workspace_->points[workspace_->bestPointIndex].shotId.c_str());
        }
        char trBuf[24];
        std::snprintf(trBuf, sizeof(trBuf), "%.4f", workspace_->trustRegion.length);
        ev.setString("cpbo_trust_region_length", trBuf);
        ev.setInt("cpbo_trust_region_success_count", workspace_->trustRegion.successCount);
        ev.setInt("cpbo_trust_region_failure_count", workspace_->trustRegion.failureCount);
        ev.setString("cpbo_last_transition_action", trustActionName(workspace_->trustRegion.lastAction));
        ev.setInt("local_shot_count", workspace_->localShotCount);
        ev.setString("runtime_health_status", "healthy");
        ev.setString(
            "runtime_health_summary",
            !modelsReady
                ? "On-board Dial-In Only (2D grind/dose BO fallback)"
                : (!shadow ? (isFullAdaptive
                                  ? (cpboOn ? "Full-Adaptive Unified Stackelberg: jointly tuning grind/dose & live style (no Stage 1/2 gate)"
                                            : (tasteLearnOnly
                                                   ? "Full-Adaptive Live Assist: tuning live pressure, ratio & flow style (grind locked)"
                                                   : "Live Assist active"))
                                  : (cpboOn ? "Profile-Locked Auto-Tuning: dialing grind & dose for equipped profile"
                                            : (convergedStage2
                                                   ? "Stage 2: Dial-In converged — Live Assist fine-tuning taste"
                                                   : (stoppedStage2
                                                          ? "Stage 2: Recipe locked — Live Assist fine-tuning taste"
                                                          : (tasteLearnOnly
                                                                 ? "Live Assist + Taste Learning active (manual grind/dose)"
                                                                 : (liveNoLearning
                                                                        ? "Live Assist (No Learning — select a bean to learn taste)"
                                                                        : "Live Assist active"))))))
                           : (cpboOn ? "Dial-In Only active (2D grind/dose; Live Assist off)"
                                     : (shadowLogging ? "On-board ready (Live Assist off, shadow logging on)"
                                                      : "On-board ready (Dial-In and Live Assist off)"))));
        ev.setString("runtime_health_storage_backend", persisted ? "littlefs_psram" : "esp32s3_psram");
        ev.setInt("runtime_health_storage_available", persisted ? 1 : 0);
        ev.setInt("onboard_present", 1);
        ev.setInt("onboard_shadow_only", shadow ? 1 : 0);
        ev.setInt("onboard_shadow_logging", shadowLogging ? 1 : 0);
        ev.setInt("onboard_taste_learning",
                  (controller_ != nullptr && controller_->getSettings().isRLOnBoardTasteLearning()) ? 1 : 0);
        ev.setString("onboard_control_mode", OnBoardOpt::controlModeKey(activeMode));
        ev.setString("unified_control_mode", isFullAdaptive ? "full_adaptive" : "profile_locked");
        ev.setInt("unified_has_active_intent",
                  (isFullAdaptive && workspace_->hasActiveUnifiedIntent && workspace_->activeUnifiedIntent.isValid())
                      ? 1
                      : 0);
        ev.setFloat("unified_intent_ratio", static_cast<float>(workspace_->activeUnifiedIntent.targetRatio));
        ev.setFloat("unified_intent_max_p", static_cast<float>(workspace_->activeUnifiedIntent.maxPressureBar));
        ev.setInt("unified_intent_flow_mode",
                  (workspace_->activeUnifiedIntent.maxPressureBar <= 4.2 ||
                   workspace_->activeUnifiedIntent.flowModeBias >= 0.65)
                      ? 1
                      : 0);
        ev.setString("unified_last_axis", unifiedAxisKey(workspace_->unifiedLastAxis));
        ev.setString("unified_last_regime", workspace_->unifiedLastRegime.c_str());
        ev.setFloat("onboard_spline_early", 0.0f);
        ev.setFloat("onboard_spline_mid", 0.0f);
        ev.setFloat("onboard_spline_late", 0.0f);
        ev.setInt("onboard_has_pending_spline", 0);
        ev.setFloat("onboard_pending_spline_early", 0.0f);
        ev.setFloat("onboard_pending_spline_mid", 0.0f);
        ev.setFloat("onboard_pending_spline_late", 0.0f);
        ev.setInt("onboard_vfe_samples", 0);
        ev.setInt("onboard_cpbo_points", static_cast<int>(workspace_->points.size()));
        ev.setInt("onboard_cpbo_comparisons", static_cast<int>(workspace_->comparisons.size()));
        ev.setInt("onboard_actor_history_pairs", static_cast<int>(actorHistoryPairs));
        ev.setInt("onboard_last_mpc_us", static_cast<int>(workspace_->lastActorTickUs));
        ev.setInt("onboard_last_cpbo_ms", static_cast<int>(workspace_->lastCpboFitMs));
        ev.setInt("onboard_persisted", persistedStateLoaded_.load(std::memory_order_acquire) ? 1 : 0);
        ev.setInt("onboard_prior_loaded", modelsReady ? 1 : 0);
    }
    queueMainThreadEvent(std::move(ev));
}

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
