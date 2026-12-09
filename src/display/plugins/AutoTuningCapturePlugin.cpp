#include "AutoTuningCapturePlugin.h"
#include "autotuning/AutoTuningPayloadMetadata.h"

#include <WiFi.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <display/core/AutoTuning.h>
#include <display/core/Controller.h>
#include <display/core/EpochTime.h>
#include <display/core/PluginManager.h>
#include <display/core/ProfileManager.h>
#include <display/core/process/BrewProcess.h>
#include <display/core/process/GrindProcess.h>
#include <display/models/shot_log_format.h>
#include <esp_system.h>
#include <mutex>

namespace {
constexpr float MAX_CANONICAL_FLOW_G_PER_S = 20.0f;
constexpr int SHOT_SAMPLE_INTERVAL_MS = 250;
constexpr int SHOT_MAX_SAMPLES = 240; // 60s at 4Hz
constexpr float SHOT_TARGET_ACTIVE_EPSILON = 0.001f;
constexpr size_t SHOT_FINISH_SETTLE_SAMPLES = 2;
constexpr float SHOT_FINISH_SETTLE_MAX_DELTA_G = 1.0f;

static const char *phaseTypeName(PhaseType phase) {
    switch (phase) {
    case PhaseType::PHASE_TYPE_PREINFUSION:
        return "preinfusion";
    case PhaseType::PHASE_TYPE_BREW:
        return "brew";
    default:
        return "brew";
    }
}

static const char *pumpTargetName(bool pumpIsSimple, PumpTarget pumpTarget) {
    if (pumpIsSimple) {
        return "simple";
    }
    switch (pumpTarget) {
    case PumpTarget::PUMP_TARGET_PRESSURE:
        return "pressure";
    case PumpTarget::PUMP_TARGET_FLOW:
        return "flow";
    default:
        return "pressure";
    }
}

static const char *shotEndStateName(bool finished, bool manual) { return finished ? (manual ? "manual_finished" : "finished") : "interrupted"; }

static std::string toLowerCopy(const String &src) {
    std::string out(src.c_str());
    for (char &ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

static void populateLiveShotStartContext(Controller *controller, AutoTuning::LiveShotStarted &event) {
    if (!controller) {
        return;
    }
    const Settings &settings = controller->getSettings();
    const AutoTuning::Router router(settings.getRLOptimizerConfiguration(), controller->getOptimizerTransport());
    event.beanContextId = settings.getRLBeanContextId().c_str();
    event.liveAssistEnabled = !settings.isRLOnBoardShadowOnly();
    event.dialInActive = router.optimizationActive();
    event.tasteLearningEnabled = settings.isRLOnBoardTasteLearning();

    float dose = static_cast<float>(settings.getTargetGrindVolume());
    if (!std::isfinite(dose) || dose <= 1.0f) {
        dose = 0.0f;
    }

    if (ProfileManager *pm = controller->getProfileManager()) {
        const Profile &sel = pm->getSelectedProfile();
        event.profileId = sel.id.c_str();
        event.isAdaptiveProfile = (sel.id == ADAPTIVE_RL_PROFILE_ID);
        if (dose <= 1.0f && std::isfinite(sel.dose) && sel.dose > 1.0f) {
            dose = sel.dose;
        }
        if (dose <= 1.0f) {
            dose = 18.0f;
        }
        dose = std::clamp(dose, 6.0f, 30.0f);
        event.doseG = dose;

        if (!event.isAdaptiveProfile && !sel.utility && !sel.phases.empty()) {
            const std::string text = toLowerCopy(sel.label) + " " + toLowerCopy(sel.description);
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

            for (const Phase &ph : sel.phases) {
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

            std::uint8_t primaryMode = 0; // Adaptive
            if (flowPhases > 0 && pressPhases == 0) {
                primaryMode = 2; // Flow
            } else if (pressPhases > 0 && flowPhases == 0) {
                primaryMode = 1; // Pressure
            }

            float maxP = maxExplicitP;
            if (primaryMode == 2 && hasUnconstrainedP) {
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
                maxQ = std::max(maxQ, (primaryMode == 2) ? 8.0f : 6.0f);
            }
            maxQ = std::clamp(maxQ + 0.5f, 1.2f, 8.0f);

            const float minP = (maxP <= 4.0f) ? 0.5f : 1.0f;
            event.styleMinPressureBar = minP;
            event.styleMaxPressureBar = std::max(minP + 0.5f, maxP);
            event.styleMaxFlowMlS = maxQ;
            event.stylePrimaryMode = primaryMode;

            const float totalVol = sel.getTotalVolume();
            if (std::isfinite(totalVol) && totalVol >= 10.0f) {
                event.targetYieldG = std::clamp(totalVol, 15.0f, 85.0f);
            } else {
                event.targetYieldG = std::clamp(2.0f * dose, 15.0f, 85.0f);
            }
        } else {
            // [RL] Adaptive Espresso: open envelope and neutral nominal yield hint (2.0 * dose).
            event.styleMinPressureBar = 0.5f;
            event.styleMaxPressureBar = 10.5f;
            event.styleMaxFlowMlS = 8.0f;
            event.stylePrimaryMode = 0;
            event.targetYieldG = std::clamp(2.0f * dose, 15.0f, 85.0f);
        }
    } else {
        if (dose <= 1.0f) {
            dose = 18.0f;
        }
        dose = std::clamp(dose, 6.0f, 30.0f);
        event.doseG = dose;
        event.targetYieldG = std::clamp(2.0f * dose, 15.0f, 85.0f);
    }
}

struct BrewProcessSnapshot {
    bool available = false;
    double stopMeasuredVolume = 0.0;
    bool stopPredictionApplied = false;
    double brewDelay = 0.0;
    double stopVolumetricRate = 0.0;
    double stopPredictedAddedVolume = 0.0;
    double stopPredictedVolume = 0.0;
    unsigned int phaseIndex = 0;
    String phaseName;
    PhaseType phaseType = PhaseType::PHASE_TYPE_BREW;
    float phaseElapsedS = 0.0f;
    bool pumpIsSimple = true;
    PumpTarget pumpTarget = PumpTarget::PUMP_TARGET_PRESSURE;
    float targetPressure = 0.0f;
    float targetFlow = 0.0f;
    bool valveOpen = false;
    float temperature = 0.0f;
    bool finished = false;
    bool manuallyFinished = false;
    std::uint8_t finalExitReason = 0;
};

} // namespace

AutoTuningCapturePlugin AutoTuningCapture;

void AutoTuningCapturePlugin::setup(Controller *ctrl, PluginManager *pm) {
    this->controller = ctrl;
    this->pluginManager = pm;
    shotSamples.reserve(SHOT_MAX_SAMPLES);

    pm->on("controller:volumetric-measurement:estimation:change",
           [this](Event const &event) { currentEstimatedWeight.store(event.getFloat("value"), std::memory_order_relaxed); });
    pm->on("controller:volumetric-measurement:bluetooth:change",
           [this](Event const &event) { currentBluetoothWeight.store(event.getFloat("value"), std::memory_order_relaxed); });
#ifndef GAGGIMATE_DISABLE_HARDWARE_SCALE
    pm->on("controller:volumetric-measurement:hardware:change",
           [this](Event const &event) { currentHardwareWeight.store(event.getFloat("value"), std::memory_order_relaxed); });
#endif

    pm->on("controller:grind:start", [this](Event const &) {
        std::lock_guard<std::mutex> guard(captureMutex);
        pendingMeasuredDoseAvailable = false;
        pendingMeasuredDoseG = 0.0f;
    });
    pm->on("controller:grind:end", [this](Event const &) {
        std::lock_guard<std::mutex> guard(captureMutex);
        captureCompletedGrindDose();
    });

    pm->on("rl:recommendation:received", [this](Event const &event) {
        std::lock_guard<std::mutex> guard(captureMutex);
        handleRecommendationReceived(event);
    });
    pm->on("rl:recommendation:cleared", [this](Event const &) {
        std::lock_guard<std::mutex> guard(captureMutex);
        clearLatestRecommendation();
    });

    pm->on("controller:brew:start", [this](Event const &event) {
        std::lock_guard<std::mutex> guard(captureMutex);
        if (shouldCaptureShot() && event.getInt("utility") == 0) {
            resetShotCapture();
            shotOptimizerDeliveryRequired = optimizerDeliveryRequired();
            shotCpboOptimizationActive =
                controller &&
                AutoTuning::Router(controller->getSettings().getRLOptimizerConfiguration(),
                                   controller->getOptimizerTransport())
                    .optimizationActive();
            shotCommunityUploadRequired = controller->getSettings().isRLCommunityUploadEnabled();
            if (shotCpboOptimizationActive && hasRecommendation) {
                shotHasRecommendation = true;
                shotRecommendation = latestRecommendation;
            }
            AutoTuningPayloadMetadata::captureRecipe(controller, shotRecipe);
            shotRecipe.grinder.observed = false; // The post-shot recipe answer confirms manual input.
            shotMeasuredDoseAvailable = pendingMeasuredDoseAvailable;
            shotMeasuredDoseG = pendingMeasuredDoseG;
            pendingMeasuredDoseAvailable = false;
            pendingMeasuredDoseG = 0.0f;
            isBrewing = true;
            brewStartMs = millis();
            shotStartedAt = EpochTime::now();
            currentShotId = makeShotId();
            shotSource = static_cast<int>(controller->getCurrentVolumetricSource());
            captureHistoryStartMetadata(static_cast<std::uint32_t>(std::max(0, event.getInt("history_id"))));
            currentBluetoothWeight.store(0.0f, std::memory_order_relaxed);
            currentHardwareWeight.store(0.0f, std::memory_order_relaxed);
            currentEstimatedWeight.store(0.0f, std::memory_order_relaxed);
            publishLiveShotStarted();
        }
    });

    pm->on("controller:brew:end", [this](Event const &) {
        std::lock_guard<std::mutex> guard(captureMutex);
        const bool capturedEspressoShot = isBrewing && !shotSamples.empty();
        if (capturedEspressoShot) {
            unsigned long finishedAtMs = 0;
            if (controller) {
                std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
                Process *lastProcess = controller->getLastProcess();
                if (lastProcess && lastProcess->getType() == MODE_BREW) {
                    finishedAtMs = static_cast<BrewProcess *>(lastProcess)->finished;
                }
            }
            latchShotStop(finishedAtMs);
            if (shotStopElapsedMs == 0) {
                const unsigned long stopElapsedMs = millis() - brewStartMs;
                shotStopElapsedMs = static_cast<uint16_t>(std::min<unsigned long>(stopElapsedMs, 0xFFFFUL));
            }
            trimShotSamplesToElapsed(shotStopElapsedMs);
            isBrewing = false;
            const char *endState = "interrupted";
            if (controller) {
                std::lock_guard<std::recursive_mutex> processGuard(controller->getProcessLock());
                Process *lastProcess = controller->getLastProcess();
                if (lastProcess && lastProcess->getType() == MODE_BREW &&
                    static_cast<BrewProcess *>(lastProcess)->processPhase == ProcessPhase::FINISHED) {
                    endState = static_cast<BrewProcess *>(lastProcess)->manuallyFinished ? "manual_finished" : "finished";
                }
            }
            publishLiveShotEnded(endState);
            publishShotProfile();
        }
        resetShotCapture();
    });
}

void AutoTuningCapturePlugin::loop() {
    {
        std::lock_guard<std::mutex> guard(captureMutex);
        if (isBrewing) {
            unsigned long finishedAtMs = 0;
            if (controller) {
                std::lock_guard<std::recursive_mutex> processGuard(controller->getProcessLock());
                Process *process = controller->getProcess();
                if (process && process->getType() == MODE_BREW) {
                    finishedAtMs = static_cast<BrewProcess *>(process)->finished;
                }
            }
            if (!latchShotStop(finishedAtMs) && shotStopElapsedMs == 0) {
                unsigned long elapsed = millis() - brewStartMs;
                if (elapsed - lastSampleMs >= SHOT_SAMPLE_INTERVAL_MS && shotSamples.size() < SHOT_MAX_SAMPLES) {
                    recordShotSample();
                    lastSampleMs = elapsed;
                }
            }
        }
    }
}

void AutoTuningCapturePlugin::resetShotCapture() {
    isBrewing = false;
    brewStartMs = 0;
    lastSampleMs = 0;
    shotStartedAt = 0;
    liveShotStartedAtMs = 0;
    liveShotActive = false;
    shotStopElapsedMs = 0;
    shotStopWeightG = 0.0f;
    measuredFlowGPerS = 0.0f;
    currentShotId = "";
    shotMeasuredDoseAvailable = false;
    shotMeasuredDoseG = 0.0f;
    shotOptimizerDeliveryRequired = false;
    shotCpboOptimizationActive = false;
    shotCommunityUploadRequired = false;
    shotHasRecommendation = false;
    shotRecommendation = AutoTuning::RecommendationReference{};
    shotHistory = AutoTuning::ShotHistoryMetadata{};
    lastHistoryPhase = 0xFF;
    shotSamples.clear();
}

void AutoTuningCapturePlugin::recordShotSample() {
    const uint16_t elapsedMs = static_cast<uint16_t>(millis() - brewStartMs);
    const float shotWeightG = currentShotWeightG();
    const float beverageFlowGPerS = currentShotFlowGPerS(shotWeightG, elapsedMs);
    AutoTuning::PumpTargetMode pumpTargetMode = AutoTuning::PumpTargetMode::Simple;
    bool valveOpen = false;
    captureCurrentBrewControl(pumpTargetMode, valveOpen);

    AutoTuning::ShotSample sample;
    sample.pressure = controller->getCurrentPressure();
    sample.targetPressure = controller->getTargetPressure();
    sample.flow = beverageFlowGPerS;
    sample.pumpFlow = controller->getCurrentPumpFlow();
    sample.targetFlow = controller->getTargetFlow();
    sample.temperature = controller->getCurrentTemp();
    sample.targetTemperature = controller->getTargetTemp();
    sample.weight = shotWeightG;
    sample.measuredWeight = currentMeasuredWeightG();
    sample.estimatedWeight = currentEstimatedWeight.load(std::memory_order_relaxed);
    sample.measuredFlow = updateMeasuredFlowGPerS(sample.measuredWeight, elapsedMs);
    sample.puckFlow = controller->getCurrentPuckFlow();
    sample.puckResistance = controller->getCurrentPuckResistance();
    sample.pumpTargetMode = pumpTargetMode;
    sample.valveOpen = valveOpen;
    sample.systemInfo = captureHistorySystemInfo();
    sample.waterPumped = controller->getCurrentWaterPumped();
    sample.elapsedMs = elapsedMs;
    captureHistoryPhaseTransition();
    shotSamples.push_back(sample);

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    if (controller) {
        const AutoTuning::Router router(controller->getSettings().getRLOptimizerConfiguration(),
                                        controller->getOptimizerTransport());
        AutoTuning::OnBoardOptimizerPort *onBoard =
            router.useOnBoardOptimizer() ? controller->getOnBoardOptimizer() : nullptr;
        if (onBoard != nullptr && onBoard->ready()) {
            AutoTuning::LiveShotSample event;
            event.shotId = currentShotId.c_str();
            event.machineId = machineId().c_str();
            event.timestampMs = liveShotStartedAtMs + elapsedMs;
            event.sequence = static_cast<std::uint16_t>(shotSamples.size() - 1);
            event.sample = sample;
            onBoard->onLiveShotSample(event);
        }
    }
#endif

    if (liveShotActive && controller) {
        AutoTuning::OptimizerTransportPort *transport = controller->getOptimizerTransport();
        if (transport) {
            AutoTuning::LiveShotSample event;
            event.shotId = currentShotId.c_str();
            event.machineId = machineId().c_str();
            event.timestampMs = liveShotStartedAtMs + elapsedMs;
            event.sequence = static_cast<std::uint16_t>(shotSamples.size() - 1);
            event.sample = sample;
            transport->publishLiveShotSample(event);
        }
    }
}

void AutoTuningCapturePlugin::publishLiveShotStarted() {
    liveShotStartedAtMs = shotStartedAt * 1000;
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    if (controller) {
        const AutoTuning::Router router(controller->getSettings().getRLOptimizerConfiguration(),
                                        controller->getOptimizerTransport());
        AutoTuning::OnBoardOptimizerPort *onBoard =
            router.useOnBoardOptimizer() ? controller->getOnBoardOptimizer() : nullptr;
        if (onBoard != nullptr && onBoard->ready()) {
            AutoTuning::LiveShotStarted event;
            event.shotId = currentShotId.c_str();
            event.machineId = machineId().c_str();
            event.startedAtMs = liveShotStartedAtMs;
            event.sampleIntervalMs = SHOT_SAMPLE_INTERVAL_MS;
            event.weightSource = weightSourceName();
            event.flowSource = flowSourceName();
            onBoard->onLiveShotStarted(event);
        }
    }
#endif
    bool offBoardLiveTelemetryRequired = false;
    if (controller) {
        const Settings &settings = controller->getSettings();
        const AutoTuning::Router router(settings.getRLOptimizerConfiguration(), controller->getOptimizerTransport());
        offBoardLiveTelemetryRequired =
            router.routeOffBoardTransport() &&
            (!settings.isRLOnBoardShadowOnly() || settings.isRLOnBoardShadowLogging());
    }
    liveShotActive = (shotOptimizerDeliveryRequired || offBoardLiveTelemetryRequired) &&
                     liveShotStartedAtMs >= EpochTime::MIN_VALID * 1000;
    if (!liveShotActive || !controller)
        return;

    AutoTuning::OptimizerTransportPort *transport = controller->getOptimizerTransport();
    if (!transport)
        return;

    AutoTuning::LiveShotStarted event;
    event.shotId = currentShotId.c_str();
    event.machineId = machineId().c_str();
    event.startedAtMs = liveShotStartedAtMs;
    event.sampleIntervalMs = SHOT_SAMPLE_INTERVAL_MS;
    event.weightSource = weightSourceName();
    event.flowSource = flowSourceName();
    populateLiveShotStartContext(controller, event);
    liveShotActive = transport->publishLiveShotStarted(event);
}

void AutoTuningCapturePlugin::publishLiveShotEnded(const char *endState) {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    if (controller) {
        const AutoTuning::Router router(controller->getSettings().getRLOptimizerConfiguration(),
                                        controller->getOptimizerTransport());
        AutoTuning::OnBoardOptimizerPort *onBoard =
            router.useOnBoardOptimizer() ? controller->getOnBoardOptimizer() : nullptr;
        if (onBoard != nullptr && onBoard->ready()) {
            AutoTuning::LiveShotEnded event;
            event.shotId = currentShotId.c_str();
            event.machineId = machineId().c_str();
            event.endedAtMs = liveShotStartedAtMs + shotStopElapsedMs;
            event.finalSequence = shotSamples.empty() ? 0 : static_cast<std::uint16_t>(shotSamples.size() - 1);
            event.elapsedMs = shotStopElapsedMs;
            event.endState = endState ? endState : "manual_or_interrupted";
            onBoard->onLiveShotEnded(event);
        }
    }
#endif
    if (!liveShotActive || !controller)
        return;

    AutoTuning::OptimizerTransportPort *transport = controller->getOptimizerTransport();
    if (!transport)
        return;

    AutoTuning::LiveShotEnded event;
    event.shotId = currentShotId.c_str();
    event.machineId = machineId().c_str();
    event.endedAtMs = liveShotStartedAtMs + shotStopElapsedMs;
    event.finalSequence = shotSamples.empty() ? 0 : static_cast<std::uint16_t>(shotSamples.size() - 1);
    event.elapsedMs = shotStopElapsedMs;
    event.endState = endState ? endState : "manual_or_interrupted";
    transport->publishLiveShotEnded(event);
    liveShotActive = false;
}

bool AutoTuningCapturePlugin::latchShotStop(unsigned long finishedAtMs) {
    if (shotStopElapsedMs > 0 || finishedAtMs == 0)
        return shotStopElapsedMs > 0;

    unsigned long stopElapsedMs = millis() - brewStartMs;
    if (finishedAtMs >= brewStartMs) {
        stopElapsedMs = finishedAtMs - brewStartMs;
    }
    shotStopElapsedMs = static_cast<uint16_t>(std::min<unsigned long>(stopElapsedMs, 0xFFFFUL));
    shotStopWeightG = shotWeightAtElapsed(shotStopElapsedMs);
    trimShotSamplesToElapsed(shotStopElapsedMs);
    appendShotStopSample(shotStopElapsedMs, shotStopWeightG);
    return true;
}

void AutoTuningCapturePlugin::trimShotSamplesToElapsed(uint16_t elapsedMs) {
    if (elapsedMs == 0 || shotSamples.empty())
        return;

    size_t keep = shotSamples.size();
    while (keep > 1 && shotSamples[keep - 1].elapsedMs > elapsedMs) {
        keep--;
    }
    if (keep >= shotSamples.size())
        return;
    shotSamples.resize(keep);
}

bool AutoTuningCapturePlugin::trimShotSamplesToInactiveControlTail() {
    const size_t sampleCount = shotSamples.size();
    if (sampleCount < 3) {
        return false;
    }

    bool sawActiveTarget = false;
    for (size_t i = 0; i < sampleCount; i++) {
        const AutoTuning::ShotSample &sample = shotSamples[i];
        const bool targetActive = std::fabs(sample.targetPressure) > SHOT_TARGET_ACTIVE_EPSILON ||
                                  std::fabs(sample.targetFlow) > SHOT_TARGET_ACTIVE_EPSILON;
        if (targetActive) {
            sawActiveTarget = true;
            continue;
        }
        if (!sawActiveTarget)
            continue;

        const bool controlsInactive = sample.pumpTargetMode == AutoTuning::PumpTargetMode::Simple && !sample.valveOpen;
        if (!controlsInactive)
            continue;

        size_t keep = std::max<size_t>(2, i);
        if (i > 0) {
            size_t settledKeep = keep;
            float previousWeight = shotSamples[i - 1].weight;
            const size_t settleEnd = std::min(sampleCount, i + SHOT_FINISH_SETTLE_SAMPLES);
            for (size_t j = i; j < settleEnd; j++) {
                const float currentWeight = shotSamples[j].weight;
                if (!std::isfinite(previousWeight) || !std::isfinite(currentWeight))
                    break;
                if (std::fabs(currentWeight - previousWeight) > SHOT_FINISH_SETTLE_MAX_DELTA_G)
                    break;
                settledKeep = j + 1;
                previousWeight = currentWeight;
            }
            keep = std::max(keep, settledKeep);
        }
        if (keep >= sampleCount)
            return false;

        shotSamples.resize(keep);
        shotStopElapsedMs = shotSamples.back().elapsedMs;
        shotStopWeightG = shotSamples.back().weight;
        return true;
    }
    return false;
}

void AutoTuningCapturePlugin::appendShotStopSample(uint16_t elapsedMs, float weightG) {
    if (elapsedMs == 0 || shotSamples.empty())
        return;

    if (shotSamples.back().elapsedMs == elapsedMs) {
        shotSamples.back().weight = weightG;
        return;
    }

    AutoTuning::ShotSample sample = shotSamples.back();
    const float stopFlow = currentShotFlowGPerS(weightG, elapsedMs);
    sample.flow = stopFlow;
    sample.weight = weightG;
    sample.elapsedMs = elapsedMs;
    if (shotSamples.size() >= SHOT_MAX_SAMPLES) {
        shotSamples.back() = sample;
    } else {
        shotSamples.push_back(sample);
    }
}

void AutoTuningCapturePlugin::publishShotProfile() {
    if (shotSamples.empty())
        return;

    if (shotStopElapsedMs > 0) {
        trimShotSamplesToElapsed(shotStopElapsedMs);
    }
    trimShotSamplesToInactiveControlTail();
    const uint16_t shotElapsedMs =
        shotStopElapsedMs > 0 ? shotStopElapsedMs : (!shotSamples.empty() ? shotSamples.back().elapsedMs : 0);
    float beverageOutG =
        shotStopWeightG > 0.0f ? shotStopWeightG : (!shotSamples.empty() ? shotSamples.back().weight : currentShotWeightG());
    BrewProcessSnapshot brew;
    if (controller) {
        std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
        Process *lastProcess = controller->getLastProcess();
        if (lastProcess && lastProcess->getType() == MODE_BREW) {
            auto *process = static_cast<BrewProcess *>(lastProcess);
            const Phase &phase = process->currentPhase;
            const unsigned long phaseEndMs = process->finished > 0 ? process->finished : millis();

            brew.available = true;
            brew.stopMeasuredVolume = process->stopMeasuredVolume;
            brew.stopPredictionApplied = process->stopPredictionApplied;
            brew.brewDelay = process->brewDelay;
            brew.stopVolumetricRate = process->stopVolumetricRate;
            brew.stopPredictedAddedVolume = process->stopPredictedAddedVolume;
            brew.stopPredictedVolume = process->stopPredictedVolume;
            brew.phaseIndex = process->phaseIndex;
            brew.phaseName = phase.name;
            brew.phaseType = phase.phase;
            brew.phaseElapsedS =
                phaseEndMs >= process->currentPhaseStarted ? (phaseEndMs - process->currentPhaseStarted) / 1000.0f : 0.0f;
            brew.pumpIsSimple = phase.pumpIsSimple;
            if (!phase.pumpIsSimple) {
                brew.pumpTarget = phase.pumpAdvanced.target;
                brew.targetPressure = phase.pumpAdvanced.pressure;
                brew.targetFlow = phase.pumpAdvanced.flow;
            }
            brew.valveOpen = phase.valve > 0;
            brew.temperature = process->getTemperature();
            brew.finished = process->processPhase == ProcessPhase::FINISHED;
            brew.manuallyFinished = process->manuallyFinished;
            brew.finalExitReason =
                static_cast<std::uint8_t>(brew.finished ? process->lastExitReason : PhaseExitReason::ABORTED);

            if (std::isfinite(brew.stopMeasuredVolume) && brew.stopMeasuredVolume > 0.0) {
                beverageOutG = static_cast<float>(brew.stopMeasuredVolume);
            }
        }
    }

    AutoTuning::ShotRecord shot;
    const String shotId = currentShotId.isEmpty() ? makeShotId() : currentShotId;
    shot.shotId = shotId.c_str();
    shot.machineId = machineId().c_str();
    shot.timestamp = shotStartedAt;
    shot.localOptimizationEnabled = shotCpboOptimizationActive;
    // Enabling mid-shot cannot opt an earlier sample stream in, while disabling
    // remains an immediate consent veto before anything is queued.
    shot.communityUploadEnabled =
        shotCommunityUploadRequired && controller && controller->getSettings().isRLCommunityUploadEnabled();
    shot.weightSource = weightSourceName();
    shot.flowSource = flowSourceName();
    shot.pumpFlowInterpretation = "available pump flow at current pressure scaled by pump duty";
    shot.pumpFlowCalibrationRequired = pumpFlowCalibrationRequired();
    if (shot.pumpFlowCalibrationRequired) {
        shot.predictiveWeightInterpretation = "estimated beverage output from pump/puck model";
    }
    shot.beverageOutG = roundf(beverageOutG * 10.0f) / 10.0f;
    shot.shotTimeS = roundf((shotElapsedMs / 1000.0f) * 10.0f) / 10.0f;
    shot.recipe = shotRecipe;
    AutoTuningPayloadMetadata::captureProfile(controller, shot.profile);
    const float configuredDoseG = shotRecipe.doseTargetG.value_or(0.0f);
    if (configuredDoseG > 0.0f) {
        shot.recipe.doseTargetG = roundf(configuredDoseG * 10.0f) / 10.0f;
    }
    if (shotMeasuredDoseAvailable) {
        shot.measuredDoseG = roundf(shotMeasuredDoseG * 10.0f) / 10.0f;
        shot.doseObserved = true;
    }
    if (brew.available) {
        shot.predictiveStopApplied = brew.stopPredictionApplied;
        shot.predictiveStopDelayMs = static_cast<float>(brew.brewDelay);
        shot.predictiveStopRateGPerS = static_cast<float>(brew.stopVolumetricRate * 1000.0);
        shot.predictiveStopLeadG = static_cast<float>(brew.stopPredictedAddedVolume);
        if (brew.stopPredictionApplied && std::isfinite(brew.stopPredictedVolume) && brew.stopPredictedVolume > 0.0) {
            shot.predictedFinalBeverageOutG = static_cast<float>(brew.stopPredictedVolume);
        }
        shot.finalPhase.available = true;
        shot.finalPhase.index = brew.phaseIndex;
        shot.finalPhase.name = brew.phaseName.c_str();
        shot.finalPhase.type = phaseTypeName(brew.phaseType);
        shot.finalPhase.elapsedS = roundf(brew.phaseElapsedS * 10.0f) / 10.0f;
        shot.finalPhase.pumpTarget = pumpTargetName(brew.pumpIsSimple, brew.pumpTarget);
        if (!brew.pumpIsSimple && brew.targetPressure >= 0.0f) {
            shot.finalPhase.targetPressure = brew.targetPressure;
        }
        if (!brew.pumpIsSimple && brew.targetFlow >= 0.0f) {
            shot.finalPhase.targetFlow = brew.targetFlow;
        }
        shot.finalPhase.valveOpen = brew.valveOpen;
        shot.finalPhase.temperatureC = brew.temperature;
        shot.finalPhase.shotEndState = shotEndStateName(brew.finished, brew.manuallyFinished);
        shotHistory.brewDelayMs =
            static_cast<std::uint16_t>(std::clamp(brew.brewDelay, 0.0, static_cast<double>(UINT16_MAX)));
        shotHistory.finalExitReason = brew.finalExitReason;
    }
    if (!shotSamples.empty()) {
        shotHistory.finalMeasuredWeightG = shotSamples.back().measuredWeight;
    }
    shot.history = shotHistory;
    if (shotHasRecommendation) {
        shot.recommendation = shotRecommendation;
    }

    const bool localDeliveryRequired = shotOptimizerDeliveryRequired;
    const bool doseConfirmationRequired = shotCpboOptimizationActive && brew.finished;
    AutoTuning::ShotCompletion completion;
    completion.shotId = shot.shotId;
    completion.recommendation = shotRecommendation;
    completion.preferenceRequest =
        AutoTuning::preferenceRequestFromRecommendation(shotRecommendation, completion.shotId);
    completion.doseTargetG = configuredDoseG;
    AutoTuning::ShotCaptureDisposition disposition;
    disposition.doseConfirmationRequired = doseConfirmationRequired;
    disposition.optimizerDeliveryRequired = localDeliveryRequired || shot.communityUploadEnabled;
    disposition.communityUploadRequired = false; // Container owns cloud delivery.

    if (!pluginManager) {
        return;
    }

    shot.samples = AutoTuning::ArrayView<const AutoTuning::ShotSample>(shotSamples.data(), shotSamples.size());
    AutoTuning::AutoTuningRecordStorePort *store = controller ? controller->getAutoTuningRecordStore() : nullptr;
    if (!store || !store->enqueueShot(shot, completion, disposition)) {
        ESP_LOGE("AutoTuningCapture", "Unable to queue shot %s for durable storage", shotId.c_str());
        return;
    }

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    // When Dial-In (CPBO) is off/paused, still update the on-board hydraulic VFE world model
    // silently so Live Assist (and shadow logging) tracks bean aging with zero prompts.
    if (!localDeliveryRequired && controller && !shot.utility && !shot.excludeFromLocalOptimization &&
        !shotSamples.empty()) {
        const AutoTuning::Router router(controller->getSettings().getRLOptimizerConfiguration(),
                                        controller->getOptimizerTransport());
        AutoTuning::OnBoardOptimizerPort *onBoard =
            router.useOnBoardOptimizer() ? controller->getOnBoardOptimizer() : nullptr;
        if (onBoard != nullptr && onBoard->ready() &&
            (!onBoard->shadowModeOnly() || onBoard->shadowLoggingEnabled())) {
            onBoard->submitHydraulicShot(shot);
        }
    }
#endif

    // ShotHistory snapshots its current history id from this event. The durable
    // replay is written by the record-store worker so filesystem work cannot
    // delay pump shutdown or the next controller command.
    Event capturedEvent;
    capturedEvent.id = "rl:shot:captured";
    capturedEvent.setString("shot_id", shotId);
    capturedEvent.setString("recommendation_id", shotRecommendation.recommendationId.c_str());
    capturedEvent.setInt("history_id", static_cast<int>(shotHistory.id));
    pluginManager->trigger(capturedEvent);
}

void AutoTuningCapturePlugin::captureCompletedGrindDose() {
    pendingMeasuredDoseAvailable = false;
    pendingMeasuredDoseG = 0.0f;
    if (!controller) {
        return;
    }
    double measuredDoseG = 0.0;
    {
        std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
        Process *lastProcess = controller->getLastProcess();
        if (!lastProcess || lastProcess->getType() != MODE_GRIND) {
            return;
        }
        auto *grind = static_cast<GrindProcess *>(lastProcess);
        if (grind->target != ProcessTarget::VOLUMETRIC || !std::isfinite(grind->currentVolume) ||
            grind->currentVolume < AutoTuning::RECIPE_DOMAIN_DOSE_MIN_G ||
            grind->currentVolume > AutoTuning::RECIPE_DOMAIN_DOSE_MAX_G) {
            return;
        }
        measuredDoseG = grind->currentVolume;
    }
    pendingMeasuredDoseG = static_cast<float>(measuredDoseG);
    pendingMeasuredDoseAvailable = true;
}

void AutoTuningCapturePlugin::handleRecommendationReceived(Event const &event) {
    AutoTuning::Recommendation const *recommendation = event.getPayload<AutoTuning::Recommendation>();
    if (!recommendation) {
        clearLatestRecommendation();
        return;
    }
    hasRecommendation = true;
    latestRecommendation.recommendationId = recommendation->recommendationId;
    latestRecommendation.installId = recommendation->installId;
    latestRecommendation.optimizationRunId = recommendation->optimizationRunId;
    latestRecommendation.anchorShotId = recommendation->comparisonAnchorShotId;
    latestRecommendation.comparisonMode = recommendation->comparisonMode;
    latestRecommendation.tasteGoal = recommendation->tasteGoal;
    latestRecommendation.preferenceFeedbackRequired = recommendation->preferenceFeedbackRequired;
    latestRecommendation.grindDeltaStepsFromCurrent = recommendation->grindDeltaStepsFromCurrent;
    latestRecommendation.grindDeltaMicronsFromCurrent = recommendation->grindDeltaMicronsFromCurrent;
    latestRecommendation.projectedRelativeStepFromReference = recommendation->projectedRelativeStepFromReference;
    latestRecommendation.projectedRelativeMicronsFromReference = recommendation->projectedRelativeMicronsFromReference;
    latestRecommendation.nextDoseG = recommendation->nextDoseG;
    latestRecommendation.targetYieldG = recommendation->targetYieldG;
    latestRecommendation.targetRatio = recommendation->targetRatio;
}

void AutoTuningCapturePlugin::clearLatestRecommendation() {
    hasRecommendation = false;
    latestRecommendation = AutoTuning::RecommendationReference{};
}

bool AutoTuningCapturePlugin::shouldCaptureShot() const {
    return controller != nullptr;
}

bool AutoTuningCapturePlugin::optimizerDeliveryRequired() const {
    if (!controller)
        return false;
    Settings const &settings = controller->getSettings();
    return AutoTuning::Router(settings.getRLOptimizerConfiguration(), controller->getOptimizerTransport())
        .tasteLearningActive();
}

String AutoTuningCapturePlugin::machineTopicId() const {
    String mac = WiFi.macAddress();
    mac.replace(":", "_");
    return mac;
}

String AutoTuningCapturePlugin::machineId() const { return "gaggimate:" + machineTopicId(); }

String AutoTuningCapturePlugin::makeShotId() const {
    char randomId[34];
    snprintf(randomId, sizeof(randomId), "%08lx%08lx%08lx%08lx", static_cast<unsigned long>(esp_random()),
             static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()),
             static_cast<unsigned long>(esp_random()));
    return "shot_" + machineTopicId() + "_" + String(randomId);
}

float AutoTuningCapturePlugin::doseTargetG() const {
    if (!controller)
        return 0.0f;
    return static_cast<float>(controller->getSettings().getTargetGrindVolume());
}

float AutoTuningCapturePlugin::currentShotWeightG() const {
    if (!controller)
        return currentBluetoothWeight.load(std::memory_order_relaxed);

    switch (static_cast<VolumetricMeasurementSource>(shotSource)) {
    case VolumetricMeasurementSource::HARDWARE_SCALE:
        return currentHardwareWeight.load(std::memory_order_relaxed);
    case VolumetricMeasurementSource::FLOW_ESTIMATION:
        return currentEstimatedWeight.load(std::memory_order_relaxed);
    case VolumetricMeasurementSource::BLUETOOTH:
        return currentBluetoothWeight.load(std::memory_order_relaxed);
    case VolumetricMeasurementSource::INACTIVE:
    default:
        const float bluetooth = currentBluetoothWeight.load(std::memory_order_relaxed);
        return bluetooth > 0.0f ? bluetooth : currentEstimatedWeight.load(std::memory_order_relaxed);
    }
}

float AutoTuningCapturePlugin::currentMeasuredWeightG() const {
    switch (static_cast<VolumetricMeasurementSource>(shotSource)) {
    case VolumetricMeasurementSource::HARDWARE_SCALE:
        return currentHardwareWeight.load(std::memory_order_relaxed);
    case VolumetricMeasurementSource::BLUETOOTH:
        return currentBluetoothWeight.load(std::memory_order_relaxed);
    case VolumetricMeasurementSource::FLOW_ESTIMATION:
    case VolumetricMeasurementSource::INACTIVE:
    default:
        return 0.0f;
    }
}

float AutoTuningCapturePlugin::shotWeightAtElapsed(uint16_t elapsedMs) const {
    const size_t sampleCount = shotSamples.size();
    if (sampleCount == 0) {
        return currentShotWeightG();
    }
    if (elapsedMs <= shotSamples.front().elapsedMs) {
        return shotSamples.front().weight;
    }
    for (size_t i = 1; i < sampleCount; i++) {
        const uint16_t previousMs = shotSamples[i - 1].elapsedMs;
        const uint16_t currentMs = shotSamples[i].elapsedMs;
        if (elapsedMs > currentMs)
            continue;
        const float previousWeight = shotSamples[i - 1].weight;
        const float currentWeight = shotSamples[i].weight;
        if (currentMs <= previousMs)
            return previousWeight;
        const float alpha = static_cast<float>(elapsedMs - previousMs) / static_cast<float>(currentMs - previousMs);
        return previousWeight + (currentWeight - previousWeight) * alpha;
    }
    return shotSamples.back().weight;
}

float AutoTuningCapturePlugin::currentShotFlowGPerS(float currentWeightG, uint16_t elapsedMs) const {
    if (shotSamples.empty()) {
        return 0.0f;
    }
    const uint16_t previousMs = shotSamples.back().elapsedMs;
    if (elapsedMs <= previousMs) {
        return 0.0f;
    }
    const float dtS = static_cast<float>(elapsedMs - previousMs) / 1000.0f;
    if (dtS <= 0.0f || !std::isfinite(dtS) || !std::isfinite(currentWeightG)) {
        return 0.0f;
    }
    const float previousWeightG = shotSamples.back().weight;
    if (!std::isfinite(previousWeightG) || previousWeightG < 0.0f || currentWeightG < 0.0f) {
        return 0.0f;
    }
    const float flow = (currentWeightG - previousWeightG) / dtS;
    if (!std::isfinite(flow) || flow <= 0.0f) {
        return 0.0f;
    }
    return std::min(flow, MAX_CANONICAL_FLOW_G_PER_S);
}

float AutoTuningCapturePlugin::updateMeasuredFlowGPerS(float measuredWeightG, uint16_t elapsedMs) {
    if (shotSamples.empty() || elapsedMs <= shotSamples.back().elapsedMs || !std::isfinite(measuredWeightG)) {
        return measuredFlowGPerS;
    }
    const float previousWeightG = shotSamples.back().measuredWeight;
    const float elapsedS = static_cast<float>(elapsedMs - shotSamples.back().elapsedMs) / 1000.0f;
    const float delta = measuredWeightG - previousWeightG;
    if (elapsedS <= 0.0f || !std::isfinite(previousWeightG) || std::fabs(delta) > MAX_CANONICAL_FLOW_G_PER_S * elapsedS) {
        return measuredFlowGPerS;
    }
    const float instantaneous = delta / elapsedS;
    measuredFlowGPerS = measuredFlowGPerS * 0.75f + instantaneous * 0.25f;
    return measuredFlowGPerS;
}

const char *AutoTuningCapturePlugin::weightSourceName() const {
    switch (static_cast<VolumetricMeasurementSource>(shotSource)) {
    case VolumetricMeasurementSource::HARDWARE_SCALE:
        return "hardware_scale";
    case VolumetricMeasurementSource::BLUETOOTH:
        return "bluetooth_scale";
    case VolumetricMeasurementSource::FLOW_ESTIMATION:
        return "predictive_pump_flow";
    case VolumetricMeasurementSource::INACTIVE:
    default:
        return "unknown";
    }
}

const char *AutoTuningCapturePlugin::flowSourceName() const {
    switch (static_cast<VolumetricMeasurementSource>(shotSource)) {
    case VolumetricMeasurementSource::HARDWARE_SCALE:
    case VolumetricMeasurementSource::BLUETOOTH:
        return "beverage_weight_derivative";
    case VolumetricMeasurementSource::FLOW_ESTIMATION:
        return "predictive_pump_model_derivative";
    case VolumetricMeasurementSource::INACTIVE:
    default:
        return "unknown";
    }
}

bool AutoTuningCapturePlugin::pumpFlowCalibrationRequired() const {
    return static_cast<VolumetricMeasurementSource>(shotSource) == VolumetricMeasurementSource::FLOW_ESTIMATION;
}

void AutoTuningCapturePlugin::captureCurrentBrewControl(AutoTuning::PumpTargetMode &pumpTargetMode, bool &valveOpen) const {
    pumpTargetMode = AutoTuning::PumpTargetMode::Simple;
    valveOpen = false;
    if (!controller)
        return;

    std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
    Process *process = controller->getProcess();
    if (!process || process->getType() != MODE_BREW)
        return;

    auto *brew = static_cast<BrewProcess *>(process);
    if (brew->isAdvancedPump()) {
        switch (brew->getPumpTarget()) {
        case PumpTarget::PUMP_TARGET_PRESSURE:
            pumpTargetMode = AutoTuning::PumpTargetMode::Pressure;
            break;
        case PumpTarget::PUMP_TARGET_FLOW:
            pumpTargetMode = AutoTuning::PumpTargetMode::Flow;
            break;
        default:
            break;
        }
    }
    valveOpen = brew->isActive() && brew->currentPhase.valve > 0;
}

void AutoTuningCapturePlugin::captureHistoryStartMetadata(std::uint32_t historyId) {
    shotHistory = AutoTuning::ShotHistoryMetadata{};
    shotHistory.id = historyId;
    shotHistory.reserved = true;
    if (!controller) {
        return;
    }
    std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
    Process *process = controller->getProcess();
    if (!process || process->getType() != MODE_BREW) {
        return;
    }
    auto *brew = static_cast<BrewProcess *>(process);
    shotHistory.startedVolumetric = brew->target == ProcessTarget::VOLUMETRIC;
    shotHistory.brewDelayMs =
        static_cast<std::uint16_t>(std::clamp(brew->brewDelay, 0.0, static_cast<double>(UINT16_MAX)));
}

void AutoTuningCapturePlugin::captureHistoryPhaseTransition() {
    if (!controller || shotHistory.phaseTransitionCount >= shotHistory.phaseTransitions.size()) {
        return;
    }
    std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
    Process *process = controller->getProcess();
    if (!process || process->getType() != MODE_BREW) {
        return;
    }
    auto *brew = static_cast<BrewProcess *>(process);
    const std::uint8_t phase = static_cast<std::uint8_t>(brew->phaseIndex);
    if (phase == lastHistoryPhase) {
        return;
    }
    AutoTuning::ShotPhaseTransition &transition =
        shotHistory.phaseTransitions[shotHistory.phaseTransitionCount++];
    transition.sampleIndex = static_cast<std::uint16_t>(shotSamples.size());
    transition.phaseNumber = phase;
    transition.exitReason = static_cast<std::uint8_t>(brew->lastExitReason);
    transition.phaseName = brew->currentPhase.name.c_str();
    lastHistoryPhase = phase;
}

std::uint16_t AutoTuningCapturePlugin::captureHistorySystemInfo() const {
    std::uint16_t value = 0;
    if (shotHistory.startedVolumetric) {
        value |= SYSTEM_INFO_SHOT_STARTED_VOLUMETRIC;
    }
    if (controller) {
        std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
        Process *process = controller->getProcess();
        if (process && process->getType() == MODE_BREW) {
            auto *brew = static_cast<BrewProcess *>(process);
            if (brew->target == ProcessTarget::VOLUMETRIC && brew->currentPhase.hasVolumetricTarget() &&
                controller->isVolumetricAvailable()) {
                value |= SYSTEM_INFO_CURRENTLY_VOLUMETRIC;
            }
        }
        if (controller->isBluetoothScaleHealthy()) {
            value |= SYSTEM_INFO_BLUETOOTH_SCALE_CONNECTED;
        }
        if (controller->isVolumetricAvailable()) {
            value |= SYSTEM_INFO_VOLUMETRIC_AVAILABLE;
        }
    }
    return value;
}
