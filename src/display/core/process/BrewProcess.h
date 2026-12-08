#ifndef BREWPROCESS_H
#define BREWPROCESS_H

#include <algorithm>
#include <cmath>
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
#include <display/core/LiveBrewLease.h>
#endif
#include <display/core/LiveBrewTargetUpdate.h>
#include <display/core/constants.h>
#include <display/core/predictive.h>
#include <display/core/process/Process.h>
#include <display/models/profile.h>

class BrewProcess : public Process {
  public:
    Profile profile;
    ProcessTarget target;
    double brewDelay;
    unsigned int phaseIndex = 0;
    Phase currentPhase;
    ProcessPhase processPhase = ProcessPhase::RUNNING;
    unsigned long processStarted = 0;
    unsigned long currentPhaseStarted = 0;
    unsigned long previousPhaseFinished = 0;
    unsigned long finished = 0;
    bool manuallyFinished = false;
    PhaseExitReason lastExitReason = PhaseExitReason::NONE; // why the most recent phase ended (for shot history)
    bool holdPhase = false;                                 // phase 0 runs until release() (hold-to-flush, GM-201)
    bool releaseRequested = false;
    double phaseStartVolume = 0;
    double currentVolume = 0; // most recent volume pushed
    float currentFlow = 0.0f;
    float currentPressure = 0.0f;
    float waterPumped = 0.0f;
    float phaseStartedPumped = 0.0f;
    VolumetricRateCalculator volumetricRateCalculator{PREDICTIVE_TIME};
    double currentPredictedAddedVolume = 0.0;
    double currentPredictedVolume = 0.0;
    double currentVolumetricRate = 0.0;
    bool currentPredictionWouldStop = false;
    double stopMeasuredVolume = 0.0;
    double stopPredictedAddedVolume = 0.0;
    double stopPredictedVolume = 0.0;
    double stopVolumetricRate = 0.0;
    bool stopPredictionApplied = false;

    explicit BrewProcess(Profile profile, ProcessTarget target, double brewDelay = 0.0)
        : profile(profile), target(target), brewDelay(brewDelay) {
        currentPhase = profile.phases.at(phaseIndex);
        processStarted = millis();
        currentPhaseStarted = millis();
        phaseStartPressure = currentPhase.transition.adaptive ? currentPressure : 0;
        phaseStartFlow = currentPhase.transition.adaptive ? currentFlow : 0;
        computeEffectiveTargetsForCurrentPhase();
    }

    void updateVolume(double volume) override { // called even after the Process is no longer active
        currentVolume = volume;
        if (isActive()) { // only store measurements while active
            volumetricRateCalculator.addMeasurement(volume);
        }
    }

    void updatePressure(float pressure) { currentPressure = pressure; }

    void updateFlow(float flow) { currentFlow = flow; }

    void updateWaterPumped(float waterPumped) { this->waterPumped = waterPumped; }

    unsigned long getTotalDuration() const { return profile.getTotalDuration() * 1000L; }

    unsigned long getPhaseDuration() const { return static_cast<long>(currentPhase.duration) * 1000L; }

    // Ends a held first phase; no-op for every other process so callers need not check.
    void release() {
        if (holdPhase && phaseIndex == 0)
            releaseRequested = true;
    }

    // Reason the current phase is done, or PhaseExitReason::NONE if it should keep running.
    PhaseExitReason currentPhaseExitReason() {
        if (millis() - currentPhaseStarted > BREW_SAFETY_DURATION_MS) {
            return PhaseExitReason::SAFETY;
        }
        if (releaseRequested) {
            return PhaseExitReason::HOLD_RELEASED;
        }
        double volume = currentVolume;
        currentPredictedAddedVolume = 0.0;
        currentPredictedVolume = currentVolume;
        currentVolumetricRate = 0.0;
        if (volume > 0.0) {
            currentVolumetricRate = volumetricRateCalculator.getRate();
            currentPredictedAddedVolume = std::clamp(currentVolumetricRate * brewDelay, 0.0, 8.0);
            currentPredictedVolume = currentVolume + currentPredictedAddedVolume;
            volume = currentPredictedVolume;
        }
        currentPredictionWouldStop = false;
        for (const auto &phaseTarget : currentPhase.targets) {
            bool reached = false;
            switch (phaseTarget.type) {
            case TargetType::TARGET_TYPE_VOLUMETRIC:
                reached = target == ProcessTarget::VOLUMETRIC && phaseTarget.isReached(volume);
                if (reached) {
                    currentPredictionWouldStop = currentPredictedAddedVolume > 0.0 && !phaseTarget.isReached(currentVolume);
                }
                break;
            case TargetType::TARGET_TYPE_PRESSURE:
                reached = phaseTarget.isReached(currentPressure);
                break;
            case TargetType::TARGET_TYPE_FLOW:
                reached = phaseTarget.isReached(currentFlow);
                break;
            case TargetType::TARGET_TYPE_PUMPED:
                reached = phaseTarget.isReached(waterPumped);
                break;
            }
            if (reached) {
                break;
            }
        }
        float timeInPhase = static_cast<float>(millis() - currentPhaseStarted) / 1000.0f;
        return currentPhase.isFinished(target == ProcessTarget::VOLUMETRIC, volume, timeInPhase, currentFlow, currentPressure,
                                       waterPumped - phaseStartedPumped, profile.type, profile.dose);
    }

    bool isCurrentPhaseFinished() { return currentPhaseExitReason() != PhaseExitReason::NONE; }

    bool isUtility() const { return profile.utility; }

    double getBrewVolume() const { return profile.getTotalVolume(); }

    double getNewDelayTime() {
        double newDelay = brewDelay + volumetricRateCalculator.getOvershootAdjustMillis(getBrewVolume(), currentVolume);
        if (newDelay <= 0.0 || newDelay >= PREDICTIVE_TIME) {
            return -1;
        }
        return newDelay;
    }

    bool isRelayActive() override {
        if (!isActive()) {
            return false;
        }
        return currentPhase.valve;
    }

    bool isAltRelayActive() override { return false; }

    float getPumpValue() override {
        if (!isActive()) {
            return 0.0f;
        }
        return currentPhase.pumpIsSimple ? currentPhase.pumpSimple : 100.0f;
    }

    bool isAdvancedPump() const { return processPhase == ProcessPhase::RUNNING && !currentPhase.pumpIsSimple; }

    [[nodiscard]] PumpTarget getBasePumpTarget() const { return currentPhase.pumpAdvanced.target; }

    float getBasePumpPressure() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float startVal = phaseStartPressure;
        const float endVal = effectivePressure;
        const float a = transitionAlpha();
        return startVal + (endVal - startVal) * a;
    }

    float getBasePumpFlow() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float startVal = phaseStartFlow;
        const float endVal = effectiveFlow;
        const float a = transitionAlpha();
        return startVal + (endVal - startVal) * a;
    }

    [[nodiscard]] PumpTarget getPumpTarget() const {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        if (!isAdvancedPump()) {
            return currentPhase.pumpAdvanced.target;
        }
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        LiveLeasePumpMode outMode = baseMode;
        float outP = 0.0f;
        float outQ = 0.0f;
        liveLease.resolve(millis(), baseMode, getBasePumpPressure(), getBasePumpFlow(), outMode, outP, outQ);
        return (outMode == LiveLeasePumpMode::FLOW) ? PumpTarget::PUMP_TARGET_FLOW : PumpTarget::PUMP_TARGET_PRESSURE;
#else
        return currentPhase.pumpAdvanced.target;
#endif
    }

    float getPumpPressure() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float baseP = getBasePumpPressure();
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        const float baseQ = getBasePumpFlow();
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        LiveLeasePumpMode outMode = baseMode;
        float outP = baseP;
        float outQ = baseQ;
        liveLease.resolve(millis(), baseMode, baseP, baseQ, outMode, outP, outQ);
        return outP;
#else
        return baseP;
#endif
    }

    float getPumpFlow() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float baseQ = getBasePumpFlow();
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        const float baseP = getBasePumpPressure();
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        LiveLeasePumpMode outMode = baseMode;
        float outP = baseP;
        float outQ = baseQ;
        liveLease.resolve(millis(), baseMode, baseP, baseQ, outMode, outP, outQ);
        return outQ;
#else
        return baseQ;
#endif
    }

    float getPhaseStartPressure() const { return phaseStartPressure; }
    float getPhaseStartFlow() const { return phaseStartFlow; }
    float getEffectivePressure() const { return effectivePressure; }
    float getEffectiveFlow() const { return effectiveFlow; }
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    const LiveBrewLeaseDiagnostics &getLiveLeaseDiagnostics() const { return liveLease.diagnostics(); }

    bool isAdaptiveRLProfile() const { return profile.id == "espressorl_adaptive"; }

    bool applyLeasedLiveTarget(const LiveBrewLeaseCommand &cmd, uint32_t nowMs, bool forceShadowMode = false) {
        if (!isActive() || !isAdvancedPump()) {
            return false;
        }
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        const bool allowFullEnvelope = isAdaptiveRLProfile();
        const bool ok = liveLease.submit(cmd, baseMode, getBasePumpPressure(), getBasePumpFlow(), nowMs,
                                         forceShadowMode, allowFullEnvelope);
        if (ok && liveLease.isFullEnvelopeActive() && cmd.hasYieldStopTarget && std::isfinite(cmd.yieldStopTargetG) &&
            target == ProcessTarget::VOLUMETRIC) {
            setVolumetricStopTarget(liveLease.clampFullEnvelopeYieldStopG(cmd.yieldStopTargetG));
        }
        return ok;
    }

    void clearLiveControlLease() { liveLease.clear(); }
#endif

    float getTemperature() const {
        if (currentPhase.temperature > 0.0f) {
            return currentPhase.temperature;
        }
        return profile.temperature;
    }

    void progress() override {
        // Progress should be called around every 100ms, as defined in PROGRESS_INTERVAL, while the Process is active
        PhaseExitReason reason;
        while (isActive() && (reason = currentPhaseExitReason()) != PhaseExitReason::NONE) {
            previousPhaseFinished = millis();
            lastExitReason = reason; // record why this phase ended for the shot history transition
            releaseRequested = false;
            if (phaseIndex + 1 < profile.phases.size()) {
                phaseStartedPumped = waterPumped;
                phaseIndex++;
                Phase nextPhase = profile.phases.at(phaseIndex);
                phaseStartVolume = currentVolume;
                phaseStartPressure = nextPhase.transition.adaptive ? currentPressure : getBasePumpPressure();
                phaseStartFlow = nextPhase.transition.adaptive ? currentFlow : getBasePumpFlow();
                currentPhase = nextPhase;
                currentPhaseStarted = millis();
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
                // Keep full-envelope RL lease seamless across preview phase boundaries on [RL] Adaptive Espresso.
                if (!(isAdaptiveRLProfile() && liveLease.isFullEnvelopeActive())) {
                    liveLease.clear();
                }
#endif
                computeEffectiveTargetsForCurrentPhase();
            } else {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
                liveLease.clear();
#endif
                stopMeasuredVolume = currentVolume;
                stopPredictedAddedVolume = currentPredictedAddedVolume;
                stopPredictedVolume = currentPredictedVolume;
                stopVolumetricRate = currentVolumetricRate;
                stopPredictionApplied = currentPredictionWouldStop;
                processPhase = ProcessPhase::FINISHED;
                finished = millis();
            }
        }
    }

    bool isActive() override { return processPhase == ProcessPhase::RUNNING; }

    bool interrupt() {
        if (!isActive()) {
            return false;
        }
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        liveLease.clear();
#endif
        processPhase = ProcessPhase::INTERRUPTED;
        finished = millis();
        return true;
    }

    void applyLiveTargetUpdate(const LiveBrewTargetUpdate &update) {
        if (!isActive()) {
            return;
        }

        if (update.stopRequested) {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
            liveLease.clear();
#endif
            manuallyFinished = true; // Explicit live-control finish, not an interruption.
            processPhase = ProcessPhase::FINISHED;
            finished = millis();
            return;
        }

        if (update.hasValvePosition) {
            currentPhase.valve = update.valvePosition >= 0.5f ? 1 : 0;
        }
        if (update.hasTemperatureTarget) {
            currentPhase.temperature = update.temperatureTargetC;
        }

        if (update.hasPressureTarget) {
            currentPhase.pumpIsSimple = false;
            currentPhase.pumpAdvanced.target = PumpTarget::PUMP_TARGET_PRESSURE;
            currentPhase.pumpAdvanced.pressure = update.pressureTargetBar;
            currentPhase.pumpAdvanced.flow = 0.0f;
            phaseStartPressure = currentPressure;
            phaseStartFlow = currentFlow;
            computeEffectiveTargetsForCurrentPhase();
        } else if (update.hasFlowTarget) {
            currentPhase.pumpIsSimple = false;
            currentPhase.pumpAdvanced.target = PumpTarget::PUMP_TARGET_FLOW;
            currentPhase.pumpAdvanced.pressure = 0.0f;
            currentPhase.pumpAdvanced.flow = update.flowTargetMlS;
            phaseStartPressure = currentPressure;
            phaseStartFlow = currentFlow;
            computeEffectiveTargetsForCurrentPhase();
        } else if (update.hasPumpDuty) {
            currentPhase.pumpIsSimple = true;
            currentPhase.pumpSimple = static_cast<int>(std::clamp(std::round(update.pumpDuty * 100.0f), 0.0f, 100.0f));
            computeEffectiveTargetsForCurrentPhase();
        }

        if (update.hasYieldStopTarget) {
            setVolumetricStopTarget(update.yieldStopTargetG);
        }
    }

    bool isComplete() override {
        if (target == ProcessTarget::TIME || processPhase == ProcessPhase::INTERRUPTED) {
            return !isActive();
        }
        return processPhase == ProcessPhase::FINISHED && millis() - finished > PREDICTIVE_TIME;
    }

    int getType() override { return MODE_BREW; }

  private:
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    mutable LiveBrewLease liveLease;
#endif
    float phaseStartPressure = 0.0f;
    float phaseStartFlow = 0.0f;

    float effectivePressure = 0.0f;
    float effectiveFlow = 0.0f;

    void setVolumetricStopTarget(float targetG) {
        for (auto &target : currentPhase.targets) {
            if (target.type == TargetType::TARGET_TYPE_VOLUMETRIC) {
                target.operator_ = TargetOperator::GTE;
                target.value = targetG;
                return;
            }
        }
        currentPhase.targets.push_back(Target{
            .type = TargetType::TARGET_TYPE_VOLUMETRIC,
            .operator_ = TargetOperator::GTE,
            .value = targetG,
        });
    }

    static float easeLinear(float t) { return t; }
    static float easeIn(float t) { return t * t; }
    static float easeOut(float t) { return 1.0f - (1.0f - t) * (1.0f - t); }
    static float easeInOut(float t) { return (t < 0.5f) ? 2.0f * t * t : 1.0f - 2.0f * (1.0f - t) * (1.0f - t); }

    float applyEasing(float t, TransitionType type) const {
        if (t <= 0.0f)
            return 0.0f;
        if (t >= 1.0f)
            return 1.0f;
        switch (type) {
        case TransitionType::LINEAR:
            return easeLinear(t);
        case TransitionType::EASE_IN:
            return easeIn(t);
        case TransitionType::EASE_OUT:
            return easeOut(t);
        case TransitionType::EASE_IN_OUT:
            return easeInOut(t);
        case TransitionType::INSTANT:
        default:
            return 1.0f;
        }
    }

    void computeEffectiveTargetsForCurrentPhase() {
        if (currentPhase.pumpIsSimple) {
            effectivePressure = 0.0f;
            effectiveFlow = 0.0f;
            return;
        }

        // If the profile requests -1, use the *measured* value at the moment the phase starts.
        effectivePressure =
            (currentPhase.pumpAdvanced.pressure == -1.0f) ? phaseStartPressure : currentPhase.pumpAdvanced.pressure;
        effectiveFlow = (currentPhase.pumpAdvanced.flow == -1.0f) ? phaseStartFlow : currentPhase.pumpAdvanced.flow;
        if (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_FLOW) {
            phaseStartPressure = effectivePressure;
        } else {
            phaseStartFlow = effectiveFlow;
        }
    }

    float transitionAlpha(float startValue, float endValue) const {
        float t = startValue / endValue;
        return applyEasing(t, currentPhase.transition.type);
    }

    float transitionAlphaByTime() const {
        float dur_s = currentPhase.transition.duration;
        if (dur_s <= 0.0f) {
            dur_s = currentPhase.duration; // If the transition has no duration, use the phase duration
        }
        if (dur_s <= 0.0f) {
            return 1.0f;
        }
        const unsigned long elapsedMs = millis() - currentPhaseStarted;
        return transitionAlpha(elapsedMs, dur_s * 1000.0f);
    }

    float transitionAlpha() const {
        if (currentPhase.transition.type == TransitionType::INSTANT) {
            return 1.0f;
        }
        float endValue = 0.0f;
        float startValue = 0.0f;
        if (currentPhase.transition.target == TransitionTarget::VOLUMETRIC && target == ProcessTarget::VOLUMETRIC) {
            endValue = currentPhase.transition.duration;
            if (endValue <= 0.0f && currentPhase.hasVolumetricTarget()) {
                endValue = currentPhase.getVolumetricTarget().value - phaseStartVolume;
            }
            startValue = max(0.0, currentVolume - phaseStartVolume);
        }
        if (currentPhase.transition.target == TransitionTarget::PUMPED) {
            endValue = currentPhase.transition.duration;
            if (endValue <= 0.0f && currentPhase.hasPumpedTarget()) {
                endValue = currentPhase.getPumpedTarget().value;
            }
            startValue = waterPumped - phaseStartedPumped;
        }
        if (endValue > 0.0f) {
            return transitionAlpha(startValue, endValue);
        }
        return transitionAlphaByTime();
    }
};

#endif // BREWPROCESS_H
