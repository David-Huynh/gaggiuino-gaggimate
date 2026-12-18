#ifndef BREWPROCESS_H
#define BREWPROCESS_H

#include <algorithm>
#include <cmath>
#include <display/core/LiveBrewLease.h>
#include <display/core/LiveBrewTargetUpdate.h>
#include <display/core/PumpedWaterTracker.h>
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
    PumpedWaterTracker pumpedTracker{0.0f};
    VolumetricRateCalculator volumetricRateCalculator{BREW_PREDICTIVE_RATE_WINDOW_MS};
    double currentPredictedAddedVolume = 0.0;
    double currentPredictedVolume = 0.0;
    double currentVolumetricRate = 0.0;
    bool currentPredictionWouldStop = false;
    double stopMeasuredVolume = 0.0;
    double stopPredictedAddedVolume = 0.0;
    double stopPredictedVolume = 0.0;
    double stopVolumetricRate = 0.0;
    bool stopPredictionApplied = false;

    explicit BrewProcess(Profile profile, ProcessTarget target, double brewDelay = 0.0, float initialWaterPumped = 0.0f)
        : profile(profile), target(target), brewDelay(brewDelay), pumpedTracker(initialWaterPumped) {
        currentPhase = profile.phases.at(phaseIndex);
        basePhaseTargets = currentPhase.targets;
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

    void updateWaterPumped(float sensorWaterPumped) {
        pumpedTracker.update(sensorWaterPumped);
        waterPumped = pumpedTracker.totalPumped();
    }

    float getPhasePumped() const { return pumpedTracker.phasePumped(); }
    float getTotalPumped() const { return pumpedTracker.totalPumped(); }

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
                reached = phaseTarget.isReached(pumpedTracker.phasePumped());
                break;
            }
            if (reached) {
                break;
            }
        }
        float timeInPhase = static_cast<float>(millis() - currentPhaseStarted) / 1000.0f;
        return currentPhase.isFinished(target == ProcessTarget::VOLUMETRIC, volume, timeInPhase, currentFlow, currentPressure,
                                       pumpedTracker.phasePumped(), profile.type, profile.dose);
    }

    bool isCurrentPhaseFinished() { return currentPhaseExitReason() != PhaseExitReason::NONE; }

    bool isUtility() const { return profile.utility; }

    double getBrewVolume() const {
        if (isAdaptiveRLProfile() && target == ProcessTarget::VOLUMETRIC) {
            if (processPhase == ProcessPhase::RUNNING) {
                float leasedY = 0.0f;
                if (liveLease.peekYieldStop(millis(), leasedY)) {
                    return static_cast<double>(leasedY);
                }
            } else if (hasFinishedTargetVolume) {
                return finishedTargetVolume;
            }
        }
        return profile.getTotalVolume();
    }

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
    }

    float getPumpPressure() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float baseP = getBasePumpPressure();
        const float baseQ = getBasePumpFlow();
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        LiveLeasePumpMode outMode = baseMode;
        float outP = baseP;
        float outQ = baseQ;
        liveLease.resolve(millis(), baseMode, baseP, baseQ, outMode, outP, outQ);
        return outP;
    }

    float getPumpFlow() const {
        if (!isAdvancedPump())
            return 0.0f;
        const float baseQ = getBasePumpFlow();
        const float baseP = getBasePumpPressure();
        const LiveLeasePumpMode baseMode = (currentPhase.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE)
                                               ? LiveLeasePumpMode::PRESSURE
                                               : LiveLeasePumpMode::FLOW;
        LiveLeasePumpMode outMode = baseMode;
        float outP = baseP;
        float outQ = baseQ;
        liveLease.resolve(millis(), baseMode, baseP, baseQ, outMode, outP, outQ);
        return outQ;
    }

    float getPhaseStartPressure() const { return phaseStartPressure; }
    float getPhaseStartFlow() const { return phaseStartFlow; }
    float getEffectivePressure() const { return effectivePressure; }
    float getEffectiveFlow() const { return effectiveFlow; }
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
        syncLeasedVolumetricTarget(nowMs);
        return ok;
    }

    void clearLiveControlLease() {
        liveLease.clear();
        restoreBasePhaseTargetsIfOverridden();
    }

    float getTemperature() const {
        if (currentPhase.temperature > 0.0f) {
            return currentPhase.temperature;
        }
        return profile.temperature;
    }

    void progress() override {
        // Progress should be called around every 100ms, as defined in PROGRESS_INTERVAL, while the Process is active
        syncLeasedVolumetricTarget(millis());
        PhaseExitReason reason;
        while (isActive() && (reason = currentPhaseExitReason()) != PhaseExitReason::NONE) {
            const uint32_t stepNowMs = millis();
            previousPhaseFinished = stepNowMs;
            lastExitReason = reason; // record why this phase ended for the shot history transition
            releaseRequested = false;
            if (phaseIndex + 1 < profile.phases.size()) {
                pumpedTracker.onPhaseChange();
                phaseStartedPumped = pumpedTracker.totalPumped();
                phaseIndex++;
                Phase nextPhase = profile.phases.at(phaseIndex);
                phaseStartVolume = currentVolume;
                phaseStartPressure = nextPhase.transition.adaptive ? currentPressure : getBasePumpPressure();
                phaseStartFlow = nextPhase.transition.adaptive ? currentFlow : getBasePumpFlow();
                currentPhase = nextPhase;
                basePhaseTargets = currentPhase.targets;
                leasedVolumetricOverrideActive = false;
                currentPhaseStarted = stepNowMs;
                // Keep full-envelope RL lease (and its leased yield stop) seamless across preview phase boundaries
                // on [RL] Adaptive Espresso so stale fallback targets on Extract/Tail never cut off an extended shot.
                if (!(isAdaptiveRLProfile() && liveLease.isFullEnvelopeUnexpired(stepNowMs))) {
                    liveLease.clear();
                } else {
                    syncLeasedVolumetricTarget(stepNowMs);
                }
                computeEffectiveTargetsForCurrentPhase();
            } else {
                float leasedY = 0.0f;
                if (isAdaptiveRLProfile() && target == ProcessTarget::VOLUMETRIC &&
                    liveLease.resolveYieldStop(stepNowMs, leasedY)) {
                    hasFinishedTargetVolume = true;
                    finishedTargetVolume = static_cast<double>(leasedY);
                }
                liveLease.clear();
                leasedVolumetricOverrideActive = false;
                stopMeasuredVolume = currentVolume;
                stopPredictedAddedVolume = currentPredictedAddedVolume;
                stopPredictedVolume = currentPredictedVolume;
                stopVolumetricRate = currentVolumetricRate;
                stopPredictionApplied = currentPredictionWouldStop;
                processPhase = ProcessPhase::FINISHED;
                finished = stepNowMs;
            }
        }
    }

    bool isActive() override { return processPhase == ProcessPhase::RUNNING; }

    bool interrupt() {
        if (!isActive()) {
            return false;
        }
        clearLiveControlLease();
        processPhase = ProcessPhase::INTERRUPTED;
        finished = millis();
        return true;
    }

    void applyLiveTargetUpdate(const LiveBrewTargetUpdate &update) {
        if (!isActive()) {
            return;
        }

        if (update.stopRequested) {
            liveLease.clear();
            leasedVolumetricOverrideActive = false;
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
            basePhaseTargets = currentPhase.targets;
            leasedVolumetricOverrideActive = false;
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
    mutable LiveBrewLease liveLease;
    float phaseStartPressure = 0.0f;
    float phaseStartFlow = 0.0f;

    float effectivePressure = 0.0f;
    float effectiveFlow = 0.0f;
    std::vector<Target> basePhaseTargets;
    bool leasedVolumetricOverrideActive = false;
    bool hasFinishedTargetVolume = false;
    double finishedTargetVolume = 0.0;

    void restoreBasePhaseTargetsIfOverridden() {
        if (leasedVolumetricOverrideActive) {
            currentPhase.targets = basePhaseTargets;
            leasedVolumetricOverrideActive = false;
        }
    }

    void syncLeasedVolumetricTarget(uint32_t nowMs) {
        if (!isActive() || !isAdaptiveRLProfile() || target != ProcessTarget::VOLUMETRIC) {
            return;
        }
        float leasedY = 0.0f;
        if (liveLease.resolveYieldStop(nowMs, leasedY)) {
            setVolumetricStopTarget(leasedY);
            leasedVolumetricOverrideActive = true;
        } else {
            restoreBasePhaseTargetsIfOverridden();
        }
    }

    void setVolumetricStopTarget(float targetG) {
        replaceVolumetricOrRatioTargets(currentPhase.targets, TargetType::TARGET_TYPE_VOLUMETRIC,
                                        TargetType::TARGET_TYPE_RATIO, TargetOperator::GTE, targetG);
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
            startValue = pumpedTracker.phasePumped();
        }
        if (endValue > 0.0f) {
            return transitionAlpha(startValue, endValue);
        }
        return transitionAlphaByTime();
    }
};

#endif // BREWPROCESS_H
