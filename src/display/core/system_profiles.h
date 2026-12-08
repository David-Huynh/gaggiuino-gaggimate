#pragma once
#ifndef SYSTEM_PROFILES_H
#define SYSTEM_PROFILES_H
#include <display/models/profile.h>

// Seeds for the system profiles; only written when missing, so user edits are kept.

inline Phase systemPhase(const char *name, PhaseType type, int valve, float duration, int pump, float pumpedTarget = 0.0f) {
    Phase phase{};
    phase.name = name;
    phase.phase = type;
    phase.valve = valve;
    phase.duration = duration;
    phase.pumpIsSimple = true;
    phase.pumpSimple = pump;
    phase.transition.type = TransitionType::INSTANT;
    if (pumpedTarget > 0.0f)
        phase.targets.push_back(Target{TargetType::TARGET_TYPE_PUMPED, TargetOperator::GTE, pumpedTarget});
    return phase;
}

inline Profile makeBackflushProfile(const char *id) {
    Profile profile{};
    profile.id = id;
    profile.label = "[Utility] Backflush";
    profile.type = "standard";
    profile.utility = true;
    profile.temperature = 93;
    for (int i = 0; i < 5; i++) {
        profile.phases.push_back(systemPhase("Pressurize", PhaseType::PHASE_TYPE_BREW, 1, 10.0f, 100));
        if (i < 4)
            profile.phases.push_back(systemPhase("Depressurize", PhaseType::PHASE_TYPE_BREW, 0, 10.0f, 0));
    }
    return profile;
}

// Wait phases stay below the 300 s brew safety limit; three of them make up the 10 minute soak.
inline Profile makeDescalingProfile(const char *id) {
    Profile profile{};
    profile.id = id;
    profile.label = "[Utility] Descale";
    profile.type = "pro";
    profile.utility = true;
    profile.temperature = 0;
    profile.phases.push_back(systemPhase("300ml Steam Flush", PhaseType::PHASE_TYPE_BREW, 0, 40.0f, 100, 300.0f));
    profile.phases.push_back(systemPhase("Wait 1 of 3", PhaseType::PHASE_TYPE_PREINFUSION, 0, 200.0f, 0));
    profile.phases.push_back(systemPhase("Wait 2 of 3", PhaseType::PHASE_TYPE_PREINFUSION, 0, 200.0f, 0));
    profile.phases.push_back(systemPhase("Wait 3 of 3", PhaseType::PHASE_TYPE_PREINFUSION, 0, 200.0f, 0));
    profile.phases.push_back(systemPhase("300ml Steam Flush", PhaseType::PHASE_TYPE_BREW, 0, 40.0f, 100, 300.0f));
    profile.phases.push_back(systemPhase("Rinse and Refill", PhaseType::PHASE_TYPE_PREINFUSION, 0, 120.0f, 0));
    profile.phases.push_back(systemPhase("1lt Flush", PhaseType::PHASE_TYPE_BREW, 0, 120.0f, 100, 1000.0f));
    return profile;
}

inline Phase adaptiveAdvancedPhase(const char *name, PhaseType type, float duration, PumpTarget pumpTarget,
                                   float pressureBar, float flowMlS, TransitionType transType, float transDurS,
                                   float stopWeightG = 0.0f) {
    Phase phase{};
    phase.name = name;
    phase.phase = type;
    phase.valve = 1;
    phase.duration = duration;
    phase.pumpIsSimple = false;
    phase.pumpAdvanced.target = pumpTarget;
    phase.pumpAdvanced.pressure = pressureBar;
    phase.pumpAdvanced.flow = flowMlS;
    phase.transition.type = transType;
    phase.transition.duration = transDurS;
    phase.transition.adaptive = true;
    if (stopWeightG > 0.0f) {
        phase.targets.push_back(Target{TargetType::TARGET_TYPE_VOLUMETRIC, TargetOperator::GTE, stopWeightG});
    }
    return phase;
}

// Dedicated EspressoRL adaptive profile: utility=false so it brews as a real espresso profile.
// Its immutable id ("espressorl_adaptive") never changes when post-shot preview/fallback curves refresh.
inline Profile makeAdaptiveEspressoProfile(const char *id) {
    Profile profile{};
    profile.id = id;
    profile.label = "[RL] Adaptive Espresso";
    profile.description = "Predicted / Fallback Curve - Live RL adapts in real time";
    profile.type = "pro";
    profile.utility = false;
    profile.temperature = 93;
    profile.dose = 18.0f;
    profile.phases.push_back(adaptiveAdvancedPhase("Pre-Wet", PhaseType::PHASE_TYPE_PREINFUSION, 5.0f,
                                                   PumpTarget::PUMP_TARGET_PRESSURE, 2.5f, 4.0f,
                                                   TransitionType::EASE_IN_OUT, 2.0f));
    profile.phases.push_back(adaptiveAdvancedPhase("Ramp", PhaseType::PHASE_TYPE_BREW, 5.0f,
                                                   PumpTarget::PUMP_TARGET_PRESSURE, 6.5f, 5.0f,
                                                   TransitionType::LINEAR, 4.0f));
    profile.phases.push_back(adaptiveAdvancedPhase("Extract", PhaseType::PHASE_TYPE_BREW, 25.0f,
                                                   PumpTarget::PUMP_TARGET_PRESSURE, 5.0f, 5.0f,
                                                   TransitionType::LINEAR, 25.0f, 36.0f));
    profile.phases.push_back(adaptiveAdvancedPhase("Tail", PhaseType::PHASE_TYPE_BREW, 25.0f,
                                                   PumpTarget::PUMP_TARGET_PRESSURE, 4.0f, 5.0f,
                                                   TransitionType::LINEAR, 20.0f, 36.0f));
    return profile;
}

#endif // SYSTEM_PROFILES_H
