#ifndef ESPRESSORL_CORE_UNIFIED_STACKELBERG_CONTROLLER_H
#define ESPRESSORL_CORE_UNIFIED_STACKELBERG_CONTROLLER_H

#include "CpboHydraulicPrior.h"
#include "EmbeddedCpbo.h"
#include "FollowerValueSurface.h"
#include "NeubayActorRuntime.h"
#include "PuckHydraulicsKalman.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace EspressoRL {

constexpr std::size_t UNIFIED_MAX_OBSERVATIONS = 64u;
constexpr std::size_t UNIFIED_MAX_REQUESTED_INTENTS = 16u;

/// Explicit user operating mode for the Unified Stackelberg Controller.
/// - ProfileLocked (0): pins live intent `u` to the equipped profile and dials `(grind, dose)`.
/// - FullAdaptive (1): jointly optimizes `(grind, dose)` and live `u = (ratio, max_P)` with
///   strict single-axis switching-cost hysteresis and zero hard Stage 1 / Stage 2 gate.
enum class UnifiedControlMode : std::uint8_t {
    ProfileLocked = 0,
    FullAdaptive = 1,
};

inline UnifiedControlMode sanitizeUnifiedControlMode(std::uint8_t rawMode) {
    return (rawMode == static_cast<std::uint8_t>(UnifiedControlMode::FullAdaptive))
               ? UnifiedControlMode::FullAdaptive
               : UnifiedControlMode::ProfileLocked;
}

inline const char *unifiedControlModeKey(UnifiedControlMode mode) {
    return (mode == UnifiedControlMode::FullAdaptive) ? "full_adaptive" : "profile_locked";
}

inline bool parseUnifiedControlModeKey(const char *key, UnifiedControlMode &outMode) {
    if (key == nullptr) {
        return false;
    }
    const std::string s(key);
    if (s == "profile_locked" || s == "locked" || s == "0") {
        outMode = UnifiedControlMode::ProfileLocked;
        return true;
    }
    if (s == "full_adaptive" || s == "adaptive" || s == "unified" || s == "1") {
        outMode = UnifiedControlMode::FullAdaptive;
        return true;
    }
    return false;
}

/// Strict single-axis decision made for the next shot (zero multi-axis confounding).
enum class UnifiedDecisionAxis : std::uint8_t {
    HardwareGrindDose = 0,
    ProfileIntent = 1,
};

inline const char *unifiedDecisionAxisKey(UnifiedDecisionAxis axis) {
    return (axis == UnifiedDecisionAxis::ProfileIntent) ? "profile_intent" : "hardware_grind_dose";
}

/// Canonical 2D live-profile intent `(targetRatio, maxPressureBar)` + derived pump/temp metadata.
struct UnifiedIntentPoint {
    double targetRatio = 2.0;
    double maxPressureBar = 9.0;
    double flowModeBias = 0.45;
    double temperatureC = 92.5;

    bool isValid() const;
};

/// Physically safe live-profile intent box conditioned on current puck permeability `log(G_0)`.
struct UnifiedFeasibilityBounds {
    double ratioMin = 1.45;
    double ratioMax = 3.70;
    double maxPressureMinBar = 2.50;
    double maxPressureMaxBar = 10.20;
    bool allowFlowMode = true;
};

/// Compute Darcy-Forchheimer feasibility bounds for fixed puck permeability `log(G_0)`.
/// Matches Python `compute_g0_feasible_intent_bounds` bit-for-bit.
UnifiedFeasibilityBounds computeG0FeasibleIntentBounds(double logG0, double doseG = 18.0,
                                                       double minDarcyFlowGS = 0.75);

/// Translate 2D `(targetRatio, maxPressureBar)` into a SOUP-capable `BrewStylePrior` + yield hint.
/// Automatically engages `StylePumpMode::Flow` when `maxPressureBar <= flowModePressureThresholdBar`,
/// while strictly honoring an explicit user `pumpModeOverride` (`Pressure` or `Flow`).
BrewStylePrior unifiedIntentToStylePrior(const UnifiedIntentPoint &intent, double doseG, double &outTargetYieldHintG,
                                         double flowModePressureThresholdBar = 4.2, double soupTemperatureC = 89.0,
                                         StylePumpMode pumpModeOverride = StylePumpMode::Adaptive,
                                         bool allowFlowMode = true);

/// Convert an equipped `BrewStylePrior` into its canonical clamped `UnifiedIntentPoint`.
UnifiedIntentPoint stylePriorToUnifiedIntent(const BrewStylePrior &stylePrior, double ratioMin = 1.45,
                                             double ratioMax = 3.70, double pressureMinBar = 2.50,
                                             double pressureMaxBar = 10.20);

/// Actual realized shot telemetry assimilated by `runUnifiedStackelbergStep` (zero-trust).
struct UnifiedShotObservation {
    double timestampS = 0.0;
    double actualGrindStep = 0.0;
    double actualDoseG = 18.0;
    bool hasObservedLogG0 = false;
    double observedLogG0 = PUCK_LOG_G0_DEFAULT;
    double realizedRatio = 2.0;
    double realizedPeakPressureBar = 9.0;
    double realizedFlowModeFrac = 0.0;
    double flowCapSaturatedFrac = 0.0;
    double shotTimeS = 28.0;
    bool timedOut = false;
    bool abortedOrIgnored = false;
    double temperatureC = 92.5;
    bool hasAppliedTargetRatio = false;
    double appliedTargetRatio = 2.0;
    bool hasAppliedMaxPressureBar = false;
    double appliedMaxPressureBar = 9.0;
};

/// One pairwise preference comparison referencing indices in the observation array.
struct UnifiedComparison {
    std::size_t newIdx = 0u;
    std::size_t anchorIdx = 0u;
    PreferenceLabel label = PreferenceLabel::TIE;
    double weight = 1.0;
};

/// Compact stateful hysteresis & novelty memory persisted across shots/reboots.
struct UnifiedReplayMemory {
    bool lastHwMoveLost = false;
    bool pendingPostUnlockIntentProbe = false;
    std::int8_t pendingUnlockDirection = 0; // -1 = coarsen (low-P), 0 = none, +1 = fine_up (high-P)
    int postUnlockEuboRemaining = 0;
    int shotsSinceIncumbentChange = 0;
    std::vector<std::array<double, 2>> requestedIntentsAtCurHw; // [ratio, maxP] physical pairs
};

/// Configuration & hard hardware safety bounds mirroring Python `UnifiedStackelbergConfig`.
struct UnifiedStackelbergConfig {
    UnifiedControlMode mode = UnifiedControlMode::FullAdaptive;
    // Hardware safety bounds & discretization
    double grindMin = -25.0;
    double grindMax = 25.0;
    double grindResolution = 0.5;
    double doseMinG = 16.0;
    double doseMaxG = 20.0;
    double doseResolutionG = 0.1;
    bool higherIsCoarser = true;
    double maxGrindStepUncalibrated = 4.0;
    double maxGrindStepCalibrated = 8.0;
    double maxDoseStepG = 0.8;
    bool allowDoseOptimization = true;
    // Profile intent safety bounds
    double ratioMin = 1.45;
    double ratioMax = 3.70;
    double pressureMinBar = 2.50;
    double pressureMaxBar = 10.20;
    double yieldMinG = 15.0;
    double yieldMaxG = 85.0;
    double yieldCorridorHalfWidth = 0.12;
    double flowModePressureThresholdBar = 4.2;
    double defaultTemperatureC = 92.5;
    double soupTemperatureC = 89.0;
    StylePumpMode controlModeOverride = StylePumpMode::Adaptive;
    // Switching-cost hysteresis & G0-wall corridor unlock
    double switchingCostHw = 0.18;
    double nonImprovingHwCooldownMult = 1.35;
    double maxAllowedTimeoutProb = 0.30;
    double timeoutPenaltyWeight = 0.65;
    double durationPenaltyWeight = 0.20;
    double durationSoftCapS = 40.0;
    double populationStylePriorWeight = 0.0;
    double darcyFlatnessMaxWeight = 0.30;
    double corridorUnlockMinToDrop = 0.14;
    double corridorUnlockMinPDropBar = 0.50;
    double corridorUnlockMinRIntentGain = 0.015;
    // Intent exploration -> Trust-Region / Incumbent Lock-In schedule
    int euboExploreShots = 5;
    int postUnlockEuboShots = 2;
    int exploitLockAfterNonImprove = 2;
    double trInitRadius = 0.38;
    double trDecay = 0.72;
    double trMinRadius = 0.12;
    double minShot2NormDist = 0.36;
    double maxShot2NormDist = 0.68;
    // Additive Laplace Preference GP hyperparameters
    double hwLengthscaleLogG = 0.75;
    double hwLengthscaleDose = 1.35;
    double hwSignalVar = 0.45;
    double intentLengthscaleRatio = 0.38;
    double intentLengthscalePressure = 0.38;
    double intentSignalVar = 0.90;
    double gpNoiseSigma = 0.20;
    double gpJndGamma = 0.04;
    int laplaceMaxIters = 22;
    // Deterministic candidate grid sizes
    std::size_t hwGridGrindCount = 25u;
    std::size_t hwGridDoseCount = 5u;
    std::size_t intentGridRatioCount = 13u;
    std::size_t intentGridPressureCount = 13u;

    bool isValid() const;
};

/// Single-axis proposal emitted by `runUnifiedStackelbergStep` for the next shot.
struct UnifiedStackelbergProposal {
    bool valid = false;
    bool cancelled = false;
    UnifiedDecisionAxis axis = UnifiedDecisionAxis::ProfileIntent;
    UnifiedControlMode mode = UnifiedControlMode::FullAdaptive;
    double grindStep = 0.0;
    double grindDeltaSteps = 0.0;
    double doseG = 18.0;
    double doseDeltaG = 0.0;
    UnifiedIntentPoint intent{};
    BrewStylePrior stylePrior = BrewStylePrior::openAdaptive();
    double targetYieldHintG = 36.0;
    double yieldCorridorMinMult = 0.88;
    double yieldCorridorMaxMult = 1.12;
    double predictedLogG0 = PUCK_LOG_G0_DEFAULT;
    double predictedLogG0Std = KALMAN_DEFAULT_THETA0_STD;
    double predictedTimeoutProb = 0.0;
    double expectedHwGain = 0.0;
    double switchingCost = 0.18;
    bool triggeredCorridorUnlock = false;
    bool unlockWantFineUp = false;
    const char *acquisitionRegime = "invalid";
    const char *reason = "invalid";
    bool safetyClamped = false;
    bool usedFollowerValue = false;
    bool slopeCalibrated = false;
    double kalmanTheta0 = PUCK_LOG_G0_DEFAULT;
    double kalmanBetaG = KALMAN_DEFAULT_BETA_G_MEAN;
    std::size_t validObservationCount = 0u;
    std::size_t ignoredObservationCount = 0u;
    std::size_t prepOutlierCount = 0u;
};

/// Pure-STL C++17 Unified Switching-Cost Block-Coordinate Stackelberg step.
/// Deterministic, zero-RNG, bit-exact reference matching Python `UnifiedStackelbergController`:
///   - Zero-trust filters out any `abortedOrIgnored` observations and comparisons touching them.
///   - Assimilates chronological permeability observations into `PuckHydraulicsKalmanFilter`.
///   - Fits exact additive Newton-Laplace preference GP `K_hw + K_intent` over realized telemetry.
///   - Evaluates `max(direct_hw_gain, corridor_unlock_gain)` against switching cost `c_hw` and
///     emits a strictly single-axis, safety-clamped proposal (`HardwareGrindDose` OR `ProfileIntent`).
bool runUnifiedStackelbergStep(const UnifiedShotObservation *observations, std::size_t observationCount,
                               const UnifiedComparison *comparisons, std::size_t comparisonCount, bool hasIncumbentIdx,
                               std::size_t incumbentIdx, const UnifiedReplayMemory &memory,
                               const UnifiedStackelbergConfig &config, double initialGrindStep, double initialDoseG,
                               const BrewStylePrior *equippedStylePrior, const FollowerValueSurface *followerValue,
                               const GrinderHydraulicsPrior &grinderPrior, const KalmanHydraulicsConfig &kalmanConfig,
                               bool hasQueryTimestamp, double queryTimestampS, UnifiedStackelbergProposal &outProposal,
                               YieldCallback onYield = nullptr, void *yieldCtx = nullptr);

/// Update `UnifiedReplayMemory` after a new valid shot completes following `lastProposal`
/// (call once per non-aborted shot, mirroring Python `UnifiedStackelbergController.record_shot`).
void updateUnifiedMemoryOnShot(UnifiedReplayMemory &memory, const UnifiedStackelbergProposal *lastProposal,
                               const UnifiedStackelbergConfig &config, bool isFirstValidShot);

/// Update `UnifiedReplayMemory` after a human preference comparison arrives on the latest shot
/// (mirroring Python `UnifiedStackelbergController.record_comparison`).
void updateUnifiedMemoryOnComparison(UnifiedReplayMemory &memory, const UnifiedStackelbergProposal *lastProposal,
                                     PreferenceLabel label, bool newShotIsLatest, bool anchorIsIncumbent);

/// Infer a shot's effective control intent via zero-trust follow-through verification.
/// Matches Python `UnifiedStackelbergController.verified_intent_for_observation` bit-for-bit.
UnifiedIntentPoint verifiedUnifiedIntentForObservation(const UnifiedShotObservation &obs,
                                                       const UnifiedStackelbergConfig &config);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_UNIFIED_STACKELBERG_CONTROLLER_H
