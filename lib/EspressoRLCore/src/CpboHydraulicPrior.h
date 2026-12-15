#ifndef ESPRESSORL_CORE_CPBO_HYDRAULIC_PRIOR_H
#define ESPRESSORL_CORE_CPBO_HYDRAULIC_PRIOR_H

#include "NeubayActorRuntime.h"

#include <cstddef>
#include <vector>

namespace EspressoRL {

constexpr double UNIVERSAL_HYDRAULIC_SLOPE_PER_UM = 0.014; // empirical matched-pressure d(log G) / d(um coarser)
constexpr double DEFAULT_MONOTONIC_GRINDER_SLOPE = 0.08;   // d(log G) / d(coarser_step)
constexpr double DEFAULT_MIN_GRINDER_SLOPE = 0.003;        // supports 1 um dials (Zerno Z1, Ditting)
constexpr double DEFAULT_MAX_GRINDER_SLOPE = 4.00;         // supports 0-10 dials (Lagom P64/P100/01, EG-1)
constexpr double DEFAULT_DOSE_CONDUCTANCE_SLOPE = 0.08;    // d(log G) / d(-dose_g)
constexpr double DEFAULT_OBS_NOISE_LOG_G = 0.18;
constexpr double DEFAULT_PRIOR_SLOPE_STD = 0.06;
constexpr double DEFAULT_HYDRAULIC_PRIOR_WEIGHT = 0.85;
constexpr double DEFAULT_COMPARISON_DECAY_SCALE = 2.0;

/// Convert optional `micronsPerStep` (<= 0 or non-finite means blank/uncalibrated) to prior d(log G)/d(coarser_step).
double priorSlopeFromMicrons(double micronsPerStep, double defaultSlope = DEFAULT_MONOTONIC_GRINDER_SLOPE,
                             double minSlope = DEFAULT_MIN_GRINDER_SLOPE,
                             double maxSlope = DEFAULT_MAX_GRINDER_SLOPE);

struct HydraulicPriorConfig {
    bool enabled = true;
    double priorWeight = DEFAULT_HYDRAULIC_PRIOR_WEIGHT;
    double comparisonDecayScale = DEFAULT_COMPARISON_DECAY_SCALE;
    double defaultGrinderSlope = DEFAULT_MONOTONIC_GRINDER_SLOPE;
    double priorSlopeStd = DEFAULT_PRIOR_SLOPE_STD;
    double minGrinderSlope = DEFAULT_MIN_GRINDER_SLOPE;
    double maxGrinderSlope = DEFAULT_MAX_GRINDER_SLOPE;
    double doseConductanceSlope = DEFAULT_DOSE_CONDUCTANCE_SLOPE;
    double observationNoiseStd = DEFAULT_OBS_NOISE_LOG_G;
    double maxAbsLogPrior = 12.0;
};

struct PerShotStepCapConfig {
    bool enabled = true;
    double maxGrindStepPerShot = 4.0;          // blind Shot 1->2 cap in grind steps
    double maxDoseStepPerShotG = 1.0;          // blind Shot 1->2 cap in grams
    double calibratedStepExpansionMult = 2.0;  // controlled expansion once >= 2 distinct grinds observed
};

struct ProfileHydraulicTarget {
    double targetConductance = 0.70;
    double logConductanceTarget = -0.35667494;
    double logConductanceSigma = 0.35;
    bool isInformative = false;
    const char *reason = "uninformative";
};

/// Compute canonical Darcy puck conductance `G = Q / sqrt(max(P, 0.25))`; returns <= 0 if invalid.
double computeShotConductance(double meanBeverageFlowGS, double meanPressureBar);

/// Derive canonical Darcy conductance target `G_target` from an equipped `BrewStylePrior` (used as fallback when `fv.bin` is absent).
/// Returns `isInformative = false` for Open Adaptive and ambiguous moderate-flow profiles.
ProfileHydraulicTarget deriveProfileHydraulicTarget(const BrewStylePrior &stylePrior, double doseG = 18.0);

/// Intersect normalized trust-region bounds `[lo, hi]` with safe per-shot physical step caps
/// around `anchorNorm`, preventing blind leaps on wide `+/- 25` step default grind spaces.
void applyPerShotStepCap(std::vector<double> &lo, std::vector<double> &hi, const std::vector<double> &anchorNorm,
                         double grindSpanSteps, double doseSpanG, const PerShotStepCapConfig &cfg,
                         bool grinderSlopeCalibrated);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_CPBO_HYDRAULIC_PRIOR_H
