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

struct ConductanceObservation {
    double coarserSteps = 0.0; // strictly positive in coarser direction
    double doseG = 18.0;
    double conductance = 0.5;  // Darcy G = Q / sqrt(max(P, 0.25))
};

/// Compute canonical Darcy puck conductance `G = Q / sqrt(max(P, 0.25))`; returns <= 0 if invalid.
double computeShotConductance(double meanBeverageFlowGS, double meanPressureBar);

/// Derive canonical Darcy conductance target `G_target` from an equipped `BrewStylePrior`.
/// Returns `isInformative = false` for Open Adaptive and ambiguous moderate-flow profiles.
ProfileHydraulicTarget deriveProfileHydraulicTarget(const BrewStylePrior &stylePrior, double doseG = 18.0);

/// Closed-form conjugate Bayesian linear model `log(G) = b + a * (s - s_ref) - beta_d * (d - d_ref)`
/// strictly enforcing `a >= minGrinderSlope > 0` from Shot 1 (`n = 1`).
struct MonotonicConductanceModel {
    bool valid = false;
    double slopeA = DEFAULT_MONOTONIC_GRINDER_SLOPE;
    double interceptB = -0.5;
    double refCoarserSteps = 0.0;
    double refDoseG = 18.0;
    double doseSlopeBeta = DEFAULT_DOSE_CONDUCTANCE_SLOPE;
    double varA = DEFAULT_PRIOR_SLOPE_STD * DEFAULT_PRIOR_SLOPE_STD;
    double varB = DEFAULT_OBS_NOISE_LOG_G * DEFAULT_OBS_NOISE_LOG_G;
    double covAB = 0.0;
    double obsNoiseVar = DEFAULT_OBS_NOISE_LOG_G * DEFAULT_OBS_NOISE_LOG_G;
    std::size_t observationCount = 0;
    std::size_t distinctGrindCount = 0;

    static bool fit(const ConductanceObservation *observations, std::size_t count, const HydraulicPriorConfig &cfg,
                    MonotonicConductanceModel &outModel);

    void predictLogConductance(double coarserSteps, double doseG, double &outMeanLogG, double &outVarLogG) const;

    /// Smooth Pseudo-Huber hydraulic log-prior used as PiBO acquisition log-weight.
    /// Decays quadratically as real user taste comparisons accumulate so local taste always overrides priors.
    double priorLogWeight(double coarserSteps, double doseG, const ProfileHydraulicTarget &target,
                          std::size_t comparisonCount, const HydraulicPriorConfig &cfg) const;
};

/// Intersect normalized trust-region bounds `[lo, hi]` with safe per-shot physical step caps
/// around `anchorNorm`, preventing blind leaps on wide `+/- 25` step default grind spaces.
void applyPerShotStepCap(std::vector<double> &lo, std::vector<double> &hi, const std::vector<double> &anchorNorm,
                         double grindSpanSteps, double doseSpanG, const PerShotStepCapConfig &cfg,
                         bool grinderSlopeCalibrated);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_CPBO_HYDRAULIC_PRIOR_H
