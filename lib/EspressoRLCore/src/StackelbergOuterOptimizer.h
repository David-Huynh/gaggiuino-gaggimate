#ifndef ESPRESSORL_CORE_STACKELBERG_OUTER_OPTIMIZER_H
#define ESPRESSORL_CORE_STACKELBERG_OUTER_OPTIMIZER_H

#include "CpboHydraulicPrior.h"
#include "EmbeddedCpbo.h"
#include "FollowerValueSurface.h"
#include "NeubayActorRuntime.h"
#include "PuckHydraulicsKalman.h"

#include <array>
#include <cstddef>

namespace EspressoRL {

/// Maximum historical shots assimilated into the on-board Newton-Laplace residual GP.
constexpr std::size_t STACKELBERG_MAX_POINTS = 64u;

/// One chronological valid shot assimilated by Candidate A (`runStackelberg2dBoStep`).
struct StackelbergShotPoint {
    double grindStep = 0.0;
    double doseG = 18.0;
    double targetYieldG = 36.0;
    double timestampS = 0.0;
    bool hasObservedLogG0 = false;
    double observedLogG0 = PUCK_LOG_G0_DEFAULT;
};

/// Deterministic hyperparameters for Candidate A 2D `[grind, dose]` Stackelberg Prior-Mean BO.
/// Mirrors `espressorl/src/espresso_rl/domain/stackelberg_outer_core.py:StackelbergStepConfig`.
struct StackelbergStepConfig {
    double grindMin = -25.0;
    double grindMax = 25.0;
    double grindResolution = 0.5;
    double doseMinG = 16.0;
    double doseMaxG = 20.0;
    double doseResolutionG = 0.1;
    bool higherIsCoarser = false;
    double maxGrindStepUncalibrated = 4.0;
    double maxGrindStepCalibrated = 8.0;
    double maxDoseStepG = 1.0;
    std::size_t gridGrindCount = 33u;
    std::size_t gridDoseCount = 9u;
    double timeoutPenalty = 0.35;
    double exploreBeta = 0.65;
    double gpLengthscaleLogG = 0.75;
    double gpLengthscaleDose = 1.35;
    double gpSignalVar = 0.45;
    double gpNoiseSigma = 0.16;
    double gpJndGamma = 0.05;
    int laplaceMaxIters = 18;
};

/// Output of one deterministic Candidate A 2D `[grind, dose]` BO proposal step.
struct StackelbergStepResult {
    bool valid = false;
    bool cancelled = false;
    double nextGrindStep = 0.0;
    double nextDoseG = 18.0;
    double nextTargetYieldG = 36.0;
    double grindDeltaFromAnchor = 0.0;
    double acquisitionValue = 0.0;
    double predictedLogG0 = PUCK_LOG_G0_DEFAULT;
    double predictedLogG0Std = 0.0;
    double priorMean = 0.0;
    double residualMean = 0.0;
    double residualStd = 0.0;
    bool usedFollowerValue = false;
    bool slopeCalibrated = false;
    double kalmanTheta0 = PUCK_LOG_G0_DEFAULT;
    double kalmanBetaG = KALMAN_DEFAULT_BETA_G_MEAN;
    double kalmanBetaD = KALMAN_DEFAULT_BETA_D_MEAN;
    std::size_t prepOutlierCount = 0u;
    std::array<double, 3> outcomeProbabilities{1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0};
};

/// Pure-STL C++17 Candidate A 2D `[grind, dose]` Stackelberg Prior-Mean BO step:
///   1. Assimilates chronological permeability observations into `PuckHydraulicsKalmanFilter`.
///   2. Evaluates 5-point Gauss-Hermite `E[V^{pi*}] - timeoutPenalty * P(timeout)` across the
///      safe 2D `[grind, dose]` grid (gracefully falling back to Darcy target prior if `fv.bin` is absent).
///   3. Fits the exact Newton-Laplace local taste residual GP (`delta_f(logG0, dose)`) over 3-outcome
///      Probit + JND comparisons with Huber outlier downweighting so local preferences always override priors.
///   4. Strictly locks `nextTargetYieldG` to `points[anchorIndex].targetYieldG` (2D only).
bool runStackelberg2dBoStep(const StackelbergShotPoint *points, std::size_t pointCount,
                            const ComparisonPair *comparisons, std::size_t comparisonCount, std::size_t anchorIndex,
                            const StackelbergStepConfig &config, const BrewStylePrior *stylePrior,
                            const FollowerValueSurface *followerValue, const GrinderHydraulicsPrior &grinderPrior,
                            const KalmanHydraulicsConfig &kalmanConfig, bool hasQueryTimestamp, double queryTimestampS,
                            StackelbergStepResult &outResult, YieldCallback onYield = nullptr,
                            void *yieldCtx = nullptr);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_STACKELBERG_OUTER_OPTIMIZER_H
