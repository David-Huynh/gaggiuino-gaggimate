#ifndef ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
#define ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H

#include "CpboHydraulicPrior.h"
#include "EmbeddedCpbo.h"
#include "FollowerValueSurface.h"
#include "OnBoardOptimizationMode.h"
#include "PreferenceH3Encoder.h"
#include "PuckHydraulicsKalman.h"
#include "StackelbergOuterOptimizer.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace EspressoRL {

constexpr std::uint8_t HYDRAULIC_EXTENDED_RECORDING_BIT = 1u << 4;

/// Prefer EMA-smoothed measuredFlow (vf) so 1-2 Hz Bluetooth scales don't drop alternating 250 ms ticks to zero.
float selectBeverageFlowGS(float measuredFlowGS, float rawFlowGS, float minMeasuredFlow = 0.05f);

/// Convert grinder relative steps into canonical "positive = finer" coordinates.
float canonicalFinerGrindSteps(float relativeSteps, bool higherIsCoarser);

/// Clamp and quantize a scalar recipe target onto an integer grid starting at minVal.
double quantizeStep(double val, double minVal, double maxVal, double resolution);

/// Deterministic FNV-1a 64-bit optimization run identifier from an active context key.
std::string makeDeterministicRunId(const std::string &contextKey);

/// Canonical numeric bounds & step resolutions for 2D `[grind, dose]` recipe normalization and quantization.
struct CpboRecipeDomain {
    double grindRadiusSteps = 25.0;
    double doseMinG = 16.0;
    double doseMaxG = 20.0;
    double targetOutputMinG = 15.0;
    double targetOutputMaxG = 95.0;
    double grindResolutionSteps = 0.5;
    double doseResolutionG = 0.1;
    double yieldResolutionG = 0.5;

    static CpboRecipeDomain forBasket(double basketSizeG = 18.0, double doseMarginG = 2.0,
                                      double grindRadius = 25.0);
};

/// Normalized point stored in an active on-board 2D `[grind, dose]` Stackelberg BO run.
struct CpboObservedPoint {
    double grindSteps = 0.0; // relative grind steps in grinder's native numeric direction
    double doseG = 18.0;
    double targetYieldG = 36.0;
    double beverageOutG = 0.0;
    std::array<double, 3> normX{0.5, 0.5, 0.5}; // [fineness_norm, dose_norm, yield_norm]
    bool hasObservedConductance = false;
    double observedConductance = 0.0; // Legacy Darcy G = Q / sqrt(max(P, 0.25))
    double timestampS = 0.0;
    bool hasObservedLogG0 = false;
    double observedLogG0 = PUCK_LOG_G0_DEFAULT; // Canonical Darcy-Forchheimer log(G_0)
    bool hasRewardFeatures = false;
    RewardShotFeatures22 rewardFeatures{};
};

/// Normalize a realized shot's recipe into a CpboObservedPoint (`higherIsCoarser` sets canonical fineness sign).
bool buildCpboObservedPoint(OnBoardOpt::ControlMode mode, const CpboRecipeDomain &domain, double relativeGrindSteps,
                            bool higherIsCoarser, double doseG, double targetYieldG, double beverageOutG,
                            CpboObservedPoint &outPoint);

struct CpboStepInput {
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::NeubayRL2D;
    CpboRecipeDomain domain{};
    bool higherIsCoarser = false;
    const CpboObservedPoint *points = nullptr;
    std::size_t pointCount = 0;
    const ComparisonPair *comparisons = nullptr;
    std::size_t comparisonCount = 0;
    std::size_t anchorIndex = 0;
    Level1TrustRegionState trustRegion{};
    TrustRegionConfig trustRegionConfig{};
    PerShotStepCapConfig stepCapConfig{};
    double gpNoiseSigma = 0.16;
    double gpJndGamma = 0.05;

    // Optional style prior, distilled follower value surface (`fv.bin`), and current timestamp for Candidate A.
    const BrewStylePrior *stylePrior = nullptr;
    HydraulicPriorConfig hydraulicPriorConfig{};
    const FollowerValueSurface *followerValue = nullptr;
    bool hasQueryTimestamp = false;
    double queryTimestampS = 0.0;
};

struct CpboStepResult {
    bool valid = false;
    bool cancelled = false;
    bool usedHydraulicPrior = false;
    bool usedFollowerValue = false;
    std::size_t prepOutlierCount = 0u;
    double kalmanTheta0 = PUCK_LOG_G0_DEFAULT;
    double kalmanBetaG = KALMAN_DEFAULT_BETA_G_MEAN;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromAnchor = 0.0;
    double confidence = 0.0;
    double acquisitionValue = 0.0;
};

/// Pure-STL end-to-end on-board Candidate A 2D `[grind, dose]` Stackelberg Prior-Mean BO step:
///   1. Zero-trust input/domain validation.
///   2. Intersects Level-1 trust-region bounds with safe per-shot physical step caps (+/-4 uncalibrated, +/-8 calibrated).
///   3. Assimilates chronological permeability observations (`logG0`, `timestampS`) into `PuckHydraulicsKalmanFilter`.
///   4. Evaluates 5-point Gauss-Hermite `V^{pi*}` prior mean (or Darcy hydraulic fallback when `fv.bin` is absent).
///   5. Fits exact Newton-Laplace local residual preference GP so user taste always overrides population priors.
///   6. Strictly locks `nextYieldG = anchor.targetYieldG` (3D yield search removed) and quantizes to grid.
bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield = nullptr,
                        void *yieldCtx = nullptr);

struct InitialCpboExplorationInput {
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::NeubayRL2D;
    CpboRecipeDomain domain{};
    CpboObservedPoint baselinePoint{};
    bool higherIsCoarser = false;
    PerShotStepCapConfig stepCapConfig{};

    // Optional style prior, distilled follower value surface (`fv.bin`), and query timestamp for Shot 1->2 guidance.
    const BrewStylePrior *stylePrior = nullptr;
    HydraulicPriorConfig hydraulicPriorConfig{};
    const FollowerValueSurface *followerValue = nullptr;
    bool hasQueryTimestamp = false;
    double queryTimestampS = 0.0;
};

struct InitialCpboExplorationResult {
    bool valid = false;
    bool usedHydraulicPrior = false;
    bool usedFollowerValue = false;
    double kalmanTheta0 = PUCK_LOG_G0_DEFAULT;
    double kalmanBetaG = KALMAN_DEFAULT_BETA_G_MEAN;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromBaseline = 0.0;
    double confidence = 0.5;
};

/// Propose a domain-clamped, step-capped Shot #2 exploration recommendation after Shot #1 (strictly 2D `[grind, dose]`).
/// Uses Candidate A (`runStackelberg2dBoStep`) with `fv.bin` (or informative Darcy hydraulic prior fallback) when
/// permeability telemetry is available, falling back to a deterministic gentle +/- 1.0 grind step 2D probe otherwise.
bool proposeInitialCpboExploration(const InitialCpboExplorationInput &in, InitialCpboExplorationResult &out);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
