#ifndef ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
#define ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H

#include "CpboHydraulicPrior.h"
#include "EmbeddedCpbo.h"
#include "OnBoardOptimizationMode.h"
#include "PreferenceH3Encoder.h"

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

/// Canonical numeric bounds & step resolutions for CPBO recipe normalization and quantization.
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

/// Normalized point stored in an active on-board CPBO run.
struct CpboObservedPoint {
    double grindSteps = 0.0; // relative grind steps in grinder's native numeric direction
    double doseG = 18.0;
    double targetYieldG = 36.0;
    double beverageOutG = 0.0;
    std::array<double, 3> normX{0.5, 0.5, 0.5}; // [fineness_norm, dose_norm, yield_norm]
    std::array<double, PHYSICS_PROXY_DIM> phi0{};
    bool hasObservedConductance = false;
    double observedConductance = 0.0; // Darcy G = Q / sqrt(max(P, 0.25))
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
    PreferenceGPConfig gpConfig{};
    TrustRegionConfig trustRegionConfig{};
    PerShotStepCapConfig stepCapConfig{};
    MESConfig mesConfig{};
    std::uint64_t mesSeed = 17ULL;

    // Optional style prior for early Shot-1..3 monotonic Darcy hydraulic prior (PiBO weighting).
    const BrewStylePrior *stylePrior = nullptr;
    HydraulicPriorConfig hydraulicPriorConfig{};
};

struct CpboStepResult {
    bool valid = false;
    bool cancelled = false;
    bool usedHydraulicPrior = false;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromAnchor = 0.0;
    double confidence = 0.0;
    double acquisitionValue = 0.0;
    EmbeddedPreferenceGPModel model{};
};

/// Pure-STL end-to-end on-board CPBO optimization step:
///   1. Zero-trust input/domain validation.
///   2. Fits EmbeddedRobustScaler over observed points + 3x3x3 domain scaffold.
///   3. Fits 20-pt Gauss-Hermite VI Preference GP and computes lengthscale-shaped trust region bounds.
///   4. Applies safe per-shot physical step caps (+/- 4 steps uncalibrated, +/- 8 once calibrated).
///   5. Locks yield to anchor in NeubayRL2D (2D [grind, dose]), or allows 3D [grind, dose, yield] in StaticProfile3D.
///   6. Evaluates CPBO-MES with optional decaying PiBO monotonic hydraulic prior weights.
///   7. Quantizes and validates the winning physical recipe.
bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield = nullptr,
                        void *yieldCtx = nullptr);

struct InitialCpboExplorationInput {
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::NeubayRL2D;
    CpboRecipeDomain domain{};
    CpboObservedPoint baselinePoint{};
    bool higherIsCoarser = false;
    PerShotStepCapConfig stepCapConfig{};

    // Optional style prior for Shot-1 Darcy hydraulic direction guidance.
    const BrewStylePrior *stylePrior = nullptr;
    HydraulicPriorConfig hydraulicPriorConfig{};
};

struct InitialCpboExplorationResult {
    bool valid = false;
    bool usedHydraulicPrior = false;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromBaseline = 0.0;
    double confidence = 0.5;
};

/// Propose a domain-clamped, step-capped Shot #2 exploration recommendation after Shot #1.
/// Uses the Shot-1 MonotonicConductanceModel when an informative BrewStylePrior + observed conductance exist
/// (moving safely up to +/- maxGrindStepPerShot in the physically correct direction), or falls back to a
/// deterministic gentle probe (+/- 1.0 grind step) when style is Open Adaptive / conductance unavailable.
bool proposeInitialCpboExploration(const InitialCpboExplorationInput &in, InitialCpboExplorationResult &out);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
