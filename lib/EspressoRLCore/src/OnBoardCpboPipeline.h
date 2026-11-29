#ifndef ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
#define ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H

#include "EmbeddedCpbo.h"
#include "HydraulicWorldModel.h"
#include "OnBoardOptimizationMode.h"
#include "TrajectoryPrior.h"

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

/// Machine-agnostic hydraulic tick observation for between-shot residual extraction.
struct HydraulicShotSample {
    float pressureBar = 0.0f;
    float pumpFlowMlS = 0.0f;
    float measuredFlowGS = 0.0f;
    float rawFlowGS = 0.0f;
    float weightG = 0.0f;
    float waterPumpedMl = 0.0f;
    float targetPressureBar = 0.0f;
    float targetFlowMlS = 0.0f;
    bool valveOpen = false;
    std::uint8_t systemInfo = 0;
};

/// Extract active extraction ticks and clamped log-conductance residuals (obsEll - mPhys)
/// relative to the hydraulic physics prior, filtering extended-recording and cup-removal ticks.
/// Caller provides buffers of length >= count so embedded callers can allocate in PSRAM.
/// Returns the number of extracted active residual samples written to outFeatures/outResiduals.
std::size_t extractHydraulicShotResiduals(const HydraulicShotSample *samples, std::size_t count,
                                          float hydraulicGrindSteps, float doseG,
                                          const HydraulicPhysicsConfig &physCfg, float *outQPump, float *outQBev,
                                          std::uint8_t *outActiveMask, FeatureVec4 *outFeatures, float *outResiduals);

/// Canonical numeric bounds & step resolutions for CPBO recipe normalization and quantization.
struct CpboRecipeDomain {
    double grindRadiusSteps = 10.0;
    double doseMinG = 14.0;
    double doseMaxG = 22.0;
    double targetOutputMinG = 20.0;
    double targetOutputMaxG = 60.0;
    double grindResolutionSteps = 0.5;
    double doseResolutionG = 0.1;
    double yieldResolutionG = 0.5;
};

/// Normalized point stored in an active on-board CPBO run.
struct CpboObservedPoint {
    double grindSteps = 0.0;
    double doseG = 18.0;
    double targetYieldG = 36.0;
    double beverageOutG = 0.0;
    std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> splineDelta{0.0f, 0.0f, 0.0f};
    std::uint8_t normDim = 3;
    std::array<double, 6> normX{0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    std::array<double, PHYSICS_PROXY_DIM> phi0{};
    bool hasTrajectoryFeatures = false;
    TrajectoryFeatureVec trajFeatures{};
};

/// Normalize a realized shot's recipe and optional 3-knot B-spline warp into a CpboObservedPoint.
bool buildCpboObservedPoint(OnBoardOpt::ControlMode mode, const CpboRecipeDomain &domain, double relativeGrindSteps,
                            double doseG, double targetYieldG, double beverageOutG,
                            const std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> &realizedSplineDelta,
                            CpboObservedPoint &outPoint);

struct CpboStepInput {
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
    CpboRecipeDomain domain{};
    const CpboObservedPoint *points = nullptr;
    std::size_t pointCount = 0;
    const ComparisonPair *comparisons = nullptr;
    std::size_t comparisonCount = 0;
    std::size_t anchorIndex = 0;
    Level1TrustRegionState trustRegion{};
    PreferenceGPConfig gpConfig{};
    TrustRegionConfig trustRegionConfig{};
    MESConfig mesConfig{};
    std::uint64_t mesSeed = 17ULL;

    // Optional approved community trajectory prior + hydraulic predictor for candidate rollouts.
    const TrajectoryTastePrior *communityPrior = nullptr;
    const CombinedHydraulicPredictor *hydraulicPredictor = nullptr;
    std::uint64_t tasteGoalHash = 0ULL;
    float basePeakPressureBar = 8.5f;
    float baseTailPressureBar = 5.5f;
    float baseTemperatureC = 93.0f;
};

struct CpboStepResult {
    bool valid = false;
    bool cancelled = false;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromAnchor = 0.0;
    bool hasSplineDelta = false;
    std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> nextSplineDelta{0.0f, 0.0f, 0.0f};
    double confidence = 0.0;
    double acquisitionValue = 0.0;
    EmbeddedPreferenceGPModel model{};
};

/// Pure-STL end-to-end on-board CPBO optimization step:
///   1. Zero-trust input/domain validation.
///   2. Fits EmbeddedRobustScaler over observed points + 3x3x3 domain/spline scaffold.
///   3. Evaluates optional TrajectoryTastePrior over training points and candidate hydraulic rollouts.
///   4. Fits 20-pt Gauss-Hermite VI Preference GP and computes lengthscale-shaped trust region bounds.
///   5. Generates deterministic 3D/6D trust-region candidates and evaluates CPBO-MES acquisition.
///   6. Quantizes and validates the winning physical recipe and/or 3-knot B-spline warp.
bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield = nullptr,
                        void *yieldCtx = nullptr);

struct InitialCpboExplorationInput {
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
    CpboRecipeDomain domain{};
    CpboObservedPoint baselinePoint{};
    bool higherIsCoarser = false;

    // Optional approved community trajectory prior + hydraulic predictor for prior-guided Shot #2 selection.
    const TrajectoryTastePrior *communityPrior = nullptr;
    const CombinedHydraulicPredictor *hydraulicPredictor = nullptr;
    std::uint64_t tasteGoalHash = 0ULL;
    float basePeakPressureBar = 8.5f;
    float baseTailPressureBar = 5.5f;
    float baseTemperatureC = 93.0f;
};

struct InitialCpboExplorationResult {
    bool valid = false;
    bool usedCommunityPrior = false;
    double nextGrindRel = 0.0;
    double nextDoseG = 18.0;
    double nextYieldG = 36.0;
    double nextGrindDeltaFromBaseline = 0.0;
    bool hasSplineDelta = false;
    std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> nextSplineDelta{0.0f, 0.0f, 0.0f};
    double confidence = 0.5;
};

/// Propose a domain-clamped, safety-validated Shot #2 exploration recommendation after Shot #1
/// across all 3 control modes (RecipeOnly, SplineOnly, Joint6D). Uses an approved ETP1 community
/// prior + hydraulic predictor rollout when loaded, or falls back to a deterministic gentle probe
/// (±1.0 grind step / ±2.0 g yield / initial spline warp).
bool proposeInitialCpboExploration(const InitialCpboExplorationInput &in, InitialCpboExplorationResult &out);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_ONBOARD_CPBO_PIPELINE_H
