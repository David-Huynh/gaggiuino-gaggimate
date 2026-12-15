#ifndef ESPRESSORL_CORE_EMBEDDED_CPBO_H
#define ESPRESSORL_CORE_EMBEDDED_CPBO_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace EspressoRL {

enum class PreferenceLabel : std::uint8_t {
    NEW_BETTER = 0,
    TIE = 1,
    ANCHOR_BETTER = 2,
};

enum class TrustRegionAction : std::uint8_t {
    NONE = 0,
    IMPROVED = 1,
    NON_IMPROVEMENT = 2,
    EXPANDED = 3,
    CONTRACTED = 4,
    CONVERGED = 5,
};

/// Cooperative yield / cancellation callback invoked periodically during on-board outer-loop solving.
/// Returning false aborts cleanly (e.g., if a brew or OTA starts on Core 0).
using YieldCallback = bool (*)(void *userCtx);

/// Pairwise human preference comparison (`newIdx` vs. `anchorIdx`).
struct ComparisonPair {
    std::size_t newIdx = 0;
    std::size_t anchorIdx = 0;
    PreferenceLabel label = PreferenceLabel::TIE;
};

// ---------------------------------------------------------------------------
// Dimension-Generic Level 1 Trust Region (Convergence & Stage 1 -> Stage 2 Handoff)
// ---------------------------------------------------------------------------

struct TrustRegionConfig {
    double initialLength = 0.8;
    double minimumLength = 0.0078125; // 0.5^7
    double maximumLength = 1.6;
    int successTolerance = 3;
    int failureTolerance = 2;
    double shapeFactorMin = 0.20;
    double shapeFactorMax = 5.0;
};

struct Level1TrustRegionState {
    std::vector<double> center;
    double length = 0.1;
    int successCount = 0;
    int failureCount = 0;
    bool locallyConverged = false;
    TrustRegionAction lastAction = TrustRegionAction::NONE;
};

bool updateLevel1TrustRegion(const Level1TrustRegionState &state, PreferenceLabel label,
                             const std::vector<double> &candidateCenter, const TrustRegionConfig &cfg,
                             Level1TrustRegionState &outState);

bool computeLevel1TrustRegionBounds(const Level1TrustRegionState &state, const std::vector<double> &lengthscales,
                                    const TrustRegionConfig &cfg, std::vector<double> &outLower,
                                    std::vector<double> &outUpper);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_EMBEDDED_CPBO_H
