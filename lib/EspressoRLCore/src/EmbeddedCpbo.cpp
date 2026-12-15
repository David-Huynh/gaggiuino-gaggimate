#include "EmbeddedCpbo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace EspressoRL {

bool updateLevel1TrustRegion(const Level1TrustRegionState &state, PreferenceLabel label,
                             const std::vector<double> &candidateCenter, const TrustRegionConfig &cfg,
                             Level1TrustRegionState &outState) {
    outState = Level1TrustRegionState{};
    if (state.center.empty() || state.locallyConverged || !std::isfinite(state.length) || state.length <= 0.0) {
        return false;
    }
    const std::size_t dim = state.center.size();
    std::vector<double> center = state.center;
    int successes = state.successCount;
    int failures = state.failureCount;
    TrustRegionAction action = TrustRegionAction::NONE;

    if (label == PreferenceLabel::NEW_BETTER) {
        if (candidateCenter.size() != dim) {
            return false;
        }
        for (std::size_t i = 0u; i < dim; ++i) {
            if (!std::isfinite(candidateCenter[i]) || candidateCenter[i] < -1e-9 || candidateCenter[i] > 1.0 + 1e-9) {
                return false;
            }
            center[i] = std::clamp(candidateCenter[i], 0.0, 1.0);
        }
        successes += 1;
        failures = 0;
        action = TrustRegionAction::IMPROVED;
    } else {
        successes = 0;
        failures += 1;
        action = TrustRegionAction::NON_IMPROVEMENT;
    }

    double length = state.length;
    bool converged = false;
    if (successes >= cfg.successTolerance) {
        length = std::min(2.0 * length, cfg.maximumLength);
        successes = 0;
        failures = 0;
        action = TrustRegionAction::EXPANDED;
    } else if (failures >= cfg.failureTolerance) {
        length = std::max(cfg.minimumLength, 0.5 * length);
        successes = 0;
        failures = 0;
        converged = (length <= cfg.minimumLength);
        action = converged ? TrustRegionAction::CONVERGED : TrustRegionAction::CONTRACTED;
    }

    outState.center = std::move(center);
    outState.length = length;
    outState.successCount = successes;
    outState.failureCount = failures;
    outState.locallyConverged = converged;
    outState.lastAction = action;
    return true;
}

bool computeLevel1TrustRegionBounds(const Level1TrustRegionState &state, const std::vector<double> &lengthscales,
                                    const TrustRegionConfig &cfg, std::vector<double> &outLower,
                                    std::vector<double> &outUpper) {
    const std::size_t dim = state.center.size();
    if (dim == 0u || lengthscales.size() != dim || !std::isfinite(state.length) || state.length <= 0.0) {
        return false;
    }
    double sumLog = 0.0;
    for (double ls : lengthscales) {
        if (!std::isfinite(ls) || ls <= 0.0) {
            return false;
        }
        sumLog += std::log(ls);
    }
    const double geom = std::exp(sumLog / static_cast<double>(dim));

    std::vector<double> shape(dim, 1.0);
    double sumLogShape = 0.0;
    for (std::size_t i = 0u; i < dim; ++i) {
        shape[i] = std::clamp(lengthscales[i] / geom, cfg.shapeFactorMin, cfg.shapeFactorMax);
        sumLogShape += std::log(shape[i]);
    }
    const double shapeGeom = std::exp(sumLogShape / static_cast<double>(dim));

    outLower.resize(dim);
    outUpper.resize(dim);
    for (std::size_t i = 0u; i < dim; ++i) {
        const double s = std::clamp(shape[i] / shapeGeom, cfg.shapeFactorMin, cfg.shapeFactorMax);
        const double half = 0.5 * state.length * s;
        outLower[i] = std::clamp(state.center[i] - half, 0.0, 1.0);
        outUpper[i] = std::clamp(state.center[i] + half, 0.0, 1.0);
    }
    return true;
}

} // namespace EspressoRL
