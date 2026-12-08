#ifndef ESPRESSORL_CORE_HYDRAULIC_CONTROL_H
#define ESPRESSORL_CORE_HYDRAULIC_CONTROL_H

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace EspressoRL {

enum class PumpMode : uint8_t {
    SIMPLE = 0,
    PRESSURE = 1,
    FLOW = 2,
};

struct HydraulicControlEnvelope {
    float minPressureBar = 0.5f;
    float maxPressureBar = 10.5f;
    float minFlowMlS = 0.4f;
    float maxFlowMlS = 8.0f;
    float maxPressureSlewBarS = 3.0f;
    float maxFlowSlewMlS2 = 4.0f;
    float maxBasePressureDeltaBar = 2.5f;
    float maxBaseFlowDeltaMlS = 1.2f;
    float minYieldStopG = 15.0f;
    float maxYieldStopG = 85.0f;

    float clampPressureTarget(float proposedBar, float baseBar, float previousBar, float dtS) const {
        if (!std::isfinite(proposedBar) || !std::isfinite(baseBar) || !std::isfinite(previousBar) ||
            !std::isfinite(dtS) || dtS <= 0.0f) {
            return std::clamp(std::isfinite(baseBar) ? baseBar : 0.0f, minPressureBar, maxPressureBar);
        }
        const float base = std::clamp(baseBar, minPressureBar, maxPressureBar);
        const float prev = std::clamp(previousBar, minPressureBar, maxPressureBar);
        const float lo = std::max(minPressureBar, base - maxBasePressureDeltaBar);
        const float hi = std::min(maxPressureBar, base + maxBasePressureDeltaBar);
        const float corridor = std::clamp(proposedBar, lo, hi);
        const float maxStep = maxPressureSlewBarS * dtS;
        const float slewed = std::clamp(corridor, prev - maxStep, prev + maxStep);
        return std::clamp(slewed, minPressureBar, maxPressureBar);
    }

    float clampFlowTarget(float proposedMlS, float baseMlS, float previousMlS, float dtS) const {
        if (!std::isfinite(proposedMlS) || !std::isfinite(baseMlS) || !std::isfinite(previousMlS) ||
            !std::isfinite(dtS) || dtS <= 0.0f) {
            return std::clamp(std::isfinite(baseMlS) ? baseMlS : 0.0f, minFlowMlS, maxFlowMlS);
        }
        const float base = std::clamp(baseMlS, minFlowMlS, maxFlowMlS);
        const float prev = std::clamp(previousMlS, minFlowMlS, maxFlowMlS);
        const float lo = std::max(minFlowMlS, base - maxBaseFlowDeltaMlS);
        const float hi = std::min(maxFlowMlS, base + maxBaseFlowDeltaMlS);
        const float corridor = std::clamp(proposedMlS, lo, hi);
        const float maxStep = maxFlowSlewMlS2 * dtS;
        const float slewed = std::clamp(corridor, prev - maxStep, prev + maxStep);
        return std::clamp(slewed, minFlowMlS, maxFlowMlS);
    }
};

struct ControlCommand {
    PumpMode pumpMode = PumpMode::PRESSURE;
    float pressureTargetBar = 0.0f;
    float flowTargetMlS = 0.0f;
    float yieldStopG = 36.0f;
    bool fallbackUsed = false;
    const char *reason = "neubay_dual_limit";
};

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_HYDRAULIC_CONTROL_H
