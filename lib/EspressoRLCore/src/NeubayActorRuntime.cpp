#include "NeubayActorRuntime.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace EspressoRL {

namespace {

constexpr std::array<std::size_t, HISTORY_SPLIT_MARGIN_DIM> kSplitMarginPhysIdx = {3u, 4u, 0u, 1u};

inline bool actorReadU32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::uint32_t &out) {
    if (offset + 4u > size) {
        return false;
    }
    out = static_cast<std::uint32_t>(buf[offset]) | (static_cast<std::uint32_t>(buf[offset + 1u]) << 8u) |
          (static_cast<std::uint32_t>(buf[offset + 2u]) << 16u) |
          (static_cast<std::uint32_t>(buf[offset + 3u]) << 24u);
    offset += 4u;
    return true;
}

inline bool actorReadF32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, float &out) {
    std::uint32_t bits = 0;
    if (!actorReadU32LE(buf, size, offset, bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(float));
    return std::isfinite(out);
}

inline bool actorReadF32VecLE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::vector<float> &dst,
                              std::size_t count) {
    if (count > (size - offset) / 4u) {
        return false;
    }
    dst.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (!actorReadF32LE(buf, size, offset, dst[i])) {
            return false;
        }
    }
    return true;
}

inline void computePairDeltaLogG0(const std::array<float, HISTORY_PHYS_SUMMARY_DIM> &wPhys,
                                  const std::array<float, HISTORY_PHYS_SUMMARY_DIM> &lPhys, float &outDelta,
                                  float &outAbsDelta) {
    const double gW = std::max(static_cast<double>(wPhys[6]) * 2.0, HISTORY_DECONFOUND_MIN_G);
    const double gL = std::max(static_cast<double>(lPhys[6]) * 2.0, HISTORY_DECONFOUND_MIN_G);
    const double dLg = std::clamp(std::log(gW) - std::log(gL), -HISTORY_DECONFOUND_MAX_ABS_DLG,
                                  HISTORY_DECONFOUND_MAX_ABS_DLG);
    outDelta = static_cast<float>(dLg);
    outAbsDelta = static_cast<float>(std::fabs(dLg));
}

inline std::size_t expectedPairFeatureDim(std::size_t h3EmbDim, HistoryEncodingMode mode) {
    if (mode == HistoryEncodingMode::DeepSetsH3Only) {
        return 2u * h3EmbDim + 1u;
    }
    if (mode == HistoryEncodingMode::DeepSetsDeconfounded) {
        return 2u * h3EmbDim + 2u * HISTORY_PHYS_SUMMARY_DIM + 3u;
    }
    return 2u * h3EmbDim + 2u * HISTORY_PHYS_SUMMARY_DIM + 1u;
}

inline std::size_t expectedBeanContextDim(std::size_t h3EmbDim, bool hasStylePrior, HistoryEncodingMode mode,
                                          std::size_t historySetOutDim) {
    const std::size_t metaDim = hasStylePrior ? DUAL_BEAN_CONTEXT_META_DIM : BEAN_CONTEXT_META_DIM;
    switch (mode) {
    case HistoryEncodingMode::LegacyMeanDiff:
        return metaDim + 2u * h3EmbDim;
    case HistoryEncodingMode::DeepSetsH3Only:
        return metaDim + 2u * h3EmbDim + historySetOutDim;
    case HistoryEncodingMode::WinnerSummary:
        return metaDim + 3u * h3EmbDim + HISTORY_WINNER_SUMMARY_EXTRA_DIM;
    case HistoryEncodingMode::DeepSetsAttention:
    case HistoryEncodingMode::DeepSetsDeconfounded:
        return metaDim + 3u * h3EmbDim + HISTORY_WINNER_SUMMARY_EXTRA_DIM + historySetOutDim;
    }
    return 0u;
}

inline float sigmoidF32(float x) {
    const float xc = std::clamp(x, -60.0f, 60.0f);
    return 1.0f / (1.0f + std::exp(-xc));
}

inline float leakyReluF32(float x, float slope = 0.01f) { return (x >= 0.0f) ? x : (slope * x); }

inline double leakyReluF64(double x, double slope = 0.01) { return (x >= 0.0) ? x : (slope * x); }

inline void layerNormLeakyReluInPlaceF32(float *x, std::size_t dim, const float *lnW, const float *lnB) {
    float mean = 0.0f;
    for (std::size_t i = 0; i < dim; ++i) {
        mean += x[i];
    }
    mean /= static_cast<float>(dim);

    float var = 0.0f;
    for (std::size_t i = 0; i < dim; ++i) {
        const float d = x[i] - mean;
        var += d * d;
    }
    var /= static_cast<float>(dim);
    const float invStd = 1.0f / std::sqrt(var + 1e-5f);

    for (std::size_t i = 0; i < dim; ++i) {
        const float ln = (x[i] - mean) * invStd * lnW[i] + lnB[i];
        x[i] = leakyReluF32(ln, 0.01f);
    }
}

inline void layerNormLeakyReluInPlaceF64(double *x, std::size_t dim, const float *lnW, const float *lnB) {
    double mean = 0.0;
    for (std::size_t i = 0; i < dim; ++i) {
        mean += x[i];
    }
    mean /= static_cast<double>(dim);

    double var = 0.0;
    for (std::size_t i = 0; i < dim; ++i) {
        const double d = x[i] - mean;
        var += d * d;
    }
    var /= static_cast<double>(dim);
    const double invStd = 1.0 / std::sqrt(var + 1e-5);

    for (std::size_t i = 0; i < dim; ++i) {
        const double ln = (x[i] - mean) * invStd * static_cast<double>(lnW[i]) + static_cast<double>(lnB[i]);
        x[i] = leakyReluF64(ln, 0.01);
    }
}

} // namespace

// ---------------------------------------------------------------------------
// BrewStylePrior
// ---------------------------------------------------------------------------

bool BrewStylePrior::isValid() const {
    if (!std::isfinite(minPressureBar) || !std::isfinite(maxPressureBar) || !std::isfinite(minFlowMlS) ||
        !std::isfinite(maxFlowMlS) || !std::isfinite(defaultBrewRatio) || !std::isfinite(defaultTemperatureC)) {
        return false;
    }
    if (minPressureBar < 0.0f || maxPressureBar <= minPressureBar || maxPressureBar > 12.0f) {
        return false;
    }
    if (minFlowMlS < 0.2f || maxFlowMlS <= minFlowMlS || maxFlowMlS > 10.0f) {
        return false;
    }
    if (defaultBrewRatio < 1.0f || defaultBrewRatio > 5.0f) {
        return false;
    }
    if (defaultTemperatureC < 70.0f || defaultTemperatureC > 105.0f) {
        return false;
    }
    const std::uint8_t m = static_cast<std::uint8_t>(primaryPumpMode);
    return m <= 2u;
}

std::array<float, STYLE_PRIOR_META_DIM> BrewStylePrior::styleMetaFeatures() const {
    float modeFlag = 0.0f;
    if (primaryPumpMode == StylePumpMode::Flow) {
        modeFlag = 1.0f;
    } else if (primaryPumpMode == StylePumpMode::Adaptive) {
        modeFlag = 0.5f;
    }
    return {
        maxPressureBar / 10.0f,
        minPressureBar / 10.0f,
        maxFlowMlS / 6.0f,
        modeFlag,
    };
}

float BrewStylePrior::suggestedYieldG(float doseInG, float minYieldG, float maxYieldG) const {
    if (!std::isfinite(doseInG)) {
        return std::clamp(36.0f, minYieldG, maxYieldG);
    }
    return std::clamp(doseInG * defaultBrewRatio, minYieldG, maxYieldG);
}

BrewStylePrior BrewStylePrior::openAdaptive() {
    return BrewStylePrior{0.5f, 10.5f, 0.4f, 8.0f, 2.0f, StylePumpMode::Adaptive, 93.0f};
}

BrewStylePrior BrewStylePrior::soup() {
    return BrewStylePrior{0.5f, 3.5f, 1.5f, 8.0f, 3.2f, StylePumpMode::Flow, 88.0f};
}

BrewStylePrior BrewStylePrior::modernTurbo() {
    return BrewStylePrior{2.0f, 6.5f, 1.5f, 6.5f, 2.5f, StylePumpMode::Adaptive, 92.0f};
}

BrewStylePrior BrewStylePrior::classic9Bar() {
    return BrewStylePrior{1.5f, 10.0f, 0.5f, 5.5f, 2.0f, StylePumpMode::Pressure, 93.0f};
}

BrewStylePrior BrewStylePrior::ristretto() {
    return BrewStylePrior{1.5f, 10.0f, 0.4f, 4.0f, 1.5f, StylePumpMode::Pressure, 92.0f};
}

StylePumpMode sanitizeControlModeOverride(std::uint8_t rawMode) {
    if (rawMode == static_cast<std::uint8_t>(StylePumpMode::Pressure)) {
        return StylePumpMode::Pressure;
    }
    if (rawMode == static_cast<std::uint8_t>(StylePumpMode::Flow)) {
        return StylePumpMode::Flow;
    }
    return StylePumpMode::Adaptive;
}

const char *controlModeOverrideKey(StylePumpMode mode) {
    switch (mode) {
    case StylePumpMode::Pressure:
        return "pressure_only";
    case StylePumpMode::Flow:
        return "flow_only";
    case StylePumpMode::Adaptive:
    default:
        return "adaptive";
    }
}

bool parseControlModeOverrideKey(const char *key, StylePumpMode &outMode) {
    if (key == nullptr) {
        return false;
    }
    if (std::strcmp(key, "adaptive") == 0) {
        outMode = StylePumpMode::Adaptive;
        return true;
    }
    if (std::strcmp(key, "pressure_only") == 0) {
        outMode = StylePumpMode::Pressure;
        return true;
    }
    if (std::strcmp(key, "flow_only") == 0) {
        outMode = StylePumpMode::Flow;
        return true;
    }
    return false;
}

BrewStylePrior applyControlModeOverride(const BrewStylePrior &base, StylePumpMode overrideMode) {
    BrewStylePrior out = base.isValid() ? base : BrewStylePrior::openAdaptive();
    if (overrideMode == StylePumpMode::Adaptive) {
        return out;
    }
    out.primaryPumpMode = overrideMode;
    return out;
}

// ---------------------------------------------------------------------------
// PolicySafetyConfig
// ---------------------------------------------------------------------------

bool PolicySafetyConfig::isValid() const {
    const float vals[] = {
        minPressureBar, maxPressureBar, maxPressureSlewBarS, defaultFlowLimitMlS, minFlowMlS, maxFlowMlS,
        maxFlowSlewMlS2, minYieldStopG, maxYieldStopG, minYieldRatioMult, maxYieldRatioMult,
    };
    for (float v : vals) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    if (minPressureBar < 0.0f || maxPressureBar <= minPressureBar || maxPressureBar > 12.0f) {
        return false;
    }
    if (maxPressureSlewBarS <= 0.0f || defaultFlowLimitMlS <= 0.0f || maxFlowSlewMlS2 <= 0.0f) {
        return false;
    }
    if (minFlowMlS < 0.1f || maxFlowMlS <= minFlowMlS || maxFlowMlS > 10.0f) {
        return false;
    }
    if (minYieldStopG < 5.0f || maxYieldStopG <= minYieldStopG || maxYieldStopG > 90.0f) {
        return false;
    }
    if (minYieldRatioMult < 0.25f || minYieldRatioMult > 1.0f || maxYieldRatioMult < 1.0f || maxYieldRatioMult > 4.0f) {
        return false;
    }
    if (minShotSteps < 4u || maxShotSteps <= minShotSteps) {
        return false;
    }
    return true;
}

void PolicySafetyConfig::effectivePressureCorridor(const BrewStylePrior *stylePrior, float &outLo, float &outHi) const {
    if (stylePrior == nullptr) {
        outLo = minPressureBar;
        outHi = maxPressureBar;
        return;
    }
    outLo = std::max(minPressureBar, stylePrior->minPressureBar);
    outHi = std::min(maxPressureBar, stylePrior->maxPressureBar);
    if (outHi <= outLo) {
        outLo = outHi = std::clamp(stylePrior->maxPressureBar, minPressureBar, maxPressureBar);
    }
}

void PolicySafetyConfig::effectiveFlowCorridor(const BrewStylePrior *stylePrior, float &outLo, float &outHi) const {
    if (stylePrior == nullptr) {
        outLo = minFlowMlS;
        outHi = maxFlowMlS;
        return;
    }
    outLo = std::max(minFlowMlS, stylePrior->minFlowMlS);
    outHi = std::min(maxFlowMlS, stylePrior->maxFlowMlS);
    if (outHi <= outLo) {
        outLo = outHi = std::clamp(stylePrior->maxFlowMlS, minFlowMlS, maxFlowMlS);
    }
}

void PolicySafetyConfig::yieldCorridor(float targetYieldHintG, float &outLo, float &outHi) const {
    const double hint = std::clamp(static_cast<double>(targetYieldHintG), static_cast<double>(minYieldStopG),
                                   static_cast<double>(maxYieldStopG));
    double lo = std::max(static_cast<double>(minYieldStopG), hint * static_cast<double>(minYieldRatioMult));
    double hi = std::min(static_cast<double>(maxYieldStopG), hint * static_cast<double>(maxYieldRatioMult));
    if (hi < lo) {
        lo = hi = hint;
    }
    outLo = static_cast<float>(lo);
    outHi = static_cast<float>(hi);
}

bool PolicySafetyConfig::decodeSafeAction(const float *rawActionNorm2, float previousPressureBar, float targetYieldHintG,
                                          ControlCommand &outCmd, float dtS) const {
    if (rawActionNorm2 == nullptr || !std::isfinite(rawActionNorm2[0]) || !std::isfinite(rawActionNorm2[1]) ||
        !std::isfinite(previousPressureBar) || !std::isfinite(targetYieldHintG) || !std::isfinite(dtS) || dtS <= 0.0f) {
        return false;
    }
    const double aP = std::clamp(static_cast<double>(rawActionNorm2[0]), -1.0, 1.0);
    const double aY = std::clamp(static_cast<double>(rawActionNorm2[1]), -1.0, 1.0);
    const double minP = static_cast<double>(minPressureBar);
    const double maxP = static_cast<double>(maxPressureBar);

    const double proposedP = minP + 0.5 * (aP + 1.0) * (maxP - minP);
    const double maxStep = static_cast<double>(maxPressureSlewBarS) * static_cast<double>(dtS);
    const double prevClamped = std::clamp(static_cast<double>(previousPressureBar), minP, maxP);
    const double safeP = std::clamp(std::clamp(proposedP, prevClamped - maxStep, prevClamped + maxStep), minP, maxP);

    float yLoF = 0.0f, yHiF = 0.0f;
    yieldCorridor(targetYieldHintG, yLoF, yHiF);
    const double safeY =
        std::clamp(static_cast<double>(yLoF) + 0.5 * (aY + 1.0) * (static_cast<double>(yHiF) - static_cast<double>(yLoF)),
                   static_cast<double>(minYieldStopG), static_cast<double>(maxYieldStopG));

    outCmd.pumpMode = PumpMode::PRESSURE;
    outCmd.pressureTargetBar = static_cast<float>(safeP);
    outCmd.flowTargetMlS = defaultFlowLimitMlS;
    outCmd.yieldStopG = static_cast<float>(safeY);
    outCmd.fallbackUsed = false;
    outCmd.reason = "neubay_closed_loop";
    return true;
}

bool PolicySafetyConfig::decodeSafeDualAction(const float *rawActionNorm4, float previousPressureBar,
                                              float previousFlowMlS, float targetYieldHintG,
                                              const BrewStylePrior *stylePrior, ControlCommand &outCmd,
                                              float dtS) const {
    return decodeSafeDualActionWithYieldCorridor(rawActionNorm4, previousPressureBar, previousFlowMlS, targetYieldHintG,
                                                 stylePrior, -1.0f, -1.0f, outCmd, dtS);
}

bool PolicySafetyConfig::decodeSafeDualActionWithYieldCorridor(const float *rawActionNorm4, float previousPressureBar,
                                                               float previousFlowMlS, float targetYieldHintG,
                                                               const BrewStylePrior *stylePrior,
                                                               float overrideMinYieldMult, float overrideMaxYieldMult,
                                                               ControlCommand &outCmd, float dtS) const {
    if (rawActionNorm4 == nullptr || !std::isfinite(previousPressureBar) || !std::isfinite(previousFlowMlS) ||
        !std::isfinite(targetYieldHintG) || !std::isfinite(dtS) || dtS <= 0.0f) {
        return false;
    }
    for (std::size_t i = 0; i < DUAL_POLICY_ACTION_DIM; ++i) {
        if (!std::isfinite(rawActionNorm4[i])) {
            return false;
        }
    }
    if (stylePrior != nullptr && !stylePrior->isValid()) {
        return false;
    }

    const double aP = std::clamp(static_cast<double>(rawActionNorm4[0]), -1.0, 1.0);
    const double aQ = std::clamp(static_cast<double>(rawActionNorm4[1]), -1.0, 1.0);
    const double aY = std::clamp(static_cast<double>(rawActionNorm4[2]), -1.0, 1.0);
    const double aM = std::clamp(static_cast<double>(rawActionNorm4[3]), -1.0, 1.0);

    float pLoF = 0.0f, pHiF = 0.0f, qLoF = 0.0f, qHiF = 0.0f;
    effectivePressureCorridor(stylePrior, pLoF, pHiF);
    effectiveFlowCorridor(stylePrior, qLoF, qHiF);

    const double pLo = static_cast<double>(pLoF);
    const double pHi = static_cast<double>(pHiF);
    const double proposedP = pLo + 0.5 * (aP + 1.0) * (pHi - pLo);
    const double maxDp = static_cast<double>(maxPressureSlewBarS) * static_cast<double>(dtS);
    const double prevPC = std::clamp(static_cast<double>(previousPressureBar), pLo, pHi);
    double safeP = std::clamp(std::clamp(proposedP, prevPC - maxDp, prevPC + maxDp), pLo, pHi);

    const double qLo = static_cast<double>(qLoF);
    const double qHi = static_cast<double>(qHiF);
    const double proposedQ = qLo + 0.5 * (aQ + 1.0) * (qHi - qLo);
    const double maxDq = static_cast<double>(maxFlowSlewMlS2) * static_cast<double>(dtS);
    const double prevQC = std::clamp(static_cast<double>(previousFlowMlS), qLo, qHi);
    double safeQ = std::clamp(std::clamp(proposedQ, prevQC - maxDq, prevQC + maxDq), qLo, qHi);

    float yLoF = 0.0f, yHiF = 0.0f;
    yieldCorridor(targetYieldHintG, yLoF, yHiF);
    if (std::isfinite(overrideMinYieldMult) && std::isfinite(overrideMaxYieldMult) && overrideMinYieldMult > 0.0f &&
        overrideMaxYieldMult > overrideMinYieldMult) {
        const float effMinM = std::max(minYieldRatioMult, overrideMinYieldMult);
        const float effMaxM = std::min(maxYieldRatioMult, overrideMaxYieldMult);
        if (effMaxM > effMinM) {
            const float safeHint = std::clamp(targetYieldHintG, minYieldStopG, maxYieldStopG);
            const float tightLo = std::clamp(safeHint * effMinM, minYieldStopG, maxYieldStopG);
            const float tightHi = std::clamp(safeHint * effMaxM, minYieldStopG, maxYieldStopG);
            if (tightHi > tightLo) {
                yLoF = std::max(yLoF, tightLo);
                yHiF = std::min(yHiF, tightHi);
                if (yHiF <= yLoF) {
                    yHiF = std::min(maxYieldStopG, yLoF + 1.0f);
                }
            }
        }
    }
    const double safeY =
        std::clamp(static_cast<double>(yLoF) + 0.5 * (aY + 1.0) * (static_cast<double>(yHiF) - static_cast<double>(yLoF)),
                   static_cast<double>(minYieldStopG), static_cast<double>(maxYieldStopG));

    // Single-mode override semantics: hold inactive ceiling open at pHi (Flow-Only) or qHi (Pressure-Only)
    // rather than zeroing; matches Python PolicySafetyConfig.decode_safe_dual_action bit-for-bit.
    const StylePumpMode prefMode = (stylePrior != nullptr) ? stylePrior->primaryPumpMode : StylePumpMode::Adaptive;
    PumpMode pumpMode = PumpMode::PRESSURE;
    if (prefMode == StylePumpMode::Flow) {
        pumpMode = PumpMode::FLOW;
        safeP = pHi;
    } else if (prefMode == StylePumpMode::Pressure) {
        pumpMode = PumpMode::PRESSURE;
        safeQ = qHi;
    } else {
        pumpMode = (aM > 0.0) ? PumpMode::FLOW : PumpMode::PRESSURE;
    }

    outCmd.pumpMode = pumpMode;
    outCmd.pressureTargetBar = static_cast<float>(safeP);
    outCmd.flowTargetMlS = static_cast<float>(safeQ);
    outCmd.yieldStopG = static_cast<float>(safeY);
    outCmd.fallbackUsed = false;
    outCmd.reason = "neubay_dual_limit";
    return true;
}

// ---------------------------------------------------------------------------
// Workspace & Physical Summary Helpers
// ---------------------------------------------------------------------------

void NeubayActorWorkspace::resizeFor(std::size_t obsDim, std::size_t rnnH, std::size_t mlpH, std::size_t fc1In) {
    obs.assign(obsDim, 0.0f);
    hidden.assign(rnnH, 0.0f);
    nextHidden.assign(rnnH, 0.0f);
    emb.assign(rnnH, 0.0f);
    gi.assign(3u * rnnH, 0.0f);
    gh.assign(3u * rnnH, 0.0f);
    headIn.assign(fc1In, 0.0f);
    u1.assign(mlpH, 0.0f);
    u2.assign(mlpH, 0.0f);
    rawAction.fill(0.0f);
}

void NeubayActorWorkspace::resetHidden() {
    std::fill(hidden.begin(), hidden.end(), 0.0f);
    std::fill(nextHidden.begin(), nextHidden.end(), 0.0f);
    rawAction.fill(0.0f);
}

float resolveTargetYieldHintG(bool isAdaptiveProfile, float profileVolumetricTargetG, float doseG,
                              const BrewStylePrior &stylePrior, float minYieldG, float maxYieldG) {
    const float safeMin = std::isfinite(minYieldG) ? minYieldG : 15.0f;
    const float safeMax = (std::isfinite(maxYieldG) && maxYieldG >= safeMin) ? maxYieldG : std::max(safeMin, 85.0f);
    if (!isAdaptiveProfile && std::isfinite(profileVolumetricTargetG) && profileVolumetricTargetG >= 10.0f) {
        return std::clamp(profileVolumetricTargetG, safeMin, safeMax);
    }
    const float safeDose = (std::isfinite(doseG) && doseG > 1.0f) ? doseG : 18.0f;
    return stylePrior.suggestedYieldG(safeDose, safeMin, safeMax);
}

InitialLiveTargets resolveInitialLiveTargets(bool isAdaptiveProfile, const BrewStylePrior &stylePrior,
                                             const PolicySafetyConfig &safetyConfig, PumpMode basePumpMode,
                                             float basePressureTargetBar, float baseFlowTargetMlS) {
    const BrewStylePrior safePrior = stylePrior.isValid() ? stylePrior : BrewStylePrior::openAdaptive();
    const PolicySafetyConfig safeCfg = safetyConfig.isValid() ? safetyConfig : PolicySafetyConfig{};

    float pLo = 0.0f, pHi = 0.0f, qLo = 0.0f, qHi = 0.0f;
    safeCfg.effectivePressureCorridor(&safePrior, pLo, pHi);
    safeCfg.effectiveFlowCorridor(&safePrior, qLo, qHi);

    InitialLiveTargets out;
    out.pressureTargetBar = std::clamp(safePrior.minPressureBar + 0.5f, pLo, pHi);
    out.flowTargetMlS = std::clamp(safePrior.maxFlowMlS * 0.6f, qLo, qHi);
    out.pumpMode = (safePrior.primaryPumpMode == StylePumpMode::Flow) ? PumpMode::FLOW : PumpMode::PRESSURE;

    if (!isAdaptiveProfile) {
        if (std::isfinite(basePressureTargetBar) && basePressureTargetBar > 0.0f) {
            out.pressureTargetBar = std::clamp(basePressureTargetBar, pLo, pHi);
        }
        if (std::isfinite(baseFlowTargetMlS) && baseFlowTargetMlS > 0.0f) {
            out.flowTargetMlS = std::clamp(baseFlowTargetMlS, qLo, qHi);
        }
        if (basePumpMode == PumpMode::PRESSURE || basePumpMode == PumpMode::FLOW) {
            out.pumpMode = basePumpMode;
        }
    }

    // Hold inactive ceiling open at qHi (Pressure-Only) or pHi (Flow-Only) from tick 0.
    if (safePrior.primaryPumpMode == StylePumpMode::Pressure) {
        out.pumpMode = PumpMode::PRESSURE;
        out.flowTargetMlS = qHi;
    } else if (safePrior.primaryPumpMode == StylePumpMode::Flow) {
        out.pumpMode = PumpMode::FLOW;
        out.pressureTargetBar = pHi;
    }
    return out;
}

bool shouldUseActorPreferenceHistory(bool hasMatchingBeanContext, bool cpboDialInActive, bool cpboLocallyConverged,
                                     bool tasteLearningEnabled) {
    if (!hasMatchingBeanContext) {
        return false;
    }
    if (cpboDialInActive) {
        return cpboLocallyConverged;
    }
    return cpboLocallyConverged || tasteLearningEnabled;
}

bool extractShotPhysicalSummary8d(const RewardShotFeatures22 &features,
                                  std::array<float, HISTORY_PHYS_SUMMARY_DIM> &outSummary) {
    for (float v : features) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    outSummary = {
        static_cast<float>(std::clamp((static_cast<double>(features[0]) - 2.0) / 1.5, -2.5, 4.0)),
        static_cast<float>(std::clamp((static_cast<double>(features[2]) - 30.0) / 15.0, -2.5, 4.0)),
        static_cast<float>(std::clamp(static_cast<double>(features[4]) / 2.5, 0.0, 4.0)),
        static_cast<float>(std::clamp(static_cast<double>(features[9]) / 10.0, 0.0, 1.5)),
        static_cast<float>(std::clamp(static_cast<double>(features[10]) / 10.0, 0.0, 1.5)),
        static_cast<float>(std::clamp(static_cast<double>(features[11]) / 5.0, -2.0, 2.0)),
        static_cast<float>(std::clamp(static_cast<double>(features[14]) / 2.0, 0.0, 3.0)),
        static_cast<float>(std::clamp(static_cast<double>(features[19]), 0.0, 1.0)),
    };
    return true;
}

// ---------------------------------------------------------------------------
// NeubayActorRuntime
// ---------------------------------------------------------------------------

bool NeubayActorRuntime::readWeightMatrix(const std::uint8_t *buf, std::size_t size, std::size_t &offset,
                                          WeightMatrix &dst, std::size_t rows, std::size_t cols, bool useInt8) {
    dst.clear();
    if (rows == 0u || cols == 0u || rows > (size / cols + 1u)) {
        return false;
    }
    const std::size_t count = rows * cols;
    if (!useInt8) {
        if (!actorReadF32VecLE(buf, size, offset, dst.f32, count)) {
            dst.clear();
            return false;
        }
        dst.rows = rows;
        dst.cols = cols;
        dst.isInt8 = false;
        return true;
    }

    if (!actorReadF32VecLE(buf, size, offset, dst.scales, rows)) {
        dst.clear();
        return false;
    }
    for (float s : dst.scales) {
        if (!std::isfinite(s) || s < 0.0f || s > MAX_INT8_ROW_SCALE) {
            dst.clear();
            return false;
        }
    }
    if (count > size - offset) {
        dst.clear();
        return false;
    }
    dst.i8.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::int8_t q = static_cast<std::int8_t>(buf[offset + i]);
        if (q < -127) {
            dst.clear();
            return false; // Reject asymmetric -128 under symmetric [-127, +127] zero-trust invariant.
        }
        dst.i8[i] = q;
    }
    offset += count;
    dst.rows = rows;
    dst.cols = cols;
    dst.isInt8 = true;
    return true;
}

void NeubayActorRuntime::linearForwardF32(const float *x, const WeightMatrix &w, const float *b, float *y) {
    const std::size_t outDim = w.rows;
    const std::size_t inDim = w.cols;
    if (!w.isInt8) {
        for (std::size_t o = 0; o < outDim; ++o) {
            const float *row = w.f32.data() + o * inDim;
            float acc = b[o];
            for (std::size_t i = 0; i < inDim; ++i) {
                acc += x[i] * row[i];
            }
            y[o] = acc;
        }
        return;
    }
    for (std::size_t o = 0; o < outDim; ++o) {
        const std::int8_t *row = w.i8.data() + o * inDim;
        float acc = 0.0f;
        for (std::size_t i = 0; i < inDim; ++i) {
            acc += x[i] * static_cast<float>(row[i]);
        }
        y[o] = b[o] + w.scales[o] * acc;
    }
}

double NeubayActorRuntime::dotRowF64(const WeightMatrix &w, std::size_t rowIdx, const double *x) {
    const std::size_t inDim = w.cols;
    if (!w.isInt8) {
        const float *row = w.f32.data() + rowIdx * inDim;
        double acc = 0.0;
        for (std::size_t i = 0; i < inDim; ++i) {
            acc += x[i] * static_cast<double>(row[i]);
        }
        return acc;
    }
    const std::int8_t *row = w.i8.data() + rowIdx * inDim;
    double acc = 0.0;
    for (std::size_t i = 0; i < inDim; ++i) {
        acc += x[i] * static_cast<double>(row[i]);
    }
    return static_cast<double>(w.scales[rowIdx]) * acc;
}

double NeubayActorRuntime::dotRowF64FromF32(const WeightMatrix &w, std::size_t rowIdx, const float *x) {
    const std::size_t inDim = w.cols;
    if (!w.isInt8) {
        const float *row = w.f32.data() + rowIdx * inDim;
        double acc = 0.0;
        for (std::size_t i = 0; i < inDim; ++i) {
            acc += static_cast<double>(x[i]) * static_cast<double>(row[i]);
        }
        return acc;
    }
    const std::int8_t *row = w.i8.data() + rowIdx * inDim;
    double acc = 0.0;
    for (std::size_t i = 0; i < inDim; ++i) {
        acc += static_cast<double>(x[i]) * static_cast<double>(row[i]);
    }
    return static_cast<double>(w.scales[rowIdx]) * acc;
}

void NeubayActorRuntime::clear() {
    loaded_ = false;
    quantizedInt8_ = false;
    obsDim_ = 0;
    h3EmbDim_ = 0;
    rnnHiddenDim_ = 0;
    mlpHiddenDim_ = 0;
    actionDim_ = 0;
    liveObsDim_ = 0;
    fc1InDim_ = 0;
    skipBeanContext_ = false;
    dualLimit_ = false;
    historyEncodingMode_ = HistoryEncodingMode::LegacyMeanDiff;
    historyEncoderType_ = HistoryEncoderType::H3V2;
    historySetHiddenDim_ = 0;
    historySetOutDim_ = 0;
    pairFeatureDim_ = 0;
    worldModelEnsembleSize_ = 0;
    trainingSteps_ = 0;
    safetyConfig_ = PolicySafetyConfig{};

    encInW_.clear();
    encInB_.clear();
    encLnW_.clear();
    encLnB_.clear();
    gruWIh_.clear();
    gruBIh_.clear();
    gruWHh_.clear();
    gruBHh_.clear();
    fc1W_.clear();
    fc1B_.clear();
    ln1W_.clear();
    ln1B_.clear();
    fc2W_.clear();
    fc2B_.clear();
    ln2W_.clear();
    ln2B_.clear();
    muW_.clear();
    muB_.clear();

    histFc1W_.clear();
    histFc1B_.clear();
    histLn1W_.clear();
    histLn1B_.clear();
    histValW_.clear();
    histValB_.clear();
    histAttnW_.clear();
    histAttnB_.clear();
    histPoolW_.clear();
    histPoolB_.clear();
    histPoolLnW_.clear();
    histPoolLnB_.clear();
}

bool NeubayActorRuntime::loadFromBinary(const std::uint8_t *data, std::size_t size, const std::uint8_t *publicKey,
                                        bool requireSignature) {
    clear();
    if (data == nullptr || size < BIN_HEADER_SIZE || size > MAX_ACTOR_BIN_BYTES) {
        return false;
    }

    std::size_t hdrOff = 0u;
    std::uint32_t magic = 0u, version = 0u, flags = 0u, payloadBytes = 0u, expectedCrc = 0u;
    if (!actorReadU32LE(data, size, hdrOff, magic) || !actorReadU32LE(data, size, hdrOff, version) ||
        !actorReadU32LE(data, size, hdrOff, flags) || !actorReadU32LE(data, size, hdrOff, payloadBytes) ||
        !actorReadU32LE(data, size, hdrOff, expectedCrc)) {
        return false;
    }

    if (magic != ACTOR_BIN_MAGIC || version != BIN_FORMAT_VERSION) {
        return false;
    }
    const std::uint32_t knownFlags = BIN_FLAG_SIGNED | ACTOR_FLAG_SKIP_BEAN_CONTEXT | ACTOR_FLAG_DUAL_LIMIT |
                                     ACTOR_FLAG_WINNER_SUMMARY | ACTOR_FLAG_DEEPSETS | ACTOR_FLAG_DEEPSETS_H3_ONLY |
                                     ACTOR_FLAG_INT8_PER_CHANNEL | ACTOR_FLAG_ENCODER_SEQUENCE_A3 |
                                     ACTOR_FLAG_DEEPSETS_DECONFOUNDED;
    if ((flags & ~knownFlags) != 0u) {
        return false;
    }
    const bool useInt8 = (flags & ACTOR_FLAG_INT8_PER_CHANNEL) != 0u;
    const HistoryEncoderType encType = ((flags & ACTOR_FLAG_ENCODER_SEQUENCE_A3) != 0u)
                                           ? HistoryEncoderType::SequenceRbRLA3
                                           : HistoryEncoderType::H3V2;
    const int histFlagCount = ((flags & ACTOR_FLAG_WINNER_SUMMARY) ? 1 : 0) +
                              ((flags & ACTOR_FLAG_DEEPSETS) ? 1 : 0) +
                              ((flags & ACTOR_FLAG_DEEPSETS_H3_ONLY) ? 1 : 0) +
                              ((flags & ACTOR_FLAG_DEEPSETS_DECONFOUNDED) ? 1 : 0);
    if (histFlagCount > 1) {
        return false;
    }

    const bool isSigned = (flags & BIN_FLAG_SIGNED) != 0u;
    if (requireSignature && !isSigned) {
        return false;
    }
    const std::size_t expectedTotal =
        BIN_HEADER_SIZE + static_cast<std::size_t>(payloadBytes) + (isSigned ? ED25519_SIGNATURE_BYTES : 0u);
    if (size != expectedTotal) {
        return false;
    }

    const std::uint8_t *payload = data + BIN_HEADER_SIZE;
    if (computeBinaryCrc32(payload, payloadBytes) != expectedCrc) {
        return false;
    }
    if (isSigned) {
        if (publicKey != nullptr) {
            const std::uint8_t *sig = data + BIN_HEADER_SIZE + payloadBytes;
            if (!ed25519Verify(publicKey, data, BIN_HEADER_SIZE + payloadBytes, sig)) {
                return false;
            }
        } else if (requireSignature) {
            return false;
        }
    }

    HistoryEncodingMode histMode = HistoryEncodingMode::LegacyMeanDiff;
    if ((flags & ACTOR_FLAG_DEEPSETS_DECONFOUNDED) != 0u) {
        histMode = HistoryEncodingMode::DeepSetsDeconfounded;
    } else if ((flags & ACTOR_FLAG_DEEPSETS_H3_ONLY) != 0u) {
        histMode = HistoryEncodingMode::DeepSetsH3Only;
    } else if ((flags & ACTOR_FLAG_DEEPSETS) != 0u) {
        histMode = HistoryEncodingMode::DeepSetsAttention;
    } else if ((flags & ACTOR_FLAG_WINNER_SUMMARY) != 0u) {
        histMode = HistoryEncodingMode::WinnerSummary;
    }
    const bool skipBean = (flags & ACTOR_FLAG_SKIP_BEAN_CONTEXT) != 0u;
    const bool dualLim = (flags & ACTOR_FLAG_DUAL_LIMIT) != 0u;

    // Parse 80-byte ACTOR_META_STRUCT: <6I10f4I
    std::size_t off = 0u;
    std::uint32_t obsD = 0u, embD = 0u, rnnH = 0u, mlpH = 0u, actD = 0u, liveD = 0u;
    PolicySafetyConfig sCfg{};
    std::uint32_t wmEns = 0u, trainSteps = 0u;
    if (!actorReadU32LE(payload, payloadBytes, off, obsD) || !actorReadU32LE(payload, payloadBytes, off, embD) ||
        !actorReadU32LE(payload, payloadBytes, off, rnnH) || !actorReadU32LE(payload, payloadBytes, off, mlpH) ||
        !actorReadU32LE(payload, payloadBytes, off, actD) || !actorReadU32LE(payload, payloadBytes, off, liveD) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.minPressureBar) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxPressureBar) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxPressureSlewBarS) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.minFlowMlS) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxFlowMlS) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxFlowSlewMlS2) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.minYieldStopG) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxYieldStopG) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.minYieldRatioMult) ||
        !actorReadF32LE(payload, payloadBytes, off, sCfg.maxYieldRatioMult) ||
        !actorReadU32LE(payload, payloadBytes, off, sCfg.minShotSteps) ||
        !actorReadU32LE(payload, payloadBytes, off, sCfg.maxShotSteps) ||
        !actorReadU32LE(payload, payloadBytes, off, wmEns) || !actorReadU32LE(payload, payloadBytes, off, trainSteps)) {
        return false;
    }

    const std::size_t expActD = dualLim ? DUAL_POLICY_ACTION_DIM : POLICY_ACTION_DIM;
    const std::size_t expLiveD = dualLim ? DUAL_POLICY_LIVE_OBS_DIM : POLICY_LIVE_OBS_DIM;
    if (actD != expActD || liveD != expLiveD || embD < 4u || embD > 256u || rnnH < 8u || rnnH > 512u || mlpH < 8u ||
        mlpH > 512u || obsD <= liveD || obsD > 1024u || !sCfg.isValid()) {
        return false;
    }

    const std::size_t beanDim = static_cast<std::size_t>(obsD - liveD);
    const std::size_t fc1In = skipBean ? (static_cast<std::size_t>(rnnH) + beanDim) : static_cast<std::size_t>(rnnH);

    // Read base 18 tensors in exact ACTOR_WEIGHT_ORDER (FP32 or per-channel INT8 2D matrices).
    if (!readWeightMatrix(payload, payloadBytes, off, encInW_, rnnH, obsD, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, encInB_, rnnH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, encLnW_, rnnH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, encLnB_, rnnH) ||
        !readWeightMatrix(payload, payloadBytes, off, gruWIh_, 3u * static_cast<std::size_t>(rnnH), rnnH, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, gruBIh_, 3u * static_cast<std::size_t>(rnnH)) ||
        !readWeightMatrix(payload, payloadBytes, off, gruWHh_, 3u * static_cast<std::size_t>(rnnH), rnnH, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, gruBHh_, 3u * static_cast<std::size_t>(rnnH)) ||
        !readWeightMatrix(payload, payloadBytes, off, fc1W_, mlpH, fc1In, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, fc1B_, mlpH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, ln1W_, mlpH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, ln1B_, mlpH) ||
        !readWeightMatrix(payload, payloadBytes, off, fc2W_, mlpH, mlpH, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, fc2B_, mlpH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, ln2W_, mlpH) ||
        !actorReadF32VecLE(payload, payloadBytes, off, ln2B_, mlpH) ||
        !readWeightMatrix(payload, payloadBytes, off, muW_, actD, mlpH, useInt8) ||
        !actorReadF32VecLE(payload, payloadBytes, off, muB_, actD)) {
        clear();
        return false;
    }

    std::size_t setH = 0u;
    std::size_t setO = 0u;
    std::size_t pairD = 0u;
    const bool hasSet =
        (histMode == HistoryEncodingMode::DeepSetsAttention || histMode == HistoryEncodingMode::DeepSetsH3Only ||
         histMode == HistoryEncodingMode::DeepSetsDeconfounded);
    if (hasSet) {
        std::uint32_t rawSetH = 0u, rawSetO = 0u;
        if (!actorReadU32LE(payload, payloadBytes, off, rawSetH) ||
            !actorReadU32LE(payload, payloadBytes, off, rawSetO)) {
            clear();
            return false;
        }
        if (rawSetH < 8u || rawSetH > 512u || rawSetO < 4u || rawSetO > 256u) {
            clear();
            return false;
        }
        setH = static_cast<std::size_t>(rawSetH);
        setO = static_cast<std::size_t>(rawSetO);
        pairD = expectedPairFeatureDim(embD, histMode);

        // Read 12 DeepSets tensors in exact ACTOR_HISTORY_SET_WEIGHT_ORDER.
        if (!readWeightMatrix(payload, payloadBytes, off, histFc1W_, setH, pairD, useInt8) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histFc1B_, setH) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histLn1W_, setH) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histLn1B_, setH) ||
            !readWeightMatrix(payload, payloadBytes, off, histValW_, setO, setH, useInt8) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histValB_, setO) ||
            !readWeightMatrix(payload, payloadBytes, off, histAttnW_, 1u, setH, useInt8) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histAttnB_, 1u) ||
            !readWeightMatrix(payload, payloadBytes, off, histPoolW_, setO, 2u * setO, useInt8) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histPoolB_, setO) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histPoolLnW_, setO) ||
            !actorReadF32VecLE(payload, payloadBytes, off, histPoolLnB_, setO)) {
            clear();
            return false;
        }
    }

    if (off != payloadBytes) {
        clear();
        return false; // Reject trailing unread bytes.
    }

    const std::size_t expBeanDim = expectedBeanContextDim(embD, dualLim, histMode, setO);
    if (obsD != expLiveD + expBeanDim) {
        clear();
        return false;
    }

    obsDim_ = obsD;
    h3EmbDim_ = embD;
    rnnHiddenDim_ = rnnH;
    mlpHiddenDim_ = mlpH;
    actionDim_ = actD;
    liveObsDim_ = liveD;
    fc1InDim_ = fc1In;
    skipBeanContext_ = skipBean;
    dualLimit_ = dualLim;
    historyEncodingMode_ = histMode;
    historyEncoderType_ = encType;
    historySetHiddenDim_ = setH;
    historySetOutDim_ = setO;
    pairFeatureDim_ = pairD;
    worldModelEnsembleSize_ = wmEns;
    trainingSteps_ = trainSteps;
    safetyConfig_ = sCfg;
    quantizedInt8_ = useInt8;
    loaded_ = true;
    return true;
}

bool NeubayActorRuntime::initWorkspace(NeubayActorWorkspace &workspace) const {
    if (!loaded_) {
        return false;
    }
    workspace.resizeFor(obsDim_, rnnHiddenDim_, mlpHiddenDim_, fc1InDim_);
    return true;
}

bool NeubayActorRuntime::encodeHistorySet(const std::vector<float> &pairFeatsFlat,
                                          const std::vector<float> &pairLogConf, std::size_t pairCount,
                                          std::vector<float> &outSetEmb) const {
    if (!loaded_ || !hasHistorySetEncoder()) {
        return false;
    }
    outSetEmb.assign(historySetOutDim_, 0.0f);
    if (pairCount == 0u) {
        return true;
    }
    if (pairFeatsFlat.size() != pairCount * pairFeatureDim_ || pairLogConf.size() != pairCount) {
        return false;
    }

    const std::size_t hs = historySetHiddenDim_;
    const std::size_t ds = historySetOutDim_;
    const std::size_t pIn = pairFeatureDim_;

    std::vector<double> vals(pairCount * ds, 0.0);
    std::vector<double> logits(pairCount, 0.0);
    std::vector<double> hRow(hs, 0.0);

    double maxLogit = -1e300;
    for (std::size_t n = 0; n < pairCount; ++n) {
        const float *pf = pairFeatsFlat.data() + n * pIn;
        for (std::size_t j = 0; j < hs; ++j) {
            hRow[j] = static_cast<double>(histFc1B_[j]) + dotRowF64FromF32(histFc1W_, j, pf);
        }
        layerNormLeakyReluInPlaceF64(hRow.data(), hs, histLn1W_.data(), histLn1B_.data());

        double *valOut = vals.data() + n * ds;
        for (std::size_t d = 0; d < ds; ++d) {
            valOut[d] = static_cast<double>(histValB_[d]) + dotRowF64(histValW_, d, hRow.data());
        }

        const double logit =
            static_cast<double>(histAttnB_[0]) + static_cast<double>(pairLogConf[n]) + dotRowF64(histAttnW_, 0u, hRow.data());
        logits[n] = logit;
        if (logit > maxLogit) {
            maxLogit = logit;
        }
    }

    double expSum = 0.0;
    std::vector<double> weights(pairCount, 0.0);
    for (std::size_t n = 0; n < pairCount; ++n) {
        weights[n] = std::exp(logits[n] - maxLogit);
        expSum += weights[n];
    }
    const double invExpSum = 1.0 / std::max(expSum, 1e-8);

    std::vector<double> pooled(2u * ds, 0.0);
    for (std::size_t d = 0; d < ds; ++d) {
        double zAttn = 0.0;
        double zMax = vals[d];
        for (std::size_t n = 0; n < pairCount; ++n) {
            const double v = vals[n * ds + d];
            zAttn += v * (weights[n] * invExpSum);
            if (v > zMax) {
                zMax = v;
            }
        }
        pooled[d] = zAttn;
        pooled[ds + d] = zMax;
    }

    std::vector<double> outD(ds, 0.0);
    for (std::size_t d = 0; d < ds; ++d) {
        outD[d] = static_cast<double>(histPoolB_[d]) + dotRowF64(histPoolW_, d, pooled.data());
    }
    layerNormLeakyReluInPlaceF64(outD.data(), ds, histPoolLnW_.data(), histPoolLnB_.data());

    for (std::size_t d = 0; d < ds; ++d) {
        if (!std::isfinite(outD[d])) {
            return false;
        }
        outSetEmb[d] = static_cast<float>(outD[d]);
    }
    return true;
}

bool NeubayActorRuntime::buildRuntimeBeanContext(const PreferenceH3Encoder &h3, const BeanPreferenceHistory &history,
                                                 float doseInG, float targetYieldHintG, float roastLevelCode,
                                                 const BrewStylePrior *stylePrior,
                                                 std::vector<float> &outBeanContext) const {
    if (!loaded_ || historyEncoderType_ != HistoryEncoderType::H3V2 || !h3.isLoaded() || h3.embDim() != h3EmbDim_) {
        return false;
    }
    if (!std::isfinite(doseInG) || !std::isfinite(targetYieldHintG) || !std::isfinite(roastLevelCode)) {
        return false;
    }
    const BrewStylePrior fallbackStyle = BrewStylePrior::openAdaptive();
    const BrewStylePrior *activeStyle = nullptr;
    if (dualLimit_) {
        activeStyle = (stylePrior != nullptr) ? stylePrior : &fallbackStyle;
        if (!activeStyle->isValid()) {
            return false;
        }
    }

    const float doseNorm = static_cast<float>(std::clamp((static_cast<double>(doseInG) - 18.0) / 4.0, -3.0, 3.0));
    const float yieldNorm =
        static_cast<float>(std::clamp((static_cast<double>(targetYieldHintG) - 36.0) / 18.0, -3.0, 3.0));
    const float roastNorm = (roastLevelCode >= 1.0f && roastLevelCode <= 5.0f)
                                ? static_cast<float>((static_cast<double>(roastLevelCode) - 3.0) / 2.0)
                                : 0.0f;

    const std::size_t expectedDim = beanContextDim();
    outBeanContext.assign(expectedDim, 0.0f);

    const std::size_t maxPairs = h3.maxHistoryPairs();
    const std::size_t startIdx = (history.comparisons.size() > maxPairs) ? (history.comparisons.size() - maxPairs) : 0u;
    const std::size_t nRecent = history.comparisons.size() - startIdx;
    const float histConf = (nRecent > 0u) ? static_cast<float>(static_cast<double>(nRecent) /
                                                               static_cast<double>(nRecent + 2u))
                                          : 0.0f;

    std::size_t cursor = 0u;
    outBeanContext[cursor++] = doseNorm;
    outBeanContext[cursor++] = yieldNorm;
    outBeanContext[cursor++] = roastNorm;
    outBeanContext[cursor++] = histConf;
    if (activeStyle != nullptr) {
        const auto sMeta = activeStyle->styleMetaFeatures();
        for (float v : sMeta) {
            outBeanContext[cursor++] = v;
        }
    }

    if (nRecent == 0u) {
        return true; // All remaining history and DeepSets dimensions stay exact 0.0f.
    }

    std::array<double, REWARD_FEATURE_DIM> xMeanStd{};
    bool hasMean = false;
    if (!h3.computeHistoryMeanStd(history, true, xMeanStd, hasMean)) {
        return false;
    }

    const bool isDeconf = (historyEncodingMode_ == HistoryEncodingMode::DeepSetsDeconfounded);
    const bool needPhys = (historyEncodingMode_ == HistoryEncodingMode::WinnerSummary ||
                           historyEncodingMode_ == HistoryEncodingMode::DeepSetsAttention || isDeconf);
    std::vector<std::array<float, HISTORY_PHYS_SUMMARY_DIM>> wPhysVec(nRecent);
    std::vector<std::array<float, HISTORY_PHYS_SUMMARY_DIM>> lPhysVec(nRecent);
    std::vector<float> dLgVec(nRecent, 0.0f);
    std::vector<float> absDLgVec(nRecent, 0.0f);
    std::vector<double> effConfVec(nRecent, 0.0);

    double confSum = 0.0;
    for (std::size_t idx = 0u; idx < nRecent; ++idx) {
        const auto &obs = history.comparisons[startIdx + idx];
        const float c = obs.confidence;
        if (!std::isfinite(c) || c <= 0.0f || c > 5.0f) {
            return false;
        }
        double ec = static_cast<double>(c);
        if (needPhys) {
            if (!extractShotPhysicalSummary8d(obs.winner, wPhysVec[idx]) ||
                !extractShotPhysicalSummary8d(obs.loser, lPhysVec[idx])) {
                return false;
            }
            if (isDeconf) {
                computePairDeltaLogG0(wPhysVec[idx], lPhysVec[idx], dLgVec[idx], absDLgVec[idx]);
                const double z = static_cast<double>(absDLgVec[idx]) / HISTORY_DECONFOUND_SIGMA_LOG_G0;
                ec *= HISTORY_DECONFOUND_MIN_WEIGHT + (1.0 - HISTORY_DECONFOUND_MIN_WEIGHT) * std::exp(-0.5 * z * z);
            }
        }
        effConfVec[idx] = ec;
        confSum += ec;
    }
    const double invConfSum = 1.0 / std::max(confSum, 1e-6);

    const std::size_t E = h3EmbDim_;
    std::vector<double> meanWinEmb(E, 0.0);
    std::vector<double> tasteDirEmb(E, 0.0);
    std::vector<double> embPos(E, 0.0);
    std::vector<double> embNeg(E, 0.0);
    std::array<double, HISTORY_PHYS_SUMMARY_DIM> winPhysMean{};
    std::array<double, HISTORY_SPLIT_MARGIN_DIM> physRepelLow{};
    std::array<double, HISTORY_SPLIT_MARGIN_DIM> physRepelHigh{};

    std::vector<float> pairFeatsFlat;
    std::vector<float> pairLogConf;
    if (hasHistorySetEncoder()) {
        pairFeatsFlat.reserve(nRecent * pairFeatureDim_);
        pairLogConf.reserve(nRecent);
    }

    std::array<double, REWARD_FEATURE_DIM> wStd{}, lStd{}, wRel{}, lRel{};
    std::vector<double> wEmb, lEmb;

    for (std::size_t idx = 0u; idx < nRecent; ++idx) {
        const auto &obs = history.comparisons[startIdx + idx];
        const double cw = effConfVec[idx] * invConfSum;

        if (!h3.standardize(obs.winner, wStd) || !h3.standardize(obs.loser, lStd)) {
            return false;
        }
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            wRel[i] = wStd[i] - xMeanStd[i];
            lRel[i] = lStd[i] - xMeanStd[i];
        }
        if (!h3.encode(wStd, wRel, wEmb) || !h3.encode(lStd, lRel, lEmb)) {
            return false;
        }

        for (std::size_t e = 0; e < E; ++e) {
            const double diff = wEmb[e] - lEmb[e];
            meanWinEmb[e] += wEmb[e] * cw;
            tasteDirEmb[e] += diff * cw;
            embPos[e] += std::max(0.0, diff) * cw;
            embNeg[e] += std::max(0.0, -diff) * cw;
        }

        if (needPhys) {
            const auto &wPhys = wPhysVec[idx];
            const auto &lPhys = lPhysVec[idx];
            for (std::size_t k = 0; k < HISTORY_PHYS_SUMMARY_DIM; ++k) {
                winPhysMean[k] += static_cast<double>(wPhys[k]) * cw;
            }
            for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
                const std::size_t kIdx = kSplitMarginPhysIdx[m];
                const double wk = static_cast<double>(wPhys[kIdx]);
                const double lk = static_cast<double>(lPhys[kIdx]);
                physRepelLow[m] += std::max(0.0, wk - lk) * cw;
                physRepelHigh[m] += std::max(0.0, lk - wk) * cw;
            }
        }

        if (hasHistorySetEncoder()) {
            const float logC =
                std::clamp(std::log(std::max(obs.confidence, 0.05f)), -3.0f, 2.0f);
            for (std::size_t e = 0; e < E; ++e) {
                pairFeatsFlat.push_back(static_cast<float>(std::clamp(wEmb[e], -6.0, 6.0)));
            }
            for (std::size_t e = 0; e < E; ++e) {
                pairFeatsFlat.push_back(static_cast<float>(std::clamp(lEmb[e], -6.0, 6.0)));
            }
            if (historyEncodingMode_ == HistoryEncodingMode::DeepSetsAttention || isDeconf) {
                for (float v : wPhysVec[idx]) {
                    pairFeatsFlat.push_back(v);
                }
                for (float v : lPhysVec[idx]) {
                    pairFeatsFlat.push_back(v);
                }
            }
            if (isDeconf) {
                pairFeatsFlat.push_back(dLgVec[idx]);
                pairFeatsFlat.push_back(absDLgVec[idx]);
            }
            pairFeatsFlat.push_back(logC);
            pairLogConf.push_back(logC);
        }
    }

    if (historyEncodingMode_ == HistoryEncodingMode::LegacyMeanDiff ||
        historyEncodingMode_ == HistoryEncodingMode::DeepSetsH3Only) {
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(meanWinEmb[e], -6.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(tasteDirEmb[e], -6.0, 6.0));
        }
    } else {
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(meanWinEmb[e], -6.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(embPos[e], 0.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(embNeg[e], 0.0, 6.0));
        }
        for (std::size_t k = 0; k < HISTORY_PHYS_SUMMARY_DIM; ++k) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(winPhysMean[k], -4.0, 4.0));
        }
        for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(physRepelLow[m], 0.0, 4.0));
        }
        for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(physRepelHigh[m], 0.0, 4.0));
        }
    }

    if (hasHistorySetEncoder()) {
        std::vector<float> setEmb;
        if (!encodeHistorySet(pairFeatsFlat, pairLogConf, nRecent, setEmb)) {
            return false;
        }
        for (float v : setEmb) {
            outBeanContext[cursor++] = v;
        }
    }

    return cursor == expectedDim;
}

bool NeubayActorRuntime::buildRuntimeBeanContextSequence(const SequenceRbRLEncoder &a3,
                                                         const SequencePrecomputedHistory &history, float doseInG,
                                                         float targetYieldHintG, float roastLevelCode,
                                                         const BrewStylePrior *stylePrior,
                                                         std::vector<float> &outBeanContext) const {
    if (!loaded_ || historyEncoderType_ != HistoryEncoderType::SequenceRbRLA3 || !a3.isLoaded() ||
        a3.embDim() != h3EmbDim_) {
        return false;
    }
    if (!std::isfinite(doseInG) || !std::isfinite(targetYieldHintG) || !std::isfinite(roastLevelCode)) {
        return false;
    }
    const BrewStylePrior fallbackStyle = BrewStylePrior::openAdaptive();
    const BrewStylePrior *activeStyle = nullptr;
    if (dualLimit_) {
        activeStyle = (stylePrior != nullptr) ? stylePrior : &fallbackStyle;
        if (!activeStyle->isValid()) {
            return false;
        }
    }

    const float doseNorm = static_cast<float>(std::clamp((static_cast<double>(doseInG) - 18.0) / 4.0, -3.0, 3.0));
    const float yieldNorm =
        static_cast<float>(std::clamp((static_cast<double>(targetYieldHintG) - 36.0) / 18.0, -3.0, 3.0));
    const float roastNorm = (roastLevelCode >= 1.0f && roastLevelCode <= 5.0f)
                                ? static_cast<float>((static_cast<double>(roastLevelCode) - 3.0) / 2.0)
                                : 0.0f;

    const std::size_t expectedDim = beanContextDim();
    outBeanContext.assign(expectedDim, 0.0f);

    const std::size_t maxPairs = a3.maxHistoryPairs();
    const std::size_t startIdx = (history.comparisons.size() > maxPairs) ? (history.comparisons.size() - maxPairs) : 0u;
    const std::size_t nRecent = history.comparisons.size() - startIdx;
    const float histConf = (nRecent > 0u) ? static_cast<float>(static_cast<double>(nRecent) /
                                                               static_cast<double>(nRecent + 2u))
                                          : 0.0f;

    std::size_t cursor = 0u;
    outBeanContext[cursor++] = doseNorm;
    outBeanContext[cursor++] = yieldNorm;
    outBeanContext[cursor++] = roastNorm;
    outBeanContext[cursor++] = histConf;
    if (activeStyle != nullptr) {
        const auto sMeta = activeStyle->styleMetaFeatures();
        for (float v : sMeta) {
            outBeanContext[cursor++] = v;
        }
    }

    if (nRecent == 0u) {
        return true;
    }

    std::vector<double> eMean;
    bool hasMean = false;
    if (!a3.computeHistoryMeanBaseEmb(history, eMean, hasMean)) {
        return false;
    }

    const bool isDeconf = (historyEncodingMode_ == HistoryEncodingMode::DeepSetsDeconfounded);
    const bool needPhys = (historyEncodingMode_ == HistoryEncodingMode::WinnerSummary ||
                           historyEncodingMode_ == HistoryEncodingMode::DeepSetsAttention || isDeconf);
    const std::size_t E = h3EmbDim_;
    std::vector<float> dLgVec(nRecent, 0.0f);
    std::vector<float> absDLgVec(nRecent, 0.0f);
    std::vector<double> effConfVec(nRecent, 0.0);

    double confSum = 0.0;
    for (std::size_t idx = 0u; idx < nRecent; ++idx) {
        const auto &obs = history.comparisons[startIdx + idx];
        if (!obs.winner.isValid(E) || !obs.loser.isValid(E)) {
            return false;
        }
        const float c = obs.confidence;
        if (!std::isfinite(c) || c <= 0.0f || c > 5.0f) {
            return false;
        }
        double ec = static_cast<double>(c);
        if (isDeconf) {
            computePairDeltaLogG0(obs.winner.phys8d, obs.loser.phys8d, dLgVec[idx], absDLgVec[idx]);
            const double z = static_cast<double>(absDLgVec[idx]) / HISTORY_DECONFOUND_SIGMA_LOG_G0;
            ec *= HISTORY_DECONFOUND_MIN_WEIGHT + (1.0 - HISTORY_DECONFOUND_MIN_WEIGHT) * std::exp(-0.5 * z * z);
        }
        effConfVec[idx] = ec;
        confSum += ec;
    }
    const double invConfSum = 1.0 / std::max(confSum, 1e-6);

    std::vector<double> meanWinEmb(E, 0.0);
    std::vector<double> tasteDirEmb(E, 0.0);
    std::vector<double> embPos(E, 0.0);
    std::vector<double> embNeg(E, 0.0);
    std::array<double, HISTORY_PHYS_SUMMARY_DIM> winPhysMean{};
    std::array<double, HISTORY_SPLIT_MARGIN_DIM> physRepelLow{};
    std::array<double, HISTORY_SPLIT_MARGIN_DIM> physRepelHigh{};

    std::vector<float> pairFeatsFlat;
    std::vector<float> pairLogConf;
    if (hasHistorySetEncoder()) {
        pairFeatsFlat.reserve(nRecent * pairFeatureDim_);
        pairLogConf.reserve(nRecent);
    }

    std::vector<double> wEmb, lEmb;
    for (std::size_t idx = 0u; idx < nRecent; ++idx) {
        const auto &obs = history.comparisons[startIdx + idx];
        const double cw = effConfVec[idx] * invConfSum;

        if (!a3.encodePhiFromBase(obs.winner.baseEmb.data(), hasMean ? eMean.data() : nullptr, wEmb) ||
            !a3.encodePhiFromBase(obs.loser.baseEmb.data(), hasMean ? eMean.data() : nullptr, lEmb)) {
            return false;
        }

        for (std::size_t e = 0; e < E; ++e) {
            const double diff = wEmb[e] - lEmb[e];
            meanWinEmb[e] += wEmb[e] * cw;
            tasteDirEmb[e] += diff * cw;
            embPos[e] += std::max(0.0, diff) * cw;
            embNeg[e] += std::max(0.0, -diff) * cw;
        }

        if (needPhys) {
            for (std::size_t k = 0; k < HISTORY_PHYS_SUMMARY_DIM; ++k) {
                winPhysMean[k] += static_cast<double>(obs.winner.phys8d[k]) * cw;
            }
            for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
                const std::size_t kIdx = kSplitMarginPhysIdx[m];
                const double wk = static_cast<double>(obs.winner.phys8d[kIdx]);
                const double lk = static_cast<double>(obs.loser.phys8d[kIdx]);
                physRepelLow[m] += std::max(0.0, wk - lk) * cw;
                physRepelHigh[m] += std::max(0.0, lk - wk) * cw;
            }
        }

        if (hasHistorySetEncoder()) {
            const float logC = std::clamp(std::log(std::max(obs.confidence, 0.05f)), -3.0f, 2.0f);
            for (std::size_t e = 0; e < E; ++e) {
                pairFeatsFlat.push_back(static_cast<float>(std::clamp(wEmb[e], -6.0, 6.0)));
            }
            for (std::size_t e = 0; e < E; ++e) {
                pairFeatsFlat.push_back(static_cast<float>(std::clamp(lEmb[e], -6.0, 6.0)));
            }
            if (historyEncodingMode_ == HistoryEncodingMode::DeepSetsAttention || isDeconf) {
                for (float v : obs.winner.phys8d) {
                    pairFeatsFlat.push_back(v);
                }
                for (float v : obs.loser.phys8d) {
                    pairFeatsFlat.push_back(v);
                }
            }
            if (isDeconf) {
                pairFeatsFlat.push_back(dLgVec[idx]);
                pairFeatsFlat.push_back(absDLgVec[idx]);
            }
            pairFeatsFlat.push_back(logC);
            pairLogConf.push_back(logC);
        }
    }

    if (historyEncodingMode_ == HistoryEncodingMode::LegacyMeanDiff ||
        historyEncodingMode_ == HistoryEncodingMode::DeepSetsH3Only) {
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(meanWinEmb[e], -6.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(tasteDirEmb[e], -6.0, 6.0));
        }
    } else {
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(meanWinEmb[e], -6.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(embPos[e], 0.0, 6.0));
        }
        for (std::size_t e = 0; e < E; ++e) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(embNeg[e], 0.0, 6.0));
        }
        for (std::size_t k = 0; k < HISTORY_PHYS_SUMMARY_DIM; ++k) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(winPhysMean[k], -4.0, 4.0));
        }
        for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(physRepelLow[m], 0.0, 4.0));
        }
        for (std::size_t m = 0; m < HISTORY_SPLIT_MARGIN_DIM; ++m) {
            outBeanContext[cursor++] = static_cast<float>(std::clamp(physRepelHigh[m], 0.0, 4.0));
        }
    }

    if (hasHistorySetEncoder()) {
        std::vector<float> setEmb;
        if (!encodeHistorySet(pairFeatsFlat, pairLogConf, nRecent, setEmb)) {
            return false;
        }
        for (float v : setEmb) {
            outBeanContext[cursor++] = v;
        }
    }

    return cursor == expectedDim;
}

bool NeubayActorRuntime::buildLiveObservation(const LivePolicyTelemetry &telemetry, const float *beanContext,
                                              std::size_t beanContextLen, NeubayActorWorkspace &workspace) const {
    if (!loaded_ || beanContext == nullptr || beanContextLen != beanContextDim() || workspace.obs.size() != obsDim_) {
        return false;
    }
    const float fields[] = {
        telemetry.pressureBar,    telemetry.pumpFlowMlS,       telemetry.beverageFlowGS,  telemetry.weightG,
        telemetry.waterPumpedMl,  telemetry.temperatureC,      telemetry.elapsedS,        telemetry.prevPressureTargetBar,
        telemetry.prevFlowTargetMlS, telemetry.prevYieldStopG, telemetry.targetYieldHintG,
    };
    for (float v : fields) {
        if (!std::isfinite(v)) {
            return false;
        }
    }

    float *obs = workspace.obs.data();
    obs[0] = telemetry.pressureBar / 10.0f;
    obs[1] = telemetry.pumpFlowMlS / 6.0f;
    obs[2] = telemetry.beverageFlowGS / 4.0f;
    obs[3] = telemetry.weightG / 50.0f;
    obs[4] = telemetry.waterPumpedMl / 60.0f;
    obs[5] = (telemetry.temperatureC - 90.0f) / 10.0f;
    obs[6] = telemetry.elapsedS / 60.0f;
    obs[7] = telemetry.prevPressureTargetBar / 10.0f;
    obs[8] = telemetry.prevYieldStopG / 50.0f;
    obs[9] = telemetry.weightG / std::max(telemetry.targetYieldHintG, 1.0f);
    if (dualLimit_) {
        obs[10] = telemetry.prevFlowTargetMlS / 6.0f;
        obs[11] = (telemetry.prevPumpMode == PumpMode::FLOW) ? 1.0f : 0.0f;
    }

    for (std::size_t i = 0; i < beanContextLen; ++i) {
        if (!std::isfinite(beanContext[i])) {
            return false;
        }
        obs[liveObsDim_ + i] = beanContext[i];
    }
    return true;
}

bool NeubayActorRuntime::stepRaw(NeubayActorWorkspace &workspace) const {
    if (!loaded_ || workspace.obs.size() != obsDim_ || workspace.hidden.size() != rnnHiddenDim_ ||
        workspace.nextHidden.size() != rnnHiddenDim_ || workspace.emb.size() != rnnHiddenDim_ ||
        workspace.gi.size() != 3u * rnnHiddenDim_ || workspace.gh.size() != 3u * rnnHiddenDim_ ||
        workspace.headIn.size() != fc1InDim_ || workspace.u1.size() != mlpHiddenDim_ ||
        workspace.u2.size() != mlpHiddenDim_) {
        return false;
    }
    for (float v : workspace.obs) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    for (float v : workspace.hidden) {
        if (!std::isfinite(v)) {
            return false;
        }
    }

    const std::size_t H = rnnHiddenDim_;
    const std::size_t M = mlpHiddenDim_;

    // 1. Input encoder: Linear(obsDim -> H) + LayerNorm + LeakyReLU(0.01)
    linearForwardF32(workspace.obs.data(), encInW_, encInB_.data(), workspace.emb.data());
    layerNormLeakyReluInPlaceF32(workspace.emb.data(), H, encLnW_.data(), encLnB_.data());

    // 2. GRU cell: r, z, n gates matching PyTorch nn.GRUCell gate order [r, z, n]
    linearForwardF32(workspace.emb.data(), gruWIh_, gruBIh_.data(), workspace.gi.data());
    linearForwardF32(workspace.hidden.data(), gruWHh_, gruBHh_.data(), workspace.gh.data());

    for (std::size_t i = 0; i < H; ++i) {
        const float r = sigmoidF32(workspace.gi[i] + workspace.gh[i]);
        const float z = sigmoidF32(workspace.gi[H + i] + workspace.gh[H + i]);
        const float n = std::tanh(workspace.gi[2u * H + i] + r * workspace.gh[2u * H + i]);
        const float hNext = (1.0f - z) * n + z * workspace.hidden[i];
        if (!std::isfinite(hNext)) {
            return false;
        }
        workspace.nextHidden[i] = hNext;
    }

    // 3. Policy head input (optional skip connection directly from bean_context)
    std::memcpy(workspace.headIn.data(), workspace.nextHidden.data(), H * sizeof(float));
    if (skipBeanContext_) {
        const std::size_t beanD = beanContextDim();
        std::memcpy(workspace.headIn.data() + H, workspace.obs.data() + liveObsDim_, beanD * sizeof(float));
    }

    // 4. Two-layer LayerNorm + LeakyReLU MLP + Tanh output head
    linearForwardF32(workspace.headIn.data(), fc1W_, fc1B_.data(), workspace.u1.data());
    layerNormLeakyReluInPlaceF32(workspace.u1.data(), M, ln1W_.data(), ln1B_.data());

    linearForwardF32(workspace.u1.data(), fc2W_, fc2B_.data(), workspace.u2.data());
    layerNormLeakyReluInPlaceF32(workspace.u2.data(), M, ln2W_.data(), ln2B_.data());

    std::array<float, DUAL_POLICY_ACTION_DIM> outAct{};
    linearForwardF32(workspace.u2.data(), muW_, muB_.data(), outAct.data());
    for (std::size_t a = 0; a < actionDim_; ++a) {
        const float v = std::tanh(outAct[a]);
        if (!std::isfinite(v)) {
            return false;
        }
        outAct[a] = v;
    }

    // Commit state atomically only after every output is verified finite.
    workspace.hidden.swap(workspace.nextHidden);
    workspace.rawAction = outAct;
    return true;
}

bool NeubayActorRuntime::actSafe(const LivePolicyTelemetry &telemetry, const float *beanContext,
                                 std::size_t beanContextLen, const BrewStylePrior *stylePrior,
                                 NeubayActorWorkspace &workspace, ControlCommand &outCmd, float dtS) const {
    return actSafeWithYieldCorridor(telemetry, beanContext, beanContextLen, stylePrior, -1.0f, -1.0f, workspace, outCmd,
                                    dtS);
}

bool NeubayActorRuntime::actSafeWithYieldCorridor(const LivePolicyTelemetry &telemetry, const float *beanContext,
                                                  std::size_t beanContextLen, const BrewStylePrior *stylePrior,
                                                  float overrideMinYieldMult, float overrideMaxYieldMult,
                                                  NeubayActorWorkspace &workspace, ControlCommand &outCmd,
                                                  float dtS) const {
    if (!buildLiveObservation(telemetry, beanContext, beanContextLen, workspace)) {
        return false;
    }
    if (!stepRaw(workspace)) {
        return false;
    }
    if (dualLimit_) {
        return safetyConfig_.decodeSafeDualActionWithYieldCorridor(
            workspace.rawAction.data(), telemetry.prevPressureTargetBar, telemetry.prevFlowTargetMlS,
            telemetry.targetYieldHintG, stylePrior, overrideMinYieldMult, overrideMaxYieldMult, outCmd, dtS);
    }
    return safetyConfig_.decodeSafeAction(workspace.rawAction.data(), telemetry.prevPressureTargetBar,
                                          telemetry.targetYieldHintG, outCmd, dtS);
}

bool loadVerifiedNeubayPair(const NeubayModelSource &actorOverride, const NeubayModelSource &actorBundled,
                            const NeubayModelSource &h3Override, const NeubayModelSource &h3Bundled,
                            NeubayActorRuntime &outActor, PreferenceH3Encoder &outH3,
                            NeubayPairLoadResult &outResult, const std::uint8_t *publicKey, bool requireSignature) {
    outActor.clear();
    outH3.clear();
    outResult = NeubayPairLoadResult{};

    auto tryLoadActor = [&](const NeubayModelSource &src, NeubayActorRuntime &dst) -> bool {
        return src.data != nullptr && src.size >= BIN_HEADER_SIZE &&
               dst.loadFromBinary(src.data, src.size, publicKey, requireSignature);
    };
    auto tryLoadH3 = [&](const NeubayModelSource &src, PreferenceH3Encoder &dst) -> bool {
        return src.data != nullptr && src.size >= BIN_HEADER_SIZE &&
               dst.loadFromBinary(src.data, src.size, publicKey, requireSignature);
    };

    NeubayActorRuntime candActor;
    PreferenceH3Encoder candH3;
    bool usedActOv = false;
    bool usedH3Ov = false;
    std::size_t actBytes = 0;
    std::size_t h3Bytes = 0;

    bool actOk = tryLoadActor(actorOverride, candActor);
    if (actOk) {
        usedActOv = true;
        actBytes = actorOverride.size;
    } else if (tryLoadActor(actorBundled, candActor)) {
        actOk = true;
        actBytes = actorBundled.size;
    }

    bool h3Ok = tryLoadH3(h3Override, candH3);
    if (h3Ok) {
        usedH3Ov = true;
        h3Bytes = h3Override.size;
    } else if (tryLoadH3(h3Bundled, candH3)) {
        h3Ok = true;
        h3Bytes = h3Bundled.size;
    }

    if (actOk && h3Ok && candActor.historyEncoderType() == HistoryEncoderType::H3V2 &&
        candActor.h3EmbDim() == candH3.embDim()) {
        outActor = std::move(candActor);
        outH3 = std::move(candH3);
        outResult.loaded = true;
        outResult.usedActorOverride = usedActOv;
        outResult.usedH3Override = usedH3Ov;
        outResult.usedSequenceA3 = false;
        outResult.activeActorBytes = actBytes;
        outResult.activeH3Bytes = h3Bytes;
        return true;
    }

    // If an override caused a dimension/type mismatch with its paired model, fall back atomically to the bundled pair.
    if ((usedActOv || usedH3Ov) && tryLoadActor(actorBundled, candActor) && tryLoadH3(h3Bundled, candH3) &&
        candActor.historyEncoderType() == HistoryEncoderType::H3V2 && candActor.h3EmbDim() == candH3.embDim()) {
        outActor = std::move(candActor);
        outH3 = std::move(candH3);
        outResult.loaded = true;
        outResult.usedActorOverride = false;
        outResult.usedH3Override = false;
        outResult.usedSequenceA3 = false;
        outResult.activeActorBytes = actorBundled.size;
        outResult.activeH3Bytes = h3Bundled.size;
        return true;
    }

    return false;
}

bool loadVerifiedNeubayWithEncoder(const NeubayModelSource &actorOverride, const NeubayModelSource &actorBundled,
                                   const NeubayModelSource &encoderOverride, const NeubayModelSource &encoderBundled,
                                   NeubayActorRuntime &outActor, PreferenceH3Encoder &outH3,
                                   SequenceRbRLEncoder &outA3, NeubayPairLoadResult &outResult,
                                   const std::uint8_t *publicKey, bool requireSignature) {
    outActor.clear();
    outH3.clear();
    outA3.clear();
    outResult = NeubayPairLoadResult{};

    auto readMagic = [](const NeubayModelSource &src) -> std::uint32_t {
        if (src.data == nullptr || src.size < BIN_HEADER_SIZE) {
            return 0u;
        }
        return static_cast<std::uint32_t>(src.data[0]) | (static_cast<std::uint32_t>(src.data[1]) << 8u) |
               (static_cast<std::uint32_t>(src.data[2]) << 16u) | (static_cast<std::uint32_t>(src.data[3]) << 24u);
    };

    auto tryPair = [&](const NeubayModelSource &actSrc, bool actIsOv, const NeubayModelSource &encSrc,
                       bool encIsOv) -> bool {
        if (actSrc.data == nullptr || actSrc.size < BIN_HEADER_SIZE || encSrc.data == nullptr ||
            encSrc.size < BIN_HEADER_SIZE) {
            return false;
        }
        NeubayActorRuntime candActor;
        if (!candActor.loadFromBinary(actSrc.data, actSrc.size, publicKey, requireSignature)) {
            return false;
        }
        const std::uint32_t encMagic = readMagic(encSrc);
        if (candActor.historyEncoderType() == HistoryEncoderType::SequenceRbRLA3) {
            if (encMagic != A3_BIN_MAGIC) {
                return false;
            }
            SequenceRbRLEncoder candA3;
            if (!candA3.loadFromBinary(encSrc.data, encSrc.size, publicKey, requireSignature) ||
                candA3.embDim() != candActor.h3EmbDim()) {
                return false;
            }
            outActor = std::move(candActor);
            outA3 = std::move(candA3);
            outH3.clear();
            outResult.loaded = true;
            outResult.usedActorOverride = actIsOv;
            outResult.usedH3Override = encIsOv;
            outResult.usedSequenceA3 = true;
            outResult.activeActorBytes = actSrc.size;
            outResult.activeH3Bytes = encSrc.size;
            return true;
        }
        if (encMagic != H3_BIN_MAGIC) {
            return false;
        }
        PreferenceH3Encoder candH3;
        if (!candH3.loadFromBinary(encSrc.data, encSrc.size, publicKey, requireSignature) ||
            candH3.embDim() != candActor.h3EmbDim()) {
            return false;
        }
        outActor = std::move(candActor);
        outH3 = std::move(candH3);
        outA3.clear();
        outResult.loaded = true;
        outResult.usedActorOverride = actIsOv;
        outResult.usedH3Override = encIsOv;
        outResult.usedSequenceA3 = false;
        outResult.activeActorBytes = actSrc.size;
        outResult.activeH3Bytes = encSrc.size;
        return true;
    };

    const bool hasActOv = actorOverride.data != nullptr && actorOverride.size > 0u;
    const bool hasEncOv = encoderOverride.data != nullptr && encoderOverride.size > 0u;

    // 1. If overrides are provided, prefer (override/override), then single-slot override with bundled peer.
    if (hasActOv && hasEncOv && tryPair(actorOverride, true, encoderOverride, true)) {
        return true;
    }
    if (hasActOv && tryPair(actorOverride, true, encoderBundled, false)) {
        return true;
    }
    if (hasEncOv && tryPair(actorBundled, false, encoderOverride, true)) {
        return true;
    }
    // 2. Atomic fallback to bundled firmware pair.
    return tryPair(actorBundled, false, encoderBundled, false);
}

} // namespace EspressoRL
