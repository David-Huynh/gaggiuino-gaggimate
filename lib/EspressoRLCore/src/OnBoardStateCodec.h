#ifndef ONBOARDSTATECODEC_H
#define ONBOARDSTATECODEC_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace OnBoardStateCodec {

constexpr std::uint32_t MAGIC = 0x314C5245u; // "ERL1"
constexpr std::uint16_t MIN_SUPPORTED_FORMAT_VERSION = 5u;
constexpr std::uint16_t FORMAT_VERSION = 10u; // V10: persists flowCapSaturatedFrac per shot for Flow-Mode cap feedback
constexpr std::size_t HEADER_SIZE = 16;
constexpr std::size_t MAX_ENCODED_BYTES = 64u * 1024u;
constexpr std::size_t MAX_POINTS = 40;
constexpr std::size_t MAX_COMPARISONS = 48;
constexpr std::size_t MAX_UNIFIED_REQUESTED_INTENTS = 16;
constexpr std::size_t MAX_STRING_LEN = 256;
constexpr std::size_t TASTE_TARGET_COUNT = 14;
constexpr std::size_t PHI0_DIM = 9;
constexpr std::size_t REWARD_FEAT_DIM = 22;
constexpr std::size_t A3_EMB_DIM = 32;
constexpr std::size_t A3_PHYS_DIM = 8;

struct PersistedPoint {
    std::string shotId;
    double grindSteps = 0.0;
    double doseG = 18.0;
    double targetYieldG = 36.0;
    double beverageOutG = 0.0;
    std::array<double, 3> normX{0.5, 0.5, 0.5};
    std::array<double, PHI0_DIM> phi0{};
    bool hasObservedConductance = false;
    double observedConductance = 0.0;
    bool hasRewardFeatures = false;
    std::array<float, REWARD_FEAT_DIM> rewardFeatures{};
    bool recipeConfirmedForCpbo = true;
    bool hasA3Embedding = false;
    std::array<float, A3_EMB_DIM> a3BaseEmb{};
    std::array<float, A3_PHYS_DIM> a3Phys8d{};
    std::int64_t timestampS = 0;
    bool hasObservedLogG0 = false;
    double observedLogG0 = -0.25;
    // V8 realized extraction telemetry for UnifiedStackelbergController
    float realizedPeakPressureBar = 9.0f;
    float realizedFlowModeFrac = 0.0f;
    float shotTimeS = 28.0f;
    bool timedOut = false;
    // V9 zero-trust applied envelope telemetry for UnifiedStackelbergController
    bool hasAppliedTargetRatio = false;
    float appliedTargetRatio = 2.0f;
    bool hasAppliedMaxPressureBar = false;
    float appliedMaxPressureBar = 9.0f;
    // V10 Flow-Mode pressure-cap saturation telemetry
    float flowCapSaturatedFrac = 0.0f;
};

struct PersistedComparison {
    std::uint16_t newIndex = 0;
    std::uint16_t anchorIndex = 0;
    std::uint8_t label = 1; // 0=NEW_BETTER, 1=TIE, 2=ANCHOR_BETTER
    bool forActorHistory = false;
};

struct PersistedRecommendation {
    std::string recommendationId;
    std::string sourceShotId;
    std::string comparisonAnchorShotId;
    std::string reason;
    std::int64_t createdAt = 0;
    std::int64_t updatedAt = 0;
    std::uint8_t mode = 0;   // 0=CpboBestIncumbent, 1=RestoreBest
    std::uint8_t status = 0; // 0=Pending, 1=Shown, 2=Accepted, 3=Ignored
    float grindDeltaStepsFromCurrent = 0.0f;
    float projectedRelativeStepFromReference = 0.0f;
    float nextDoseG = 18.0f;
    float targetYieldG = 36.0f;
    float targetRatio = 2.0f;
    float confidence = 0.0f;
    bool preferenceFeedbackRequired = true;
};

struct PersistedState {
    std::string activeContextKey;
    std::string optimizationRunId;
    std::string activeBeanContextId;
    std::string activeGrinderContextId;
    std::string activeProfileId;
    std::string activeProfileLabel;
    std::string activeRawProfileHash;

    std::uint8_t controlMode = 0;   // 0=neubay_rl_2d (legacy byte 1 also maps to 2D)
    std::uint8_t tasteGoalMode = 0; // 0=Balanced, 1=Custom
    std::array<std::uint8_t, TASTE_TARGET_COUNT> tasteGoalTargets{};

    bool hasLastShotRecipe = false;
    float lastShotHydraulicGrindSteps = 0.0f;
    float lastShotDoseG = 18.0f;

    std::array<double, 3> trustCenter{0.5, 0.5, 0.5};
    double trustLength = 0.45;
    std::int32_t trustSuccesses = 0;
    std::int32_t trustFailures = 0;
    bool trustConverged = false;
    std::uint8_t trustLastAction = 0;

    bool hasBestPoint = false;
    std::uint16_t bestPointIndex = 0;
    std::int32_t localShotCount = 0;
    std::string lastShotId;
    std::int64_t lastShotAt = 0;
    float lastShotTimeS = 0.0f;
    float lastShotBeverageOutG = 0.0f;
    float lastShotTargetYieldG = 0.0f;
    std::string lastRecommendationId;
    std::int64_t lastRecommendationAt = 0;

    std::vector<PersistedPoint> points;
    std::vector<PersistedComparison> comparisons;

    bool hasLatestRecommendation = false;
    PersistedRecommendation latestRecommendation;

    // V8 Unified Switching-Cost Stackelberg active live intent + hysteresis memory
    bool hasActiveUnifiedIntent = false;
    float unifiedIntentRatio = 2.0f;
    float unifiedIntentMaxPressureBar = 9.0f;
    float unifiedIntentFlowModeBias = 0.45f;
    float unifiedIntentTemperatureC = 92.5f;
    float unifiedYieldMinMult = 0.88f;
    float unifiedYieldMaxMult = 1.12f;
    std::uint8_t unifiedLastAxis = 1u; // 0=HardwareGrindDose, 1=ProfileIntent
    bool unifiedLastHwMoveLost = false;
    bool unifiedPendingPostUnlock = false;
    std::int8_t unifiedPendingUnlockDirection = 0; // V9: -1=coarsen, 0=none, +1=fine_up
    std::int32_t unifiedPostUnlockEuboRemaining = 0;
    std::int32_t unifiedShotsSinceIncumbentChange = 0;
    std::vector<std::array<float, 2>> unifiedRequestedIntents; // [ratio, maxP] at current hardware setting
};

inline std::uint32_t crc32(const std::uint8_t *data, std::size_t len) {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

namespace detail {

template <typename T> inline void appendPod(std::vector<std::uint8_t> &buf, T value) {
    const std::size_t offset = buf.size();
    buf.resize(offset + sizeof(T));
    std::memcpy(buf.data() + offset, &value, sizeof(T));
}

inline bool appendString(std::vector<std::uint8_t> &buf, const std::string &s) {
    if (s.size() > MAX_STRING_LEN) {
        return false;
    }
    appendPod<std::uint16_t>(buf, static_cast<std::uint16_t>(s.size()));
    if (!s.empty()) {
        const std::size_t offset = buf.size();
        buf.resize(offset + s.size());
        std::memcpy(buf.data() + offset, s.data(), s.size());
    }
    return true;
}

struct Reader {
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;
    std::size_t pos = 0;

    std::size_t remaining() const { return (pos <= size) ? (size - pos) : 0; }

    template <typename T> bool readPod(T &out) {
        if (remaining() < sizeof(T)) {
            return false;
        }
        std::memcpy(&out, data + pos, sizeof(T));
        pos += sizeof(T);
        return true;
    }

    bool readString(std::string &out) {
        std::uint16_t len = 0;
        if (!readPod(len) || len > MAX_STRING_LEN || remaining() < len) {
            return false;
        }
        out.assign(reinterpret_cast<const char *>(data + pos), len);
        pos += len;
        return true;
    }
};

inline bool validateState(const PersistedState &st) {
    if (st.points.size() > MAX_POINTS || st.comparisons.size() > MAX_COMPARISONS) {
        return false;
    }
    if (st.controlMode > 1u || st.tasteGoalMode > 1u) {
        return false;
    }
    for (std::uint8_t v : st.tasteGoalTargets) {
        if (v > 3u) {
            return false;
        }
    }
    if (!std::isfinite(st.lastShotHydraulicGrindSteps) || !std::isfinite(st.lastShotDoseG) ||
        !std::isfinite(st.trustLength) || st.trustLength <= 0.0 || st.trustLength > 4.0) {
        return false;
    }
    for (double v : st.trustCenter) {
        if (!std::isfinite(v) || v < -0.01 || v > 1.01) {
            return false;
        }
    }
    if (st.hasBestPoint && st.bestPointIndex >= st.points.size()) {
        return false;
    }
    for (const auto &pt : st.points) {
        if (!std::isfinite(pt.grindSteps) || !std::isfinite(pt.doseG) || pt.doseG <= 0.0 ||
            !std::isfinite(pt.targetYieldG) || pt.targetYieldG <= 0.0 || !std::isfinite(pt.beverageOutG) ||
            pt.beverageOutG < 0.0) {
            return false;
        }
        for (double v : pt.normX) {
            if (!std::isfinite(v)) {
                return false;
            }
        }
        for (double v : pt.phi0) {
            if (!std::isfinite(v)) {
                return false;
            }
        }
        if (pt.hasObservedConductance &&
            (!std::isfinite(pt.observedConductance) || pt.observedConductance <= 0.0 || pt.observedConductance > 20.0)) {
            return false;
        }
        if (pt.hasRewardFeatures) {
            for (float f : pt.rewardFeatures) {
                if (!std::isfinite(f)) {
                    return false;
                }
            }
        }
        if (pt.hasA3Embedding) {
            for (float f : pt.a3BaseEmb) {
                if (!std::isfinite(f)) {
                    return false;
                }
            }
            for (float f : pt.a3Phys8d) {
                if (!std::isfinite(f)) {
                    return false;
                }
            }
        }
        if (pt.hasObservedLogG0 &&
            (!std::isfinite(pt.observedLogG0) || pt.observedLogG0 < -3.0 || pt.observedLogG0 > 3.5)) {
            return false;
        }
        if (!std::isfinite(pt.realizedPeakPressureBar) || pt.realizedPeakPressureBar < 0.0f ||
            pt.realizedPeakPressureBar > 14.0f || !std::isfinite(pt.realizedFlowModeFrac) ||
            pt.realizedFlowModeFrac < 0.0f || pt.realizedFlowModeFrac > 1.0f || !std::isfinite(pt.flowCapSaturatedFrac) ||
            pt.flowCapSaturatedFrac < 0.0f || pt.flowCapSaturatedFrac > 1.0f || !std::isfinite(pt.shotTimeS) ||
            pt.shotTimeS < 0.0f || pt.shotTimeS > 240.0f) {
            return false;
        }
        if (pt.hasAppliedTargetRatio &&
            (!std::isfinite(pt.appliedTargetRatio) || pt.appliedTargetRatio < 0.4f || pt.appliedTargetRatio > 8.0f)) {
            return false;
        }
        if (pt.hasAppliedMaxPressureBar && (!std::isfinite(pt.appliedMaxPressureBar) ||
                                            pt.appliedMaxPressureBar < 0.5f || pt.appliedMaxPressureBar > 13.0f)) {
            return false;
        }
    }
    if (st.unifiedLastAxis > 1u || st.unifiedPendingUnlockDirection < -1 || st.unifiedPendingUnlockDirection > 1 ||
        st.unifiedPostUnlockEuboRemaining < 0 || st.unifiedPostUnlockEuboRemaining > 16 ||
        st.unifiedShotsSinceIncumbentChange < 0 || st.unifiedRequestedIntents.size() > MAX_UNIFIED_REQUESTED_INTENTS) {
        return false;
    }
    if (st.hasActiveUnifiedIntent) {
        if (!std::isfinite(st.unifiedIntentRatio) || st.unifiedIntentRatio < 1.2f || st.unifiedIntentRatio > 4.2f ||
            !std::isfinite(st.unifiedIntentMaxPressureBar) || st.unifiedIntentMaxPressureBar < 1.5f ||
            st.unifiedIntentMaxPressureBar > 10.5f || !std::isfinite(st.unifiedIntentFlowModeBias) ||
            st.unifiedIntentFlowModeBias < 0.0f || st.unifiedIntentFlowModeBias > 1.0f ||
            !std::isfinite(st.unifiedIntentTemperatureC) || st.unifiedIntentTemperatureC < 80.0f ||
            st.unifiedIntentTemperatureC > 100.0f || !std::isfinite(st.unifiedYieldMinMult) ||
            !std::isfinite(st.unifiedYieldMaxMult) || st.unifiedYieldMinMult < 0.4f ||
            st.unifiedYieldMaxMult > 2.2f || st.unifiedYieldMaxMult <= st.unifiedYieldMinMult) {
            return false;
        }
    }
    for (const auto &req : st.unifiedRequestedIntents) {
        if (!std::isfinite(req[0]) || !std::isfinite(req[1]) || req[0] < 1.0f || req[0] > 5.0f || req[1] < 1.0f ||
            req[1] > 12.0f) {
            return false;
        }
    }
    for (const auto &cmp : st.comparisons) {
        if (cmp.newIndex >= st.points.size() || cmp.anchorIndex >= st.points.size() || cmp.newIndex == cmp.anchorIndex ||
            cmp.label > 2u) {
            return false;
        }
    }
    if (st.hasLatestRecommendation) {
        const auto &r = st.latestRecommendation;
        if (r.recommendationId.empty() || r.mode > 1u || r.status > 3u ||
            !std::isfinite(r.grindDeltaStepsFromCurrent) || !std::isfinite(r.projectedRelativeStepFromReference) ||
            !std::isfinite(r.nextDoseG) || r.nextDoseG <= 0.0f || !std::isfinite(r.targetYieldG) ||
            r.targetYieldG <= 0.0f || !std::isfinite(r.targetRatio) || r.targetRatio <= 0.0f ||
            !std::isfinite(r.confidence) || r.confidence < 0.0f || r.confidence > 1.0f) {
            return false;
        }
    }
    return true;
}

} // namespace detail

inline bool encode(const PersistedState &st, std::vector<std::uint8_t> &outBytes) {
    outBytes.clear();
    if (!detail::validateState(st)) {
        return false;
    }

    std::vector<std::uint8_t> payload;
    payload.reserve(4096);

    if (!detail::appendString(payload, st.activeContextKey) || !detail::appendString(payload, st.optimizationRunId) ||
        !detail::appendString(payload, st.activeBeanContextId) ||
        !detail::appendString(payload, st.activeGrinderContextId) ||
        !detail::appendString(payload, st.activeProfileId) || !detail::appendString(payload, st.activeProfileLabel) ||
        !detail::appendString(payload, st.activeRawProfileHash)) {
        return false;
    }

    detail::appendPod<std::uint8_t>(payload, st.controlMode);
    detail::appendPod<std::uint8_t>(payload, st.tasteGoalMode);
    for (std::uint8_t t : st.tasteGoalTargets) {
        detail::appendPod<std::uint8_t>(payload, t);
    }

    detail::appendPod<std::uint8_t>(payload, st.hasLastShotRecipe ? 1u : 0u);
    detail::appendPod<float>(payload, st.lastShotHydraulicGrindSteps);
    detail::appendPod<float>(payload, st.lastShotDoseG);

    for (double v : st.trustCenter) {
        detail::appendPod<double>(payload, v);
    }
    detail::appendPod<double>(payload, st.trustLength);
    detail::appendPod<std::int32_t>(payload, st.trustSuccesses);
    detail::appendPod<std::int32_t>(payload, st.trustFailures);
    detail::appendPod<std::uint8_t>(payload, st.trustConverged ? 1u : 0u);
    detail::appendPod<std::uint8_t>(payload, st.trustLastAction);

    detail::appendPod<std::uint8_t>(payload, st.hasBestPoint ? 1u : 0u);
    detail::appendPod<std::uint16_t>(payload, st.bestPointIndex);
    detail::appendPod<std::int32_t>(payload, st.localShotCount);
    if (!detail::appendString(payload, st.lastShotId)) {
        return false;
    }
    detail::appendPod<std::int64_t>(payload, st.lastShotAt);
    detail::appendPod<float>(payload, st.lastShotTimeS);
    detail::appendPod<float>(payload, st.lastShotBeverageOutG);
    detail::appendPod<float>(payload, st.lastShotTargetYieldG);
    if (!detail::appendString(payload, st.lastRecommendationId)) {
        return false;
    }
    detail::appendPod<std::int64_t>(payload, st.lastRecommendationAt);

    detail::appendPod<std::uint16_t>(payload, static_cast<std::uint16_t>(st.points.size()));
    for (const auto &pt : st.points) {
        if (!detail::appendString(payload, pt.shotId)) {
            return false;
        }
        detail::appendPod<double>(payload, pt.grindSteps);
        detail::appendPod<double>(payload, pt.doseG);
        detail::appendPod<double>(payload, pt.targetYieldG);
        detail::appendPod<double>(payload, pt.beverageOutG);
        for (double v : pt.normX) {
            detail::appendPod<double>(payload, v);
        }
        for (double v : pt.phi0) {
            detail::appendPod<double>(payload, v);
        }
        detail::appendPod<std::uint8_t>(payload, pt.hasObservedConductance ? 1u : 0u);
        detail::appendPod<double>(payload, pt.observedConductance);
        detail::appendPod<std::uint8_t>(payload, pt.hasRewardFeatures ? 1u : 0u);
        if (pt.hasRewardFeatures) {
            for (float f : pt.rewardFeatures) {
                detail::appendPod<float>(payload, f);
            }
        }
        detail::appendPod<std::uint8_t>(payload, pt.recipeConfirmedForCpbo ? 1u : 0u);
        detail::appendPod<std::uint8_t>(payload, pt.hasA3Embedding ? 1u : 0u);
        if (pt.hasA3Embedding) {
            for (float f : pt.a3BaseEmb) {
                detail::appendPod<float>(payload, f);
            }
            for (float f : pt.a3Phys8d) {
                detail::appendPod<float>(payload, f);
            }
        }
        detail::appendPod<std::int64_t>(payload, pt.timestampS);
        detail::appendPod<std::uint8_t>(payload, pt.hasObservedLogG0 ? 1u : 0u);
        detail::appendPod<double>(payload, pt.observedLogG0);
        detail::appendPod<float>(payload, pt.realizedPeakPressureBar);
        detail::appendPod<float>(payload, pt.realizedFlowModeFrac);
        detail::appendPod<float>(payload, pt.shotTimeS);
        detail::appendPod<std::uint8_t>(payload, pt.timedOut ? 1u : 0u);
        detail::appendPod<std::uint8_t>(payload, pt.hasAppliedTargetRatio ? 1u : 0u);
        detail::appendPod<float>(payload, pt.appliedTargetRatio);
        detail::appendPod<std::uint8_t>(payload, pt.hasAppliedMaxPressureBar ? 1u : 0u);
        detail::appendPod<float>(payload, pt.appliedMaxPressureBar);
        detail::appendPod<float>(payload, pt.flowCapSaturatedFrac);
    }

    detail::appendPod<std::uint16_t>(payload, static_cast<std::uint16_t>(st.comparisons.size()));
    for (const auto &c : st.comparisons) {
        detail::appendPod<std::uint16_t>(payload, c.newIndex);
        detail::appendPod<std::uint16_t>(payload, c.anchorIndex);
        detail::appendPod<std::uint8_t>(payload, c.label);
        detail::appendPod<std::uint8_t>(payload, c.forActorHistory ? 1u : 0u);
    }

    detail::appendPod<std::uint8_t>(payload, st.hasLatestRecommendation ? 1u : 0u);
    if (st.hasLatestRecommendation) {
        const auto &r = st.latestRecommendation;
        if (!detail::appendString(payload, r.recommendationId) || !detail::appendString(payload, r.sourceShotId) ||
            !detail::appendString(payload, r.comparisonAnchorShotId) || !detail::appendString(payload, r.reason)) {
            return false;
        }
        detail::appendPod<std::int64_t>(payload, r.createdAt);
        detail::appendPod<std::int64_t>(payload, r.updatedAt);
        detail::appendPod<std::uint8_t>(payload, r.mode);
        detail::appendPod<std::uint8_t>(payload, r.status);
        detail::appendPod<float>(payload, r.grindDeltaStepsFromCurrent);
        detail::appendPod<float>(payload, r.projectedRelativeStepFromReference);
        detail::appendPod<float>(payload, r.nextDoseG);
        detail::appendPod<float>(payload, r.targetYieldG);
        detail::appendPod<float>(payload, r.targetRatio);
        detail::appendPod<float>(payload, r.confidence);
        detail::appendPod<std::uint8_t>(payload, r.preferenceFeedbackRequired ? 1u : 0u);
    }

    // V8 Unified Stackelberg active intent + replay hysteresis memory
    detail::appendPod<std::uint8_t>(payload, st.hasActiveUnifiedIntent ? 1u : 0u);
    detail::appendPod<float>(payload, st.unifiedIntentRatio);
    detail::appendPod<float>(payload, st.unifiedIntentMaxPressureBar);
    detail::appendPod<float>(payload, st.unifiedIntentFlowModeBias);
    detail::appendPod<float>(payload, st.unifiedIntentTemperatureC);
    detail::appendPod<float>(payload, st.unifiedYieldMinMult);
    detail::appendPod<float>(payload, st.unifiedYieldMaxMult);
    detail::appendPod<std::uint8_t>(payload, st.unifiedLastAxis);
    detail::appendPod<std::uint8_t>(payload, st.unifiedLastHwMoveLost ? 1u : 0u);
    detail::appendPod<std::uint8_t>(payload, st.unifiedPendingPostUnlock ? 1u : 0u);
    detail::appendPod<std::int32_t>(payload, st.unifiedPostUnlockEuboRemaining);
    detail::appendPod<std::int32_t>(payload, st.unifiedShotsSinceIncumbentChange);
    detail::appendPod<std::uint16_t>(payload, static_cast<std::uint16_t>(st.unifiedRequestedIntents.size()));
    for (const auto &req : st.unifiedRequestedIntents) {
        detail::appendPod<float>(payload, req[0]);
        detail::appendPod<float>(payload, req[1]);
    }
    detail::appendPod<std::int8_t>(payload, st.unifiedPendingUnlockDirection);

    if (HEADER_SIZE + payload.size() > MAX_ENCODED_BYTES) {
        return false;
    }

    const std::uint32_t checksum = crc32(payload.data(), payload.size());
    outBytes.reserve(HEADER_SIZE + payload.size());
    detail::appendPod<std::uint32_t>(outBytes, MAGIC);
    detail::appendPod<std::uint16_t>(outBytes, FORMAT_VERSION);
    detail::appendPod<std::uint16_t>(outBytes, 0u);
    detail::appendPod<std::uint32_t>(outBytes, static_cast<std::uint32_t>(payload.size()));
    detail::appendPod<std::uint32_t>(outBytes, checksum);
    outBytes.insert(outBytes.end(), payload.begin(), payload.end());
    return true;
}

inline bool decode(const std::uint8_t *data, std::size_t size, PersistedState &outState) {
    outState = PersistedState{};
    if (data == nullptr || size < HEADER_SIZE || size > MAX_ENCODED_BYTES) {
        return false;
    }

    detail::Reader rd{data, size, 0};
    std::uint32_t magic = 0;
    std::uint16_t version = 0;
    std::uint16_t flags = 0;
    std::uint32_t payloadLen = 0;
    std::uint32_t expectedCrc = 0;
    if (!rd.readPod(magic) || !rd.readPod(version) || !rd.readPod(flags) || !rd.readPod(payloadLen) ||
        !rd.readPod(expectedCrc)) {
        return false;
    }
    if (magic != MAGIC || version < MIN_SUPPORTED_FORMAT_VERSION || version > FORMAT_VERSION || flags != 0u ||
        payloadLen != size - HEADER_SIZE) {
        return false;
    }
    if (crc32(data + HEADER_SIZE, payloadLen) != expectedCrc) {
        return false;
    }

    PersistedState st;
    if (!rd.readString(st.activeContextKey) || !rd.readString(st.optimizationRunId) ||
        !rd.readString(st.activeBeanContextId) || !rd.readString(st.activeGrinderContextId) ||
        !rd.readString(st.activeProfileId) || !rd.readString(st.activeProfileLabel) ||
        !rd.readString(st.activeRawProfileHash)) {
        return false;
    }

    if (!rd.readPod(st.controlMode) || !rd.readPod(st.tasteGoalMode)) {
        return false;
    }
    for (std::uint8_t &t : st.tasteGoalTargets) {
        if (!rd.readPod(t)) {
            return false;
        }
    }

    std::uint8_t bFlag = 0;
    if (!rd.readPod(bFlag) || bFlag > 1u) {
        return false;
    }
    st.hasLastShotRecipe = (bFlag != 0u);
    if (!rd.readPod(st.lastShotHydraulicGrindSteps) || !rd.readPod(st.lastShotDoseG)) {
        return false;
    }

    for (double &v : st.trustCenter) {
        if (!rd.readPod(v)) {
            return false;
        }
    }
    if (!rd.readPod(st.trustLength) || !rd.readPod(st.trustSuccesses) || !rd.readPod(st.trustFailures) ||
        !rd.readPod(bFlag) || bFlag > 1u) {
        return false;
    }
    st.trustConverged = (bFlag != 0u);
    if (!rd.readPod(st.trustLastAction)) {
        return false;
    }

    if (!rd.readPod(bFlag) || bFlag > 1u) {
        return false;
    }
    st.hasBestPoint = (bFlag != 0u);
    if (!rd.readPod(st.bestPointIndex) || !rd.readPod(st.localShotCount) || !rd.readString(st.lastShotId) ||
        !rd.readPod(st.lastShotAt) || !rd.readPod(st.lastShotTimeS) || !rd.readPod(st.lastShotBeverageOutG) ||
        !rd.readPod(st.lastShotTargetYieldG) || !rd.readString(st.lastRecommendationId) ||
        !rd.readPod(st.lastRecommendationAt)) {
        return false;
    }

    std::uint16_t pointCount = 0;
    if (!rd.readPod(pointCount) || pointCount > MAX_POINTS) {
        return false;
    }
    st.points.resize(pointCount);
    for (std::uint16_t i = 0; i < pointCount; ++i) {
        auto &pt = st.points[i];
        if (!rd.readString(pt.shotId) || !rd.readPod(pt.grindSteps) || !rd.readPod(pt.doseG) ||
            !rd.readPod(pt.targetYieldG) || !rd.readPod(pt.beverageOutG)) {
            return false;
        }
        for (double &v : pt.normX) {
            if (!rd.readPod(v)) {
                return false;
            }
        }
        for (double &v : pt.phi0) {
            if (!rd.readPod(v)) {
                return false;
            }
        }
        if (!rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        pt.hasObservedConductance = (bFlag != 0u);
        if (!rd.readPod(pt.observedConductance) || !rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        pt.hasRewardFeatures = (bFlag != 0u);
        if (pt.hasRewardFeatures) {
            for (float &f : pt.rewardFeatures) {
                if (!rd.readPod(f)) {
                    return false;
                }
            }
        }
        if (!rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        pt.recipeConfirmedForCpbo = (bFlag != 0u);
        if (version >= 6u) {
            if (!rd.readPod(bFlag) || bFlag > 1u) {
                return false;
            }
            pt.hasA3Embedding = (bFlag != 0u);
            if (pt.hasA3Embedding) {
                for (float &f : pt.a3BaseEmb) {
                    if (!rd.readPod(f)) {
                        return false;
                    }
                }
                for (float &f : pt.a3Phys8d) {
                    if (!rd.readPod(f)) {
                        return false;
                    }
                }
            }
        } else {
            pt.hasA3Embedding = false;
        }
        if (version >= 7u) {
            if (!rd.readPod(pt.timestampS) || !rd.readPod(bFlag) || bFlag > 1u) {
                return false;
            }
            pt.hasObservedLogG0 = (bFlag != 0u);
            if (!rd.readPod(pt.observedLogG0)) {
                return false;
            }
        } else {
            pt.timestampS = 0;
            pt.hasObservedLogG0 = false;
            pt.observedLogG0 = -0.25;
        }
        if (version >= 8u) {
            if (!rd.readPod(pt.realizedPeakPressureBar) || !rd.readPod(pt.realizedFlowModeFrac) ||
                !rd.readPod(pt.shotTimeS) || !rd.readPod(bFlag) || bFlag > 1u) {
                return false;
            }
            pt.timedOut = (bFlag != 0u);
        } else {
            pt.realizedPeakPressureBar = 9.0f;
            pt.realizedFlowModeFrac = 0.0f;
            pt.shotTimeS = 28.0f;
            pt.timedOut = false;
        }
        if (version >= 9u) {
            if (!rd.readPod(bFlag) || bFlag > 1u) {
                return false;
            }
            pt.hasAppliedTargetRatio = (bFlag != 0u);
            if (!rd.readPod(pt.appliedTargetRatio) || !rd.readPod(bFlag) || bFlag > 1u) {
                return false;
            }
            pt.hasAppliedMaxPressureBar = (bFlag != 0u);
            if (!rd.readPod(pt.appliedMaxPressureBar)) {
                return false;
            }
        } else {
            pt.hasAppliedTargetRatio = false;
            pt.appliedTargetRatio = 2.0f;
            pt.hasAppliedMaxPressureBar = false;
            pt.appliedMaxPressureBar = 9.0f;
        }
        if (version >= 10u) {
            if (!rd.readPod(pt.flowCapSaturatedFrac)) {
                return false;
            }
        } else {
            pt.flowCapSaturatedFrac = 0.0f;
        }
    }

    std::uint16_t cmpCount = 0;
    if (!rd.readPod(cmpCount) || cmpCount > MAX_COMPARISONS) {
        return false;
    }
    st.comparisons.resize(cmpCount);
    for (std::uint16_t i = 0; i < cmpCount; ++i) {
        if (!rd.readPod(st.comparisons[i].newIndex) || !rd.readPod(st.comparisons[i].anchorIndex) ||
            !rd.readPod(st.comparisons[i].label) || !rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        st.comparisons[i].forActorHistory = (bFlag != 0u);
    }

    if (!rd.readPod(bFlag) || bFlag > 1u) {
        return false;
    }
    st.hasLatestRecommendation = (bFlag != 0u);
    if (st.hasLatestRecommendation) {
        auto &r = st.latestRecommendation;
        if (!rd.readString(r.recommendationId) || !rd.readString(r.sourceShotId) ||
            !rd.readString(r.comparisonAnchorShotId) || !rd.readString(r.reason) || !rd.readPod(r.createdAt) ||
            !rd.readPod(r.updatedAt) || !rd.readPod(r.mode) || !rd.readPod(r.status) ||
            !rd.readPod(r.grindDeltaStepsFromCurrent) || !rd.readPod(r.projectedRelativeStepFromReference) ||
            !rd.readPod(r.nextDoseG) || !rd.readPod(r.targetYieldG) || !rd.readPod(r.targetRatio) ||
            !rd.readPod(r.confidence) || !rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        r.preferenceFeedbackRequired = (bFlag != 0u);
    }

    if (version >= 8u) {
        if (!rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        st.hasActiveUnifiedIntent = (bFlag != 0u);
        if (!rd.readPod(st.unifiedIntentRatio) || !rd.readPod(st.unifiedIntentMaxPressureBar) ||
            !rd.readPod(st.unifiedIntentFlowModeBias) || !rd.readPod(st.unifiedIntentTemperatureC) ||
            !rd.readPod(st.unifiedYieldMinMult) || !rd.readPod(st.unifiedYieldMaxMult) ||
            !rd.readPod(st.unifiedLastAxis) || !rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        st.unifiedLastHwMoveLost = (bFlag != 0u);
        if (!rd.readPod(bFlag) || bFlag > 1u) {
            return false;
        }
        st.unifiedPendingPostUnlock = (bFlag != 0u);
        if (!rd.readPod(st.unifiedPostUnlockEuboRemaining) || !rd.readPod(st.unifiedShotsSinceIncumbentChange)) {
            return false;
        }
        std::uint16_t reqCount = 0u;
        if (!rd.readPod(reqCount) || reqCount > MAX_UNIFIED_REQUESTED_INTENTS) {
            return false;
        }
        st.unifiedRequestedIntents.resize(reqCount);
        for (std::uint16_t i = 0u; i < reqCount; ++i) {
            if (!rd.readPod(st.unifiedRequestedIntents[i][0]) || !rd.readPod(st.unifiedRequestedIntents[i][1])) {
                return false;
            }
        }
        if (version >= 9u) {
            if (!rd.readPod(st.unifiedPendingUnlockDirection)) {
                return false;
            }
        } else {
            st.unifiedPendingUnlockDirection = 0;
        }
    } else {
        st.hasActiveUnifiedIntent = false;
        st.unifiedPendingUnlockDirection = 0;
        st.unifiedRequestedIntents.clear();
    }

    if (rd.remaining() != 0u || !detail::validateState(st)) {
        return false;
    }
    outState = std::move(st);
    return true;
}

} // namespace OnBoardStateCodec

#endif // ONBOARDSTATECODEC_H
