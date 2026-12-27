#ifndef LIVEBREWLEASE_H
#define LIVEBREWLEASE_H

#include "LiveBrewTargetUpdate.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

enum class LiveLeasePumpMode : uint8_t {
    SIMPLE = 0,
    PRESSURE = 1,
    FLOW = 2,
};

/// Resolve the pump mode submitted to LiveBrewLease for a dual-limit RL actor output.
///
/// - On `[RL] Adaptive Espresso` (`fullEnvelopeMode == true`), the actor freely chooses
///   between PRESSURE and FLOW within the full hardware envelope.
/// - On standard profiles (`fullEnvelopeMode == false`, including mixed Flow + Pressure
///   lever profiles), the dual-limit actor emits both safe pressure and safe flow targets
///   every tick; aligning to the current phase's `baseMode` lets `LiveBrewLease` corridor-
///   bound the active channel without rejecting mode transitions, while keeping SIMPLE
///   (soak/pause/open-loop) phases completely untouched.
inline LiveLeasePumpMode resolveStandardProfileLeaseMode(LiveLeasePumpMode proposedMode, LiveLeasePumpMode baseMode,
                                                         bool fullEnvelopeMode) {
    if (fullEnvelopeMode) {
        return proposedMode;
    }
    if (baseMode == LiveLeasePumpMode::SIMPLE || proposedMode == LiveLeasePumpMode::SIMPLE) {
        return LiveLeasePumpMode::SIMPLE;
    }
    return baseMode;
}

/// Replace any volumetric or ratio stop target in `targets` with a single volumetric GTE target
/// (preserving all non-volumetric pressure/flow/pumped targets so stale ratio targets cannot fire early).
template <typename TargetT, typename TypeEnum, typename OpEnum>
inline void replaceVolumetricOrRatioTargets(std::vector<TargetT> &targets, TypeEnum volumetricType, TypeEnum ratioType,
                                            OpEnum gteOp, float targetG) {
    bool updated = false;
    std::vector<TargetT> nextTargets;
    nextTargets.reserve(targets.size() + 1);
    for (const auto &t : targets) {
        if (t.type == volumetricType || t.type == ratioType) {
            if (!updated) {
                TargetT replacement{};
                replacement.type = volumetricType;
                replacement.operator_ = gteOp;
                replacement.value = targetG;
                nextTargets.push_back(replacement);
                updated = true;
            }
            continue;
        }
        nextTargets.push_back(t);
    }
    if (!updated) {
        TargetT appended{};
        appended.type = volumetricType;
        appended.operator_ = gteOp;
        appended.value = targetG;
        nextTargets.push_back(appended);
    }
    targets = std::move(nextTargets);
}

/// Guard against cup removal mid-shot without falsely dropping the live RL lease on early
/// negative scale vibration transients (e.g. -0.5 to -5 g when the pump primes at t = 1..2 s).
///
/// Rules (zero-trust):
/// 1. Non-finite weights leave `maxLiveWeightG` unchanged and do not drop the lease (caller
///    sanitizes telemetry weight to 0.0 g).
/// 2. Small negative transients (down to -20 g) before meaningful beverage mass accumulates
///    (`maxLiveWeightG < 3 g`) are treated as scale vibration / tare drift and keep the lease alive.
/// 3. Severe negative weight (< -20 g) indicates physical cup removal off a tared scale -> skip.
/// 4. Once meaningful beverage mass has accumulated (`maxLiveWeightG >= 3 g`), a drop of > 2 g
///    below peak (`max(0, weightG) + 2.0f < maxLiveWeightG`) indicates cup removal -> skip.
inline bool shouldSkipLiveSampleForCupRemoval(float weightG, float &maxLiveWeightG) {
    if (!std::isfinite(weightG)) {
        return false;
    }
    if (!std::isfinite(maxLiveWeightG) || maxLiveWeightG < 0.0f) {
        maxLiveWeightG = 0.0f;
    }
    if (weightG < -20.0f) {
        return true;
    }
    const float safeWeightG = std::max(0.0f, weightG);
    if (maxLiveWeightG >= 3.0f && safeWeightG + 2.0f < maxLiveWeightG) {
        return true;
    }
    if (safeWeightG > maxLiveWeightG) {
        maxLiveWeightG = safeWeightG;
    }
    return false;
}

struct LiveBrewLeaseConfig {
    uint32_t maxLeaseMs = 1000;
    uint32_t hardLeaseCapMs = 1500;
    float minPressureBar = LIVE_BREW_MIN_PRESSURE_BAR;
    float maxPressureBar = LIVE_BREW_MAX_PRESSURE_BAR;
    float minFlowMlS = LIVE_BREW_MIN_FLOW_ML_S;
    float maxFlowMlS = LIVE_BREW_MAX_FLOW_ML_S;
    float fullEnvelopeMinPressureBar = 0.5f;
    float fullEnvelopeMaxPressureBar = 10.5f;
    float fullEnvelopeMinFlowMlS = 0.4f;
    float fullEnvelopeMaxFlowMlS = 8.0f;
    float fullEnvelopeMinYieldStopG = 15.0f;
    float fullEnvelopeMaxYieldStopG = 85.0f;
    float maxBasePressureDeltaBar = 2.5f;
    float maxBaseFlowDeltaMlS = 1.2f;
    float maxPressureSlewBarS = 3.0f;
    float maxFlowSlewMlS2 = 4.0f;
};

struct LiveBrewLeaseCommand {
    LiveLeasePumpMode mode = LiveLeasePumpMode::PRESSURE;
    float pressureTargetBar = 0.0f;
    float flowTargetMlS = 0.0f;
    uint32_t leaseDurationMs = 500;
    bool shadowOnly = true;         // Safe default: Shadow Mode logs without actuating.
    bool fullEnvelopeMode = false;  // Only permitted on [RL] Adaptive Espresso when caller passes allowFullEnvelope=true.
    bool hasYieldStopTarget = false;
    float yieldStopTargetG = 0.0f;
};

struct LiveBrewLeaseDiagnostics {
    uint32_t evaluatedCount = 0;
    uint32_t appliedCount = 0;
    uint32_t shadowCount = 0;
    uint32_t rejectedCount = 0;
    uint32_t expiredCount = 0;
    float lastBaseTarget = 0.0f;
    float lastProposedTarget = 0.0f;
    float lastClampedTarget = 0.0f;
    LiveLeasePumpMode lastMode = LiveLeasePumpMode::SIMPLE;
    bool lastWasShadow = true;
    bool lastWasFullEnvelope = false;
    bool currentlyActive = false;
};

/// Zero-trust firmware safety gate and deadman lease for live brew setpoint overrides.
///
/// Guarantees:
/// 1. Base profile phase definitions are never mutated.
/// 2. Standard profiles strictly enforce mode match, base-profile corridor (+/-2.5 bar / +/-1.2 mL/s),
///    hard hardware bounds, and slew-rate limits.
/// 3. Full-envelope mode (ONLY when explicitly authorized for `[RL] Adaptive Espresso`) allows dual-limit
///    pressure/flow switching within `[0.5, 10.5]` bar and `[0.4, 8.0]` mL/s with full slew protection.
/// 4. Shadow Mode evaluates, clamps, and records telemetry while always keeping actuation off.
/// 5. Wrap-safe deadman lease (default 500 ms) automatically reverts to the untouched base/fallback
///    profile if RL updates stop arriving.
class LiveBrewLease {
  public:
    explicit LiveBrewLease(const LiveBrewLeaseConfig &cfg = LiveBrewLeaseConfig{}) : cfg_(cfg) {}

    void clear() {
        active_ = false;
        leasedFullEnvelope_ = false;
        hasLeasedYieldStop_ = false;
        leasedYieldStopG_ = 0.0f;
        hasPrevTarget_ = false;
        hasPrevDualPressure_ = false;
        hasPrevDualFlow_ = false;
        diag_.currentlyActive = false;
    }

    void resetAll() {
        clear();
        diag_ = LiveBrewLeaseDiagnostics{};
    }

    bool submit(const LiveBrewLeaseCommand &cmd, LiveLeasePumpMode baseMode, float basePressureBar, float baseFlowMlS,
                uint32_t nowMs, bool forceShadowMode = false, bool allowFullEnvelope = false) {
        ++diag_.evaluatedCount;

        if (cmd.leaseDurationMs == 0 || cmd.mode == LiveLeasePumpMode::SIMPLE ||
            !std::isfinite(basePressureBar) || !std::isfinite(baseFlowMlS)) {
            ++diag_.rejectedCount;
            if (!std::isfinite(basePressureBar) || !std::isfinite(baseFlowMlS)) {
                clear();
            }
            return false;
        }

        const bool useFullEnvelope = cmd.fullEnvelopeMode && allowFullEnvelope;
        if (cmd.fullEnvelopeMode && !allowFullEnvelope) {
            ++diag_.rejectedCount;
            return false;
        }

        if (useFullEnvelope) {
            if (!std::isfinite(cmd.pressureTargetBar) || !std::isfinite(cmd.flowTargetMlS) ||
                (cmd.hasYieldStopTarget && !std::isfinite(cmd.yieldStopTargetG))) {
                ++diag_.rejectedCount;
                return false;
            }
            const float minP = std::max(cfg_.minPressureBar, cfg_.fullEnvelopeMinPressureBar);
            const float maxP = std::min(cfg_.maxPressureBar, cfg_.fullEnvelopeMaxPressureBar);
            const float minQ = std::max(cfg_.minFlowMlS, cfg_.fullEnvelopeMinFlowMlS);
            const float maxQ = std::min(cfg_.maxFlowMlS, cfg_.fullEnvelopeMaxFlowMlS);

            const bool isPressure = (cmd.mode == LiveLeasePumpMode::PRESSURE);
            // Active controlled channel enforces hard bounds + slew rate; inactive upper safety ceiling
            // enforces hard bounds immediately without artificially pinching down to basePressureBar/baseFlowMlS
            // on lease start or deadman resume, and never contaminates the active channel's slew history.
            float clampedP = std::clamp(cmd.pressureTargetBar, minP, maxP);
            float clampedQ = std::clamp(cmd.flowTargetMlS, minQ, maxQ);
            if (isPressure) {
                float dtS = 0.25f;
                float prevP = std::clamp(basePressureBar, minP, maxP);
                if (hasPrevDualPressure_) {
                    const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - lastDualPressureUpdateMs_);
                    dtS = std::clamp(static_cast<float>(elapsedMs) / 1000.0f, 0.05f, 1.0f);
                    prevP = prevDualPressure_;
                }
                const float maxDp = cfg_.maxPressureSlewBarS * dtS;
                clampedP = std::clamp(std::clamp(cmd.pressureTargetBar, prevP - maxDp, prevP + maxDp), minP, maxP);
            } else {
                float dtS = 0.25f;
                float prevQ = std::clamp(baseFlowMlS > 0.0f ? baseFlowMlS : 4.0f, minQ, maxQ);
                if (hasPrevDualFlow_) {
                    const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - lastDualFlowUpdateMs_);
                    dtS = std::clamp(static_cast<float>(elapsedMs) / 1000.0f, 0.05f, 1.0f);
                    prevQ = prevDualFlow_;
                }
                const float maxDq = cfg_.maxFlowSlewMlS2 * dtS;
                clampedQ = std::clamp(std::clamp(cmd.flowTargetMlS, prevQ - maxDq, prevQ + maxDq), minQ, maxQ);
            }

            diag_.lastMode = cmd.mode;
            diag_.lastBaseTarget = isPressure ? basePressureBar : baseFlowMlS;
            diag_.lastProposedTarget = isPressure ? cmd.pressureTargetBar : cmd.flowTargetMlS;
            diag_.lastClampedTarget = isPressure ? clampedP : clampedQ;
            diag_.lastWasFullEnvelope = true;

            const bool shadow = forceShadowMode || cmd.shadowOnly;
            diag_.lastWasShadow = shadow;
            if (shadow) {
                active_ = false;
                leasedFullEnvelope_ = false;
                hasLeasedYieldStop_ = false;
                leasedYieldStopG_ = 0.0f;
                diag_.currentlyActive = false;
                ++diag_.shadowCount;
                return true;
            }

            const uint32_t maxAllowedLease = std::min(cfg_.maxLeaseMs, cfg_.hardLeaseCapMs);
            activeLeaseMs_ = std::min(cmd.leaseDurationMs, std::max<uint32_t>(maxAllowedLease, 50u));
            issuedAtMs_ = nowMs;
            lastUpdateMs_ = nowMs;
            leasedMode_ = cmd.mode;
            leasedPressureBar_ = clampedP;
            leasedFlowMlS_ = clampedQ;
            if (cmd.hasYieldStopTarget) {
                leasedYieldStopG_ = clampFullEnvelopeYieldStopG(cmd.yieldStopTargetG);
                hasLeasedYieldStop_ = true;
            }
            if (isPressure) {
                prevDualPressure_ = clampedP;
                lastDualPressureUpdateMs_ = nowMs;
                hasPrevDualPressure_ = true;
            } else {
                prevDualFlow_ = clampedQ;
                lastDualFlowUpdateMs_ = nowMs;
                hasPrevDualFlow_ = true;
            }
            leasedFullEnvelope_ = true;
            active_ = true;
            diag_.currentlyActive = true;
            ++diag_.appliedCount;
            return true;
        }

        // Standard corridor-bounded profile mode.
        if (baseMode == LiveLeasePumpMode::SIMPLE || cmd.mode != baseMode) {
            ++diag_.rejectedCount;
            return false;
        }

        const bool isPressure = (baseMode == LiveLeasePumpMode::PRESSURE);
        const float proposed = isPressure ? cmd.pressureTargetBar : cmd.flowTargetMlS;
        if (!std::isfinite(proposed)) {
            ++diag_.rejectedCount;
            return false;
        }

        const float minAbs = isPressure ? cfg_.minPressureBar : cfg_.minFlowMlS;
        const float maxAbs = isPressure ? cfg_.maxPressureBar : cfg_.maxFlowMlS;
        const float maxDelta = isPressure ? cfg_.maxBasePressureDeltaBar : cfg_.maxBaseFlowDeltaMlS;
        const float maxSlewPerS = isPressure ? cfg_.maxPressureSlewBarS : cfg_.maxFlowSlewMlS2;
        const float baseClamped = std::clamp(isPressure ? basePressureBar : baseFlowMlS, minAbs, maxAbs);

        const float lo = std::max(minAbs, baseClamped - maxDelta);
        const float hi = std::min(maxAbs, baseClamped + maxDelta);
        float target = std::clamp(proposed, lo, hi);

        float dtS = 0.25f;
        float prevVal = baseClamped;
        if (hasPrevTarget_ && prevMode_ == baseMode) {
            const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - lastUpdateMs_);
            dtS = std::clamp(static_cast<float>(elapsedMs) / 1000.0f, 0.05f, 1.0f);
            prevVal = prevTarget_;
        }
        const float maxStep = maxSlewPerS * dtS;
        target = std::clamp(target, prevVal - maxStep, prevVal + maxStep);
        target = std::clamp(target, minAbs, maxAbs);

        diag_.lastMode = baseMode;
        diag_.lastBaseTarget = baseClamped;
        diag_.lastProposedTarget = proposed;
        diag_.lastClampedTarget = target;
        diag_.lastWasFullEnvelope = false;

        const bool shadow = forceShadowMode || cmd.shadowOnly;
        diag_.lastWasShadow = shadow;
        if (shadow) {
            active_ = false;
            leasedFullEnvelope_ = false;
            hasLeasedYieldStop_ = false;
            leasedYieldStopG_ = 0.0f;
            diag_.currentlyActive = false;
            ++diag_.shadowCount;
            return true;
        }

        const uint32_t maxAllowedLease = std::min(cfg_.maxLeaseMs, cfg_.hardLeaseCapMs);
        activeLeaseMs_ = std::min(cmd.leaseDurationMs, std::max<uint32_t>(maxAllowedLease, 50u));
        issuedAtMs_ = nowMs;
        lastUpdateMs_ = nowMs;
        leasedMode_ = baseMode;
        leasedPressureBar_ = isPressure ? target : basePressureBar;
        leasedFlowMlS_ = isPressure ? baseFlowMlS : target;
        prevTarget_ = target;
        prevMode_ = baseMode;
        hasPrevTarget_ = true;
        leasedFullEnvelope_ = false;
        hasLeasedYieldStop_ = false;
        leasedYieldStopG_ = 0.0f;
        active_ = true;
        diag_.currentlyActive = true;
        ++diag_.appliedCount;
        return true;
    }

    /// Resolve effective control target at nowMs. Returns true if an active lease overrode
    /// the base profile, or false if the untouched base/fallback profile is being used.
    bool resolve(uint32_t nowMs, LiveLeasePumpMode baseMode, float basePressureBar, float baseFlowMlS,
                 LiveLeasePumpMode &outMode, float &outPressureBar, float &outFlowMlS) {
        outMode = baseMode;
        outPressureBar = basePressureBar;
        outFlowMlS = baseFlowMlS;

        if (!active_) {
            diag_.currentlyActive = false;
            return false;
        }

        const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - issuedAtMs_);
        if (elapsedMs > activeLeaseMs_) {
            active_ = false;
            leasedFullEnvelope_ = false;
            hasLeasedYieldStop_ = false;
            leasedYieldStopG_ = 0.0f;
            hasPrevTarget_ = false;
            hasPrevDualPressure_ = false;
            hasPrevDualFlow_ = false;
            diag_.currentlyActive = false;
            ++diag_.expiredCount;
            return false;
        }

        if (leasedFullEnvelope_) {
            outMode = leasedMode_;
            outPressureBar = leasedPressureBar_;
            outFlowMlS = leasedFlowMlS_;
            return true;
        }

        if (baseMode != leasedMode_ || baseMode == LiveLeasePumpMode::SIMPLE) {
            active_ = false;
            diag_.currentlyActive = false;
            ++diag_.expiredCount;
            return false;
        }

        // Re-enforce corridor against the live base profile at read time so base ramps
        // can never be violated mid-lease.
        if (leasedMode_ == LiveLeasePumpMode::PRESSURE) {
            const float base = std::clamp(basePressureBar, cfg_.minPressureBar, cfg_.maxPressureBar);
            const float lo = std::max(cfg_.minPressureBar, base - cfg_.maxBasePressureDeltaBar);
            const float hi = std::min(cfg_.maxPressureBar, base + cfg_.maxBasePressureDeltaBar);
            outPressureBar = std::clamp(leasedPressureBar_, lo, hi);
        } else {
            const float base = std::clamp(baseFlowMlS, cfg_.minFlowMlS, cfg_.maxFlowMlS);
            const float lo = std::max(cfg_.minFlowMlS, base - cfg_.maxBaseFlowDeltaMlS);
            const float hi = std::min(cfg_.maxFlowMlS, base + cfg_.maxBaseFlowDeltaMlS);
            outFlowMlS = std::clamp(leasedFlowMlS_, lo, hi);
        }
        return true;
    }

    float clampFullEnvelopeYieldStopG(float proposedG) const {
        const float minY = std::max(LIVE_BREW_MIN_YIELD_STOP_G, cfg_.fullEnvelopeMinYieldStopG);
        const float maxY = std::min(LIVE_BREW_MAX_YIELD_STOP_G, cfg_.fullEnvelopeMaxYieldStopG);
        return std::clamp(std::isfinite(proposedG) ? proposedG : 36.0f, minY, maxY);
    }

    /// Read-only check for an unexpired full-envelope leased yield stop (no expiry counter mutation).
    bool peekYieldStop(uint32_t nowMs, float &outYieldStopG) const {
        if (!active_ || !leasedFullEnvelope_ || !hasLeasedYieldStop_) {
            return false;
        }
        const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - issuedAtMs_);
        if (elapsedMs > activeLeaseMs_) {
            return false;
        }
        outYieldStopG = leasedYieldStopG_;
        return true;
    }

    /// Resolve the active full-envelope leased yield stop, expiring the lease cleanly on deadman timeout.
    bool resolveYieldStop(uint32_t nowMs, float &outYieldStopG) {
        if (!active_ || !leasedFullEnvelope_ || !hasLeasedYieldStop_) {
            return false;
        }
        const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - issuedAtMs_);
        if (elapsedMs > activeLeaseMs_) {
            active_ = false;
            leasedFullEnvelope_ = false;
            hasLeasedYieldStop_ = false;
            leasedYieldStopG_ = 0.0f;
            hasPrevTarget_ = false;
            hasPrevDualPressure_ = false;
            hasPrevDualFlow_ = false;
            diag_.currentlyActive = false;
            ++diag_.expiredCount;
            return false;
        }
        outYieldStopG = leasedYieldStopG_;
        return true;
    }

    bool isActive() const { return active_; }
    bool isFullEnvelopeActive() const { return active_ && leasedFullEnvelope_; }
    bool isFullEnvelopeUnexpired(uint32_t nowMs) const {
        if (!active_ || !leasedFullEnvelope_) {
            return false;
        }
        return static_cast<uint32_t>(nowMs - issuedAtMs_) <= activeLeaseMs_;
    }
    bool hasLeasedYieldStop() const { return active_ && leasedFullEnvelope_ && hasLeasedYieldStop_; }
    float leasedYieldStopG() const { return hasLeasedYieldStop() ? leasedYieldStopG_ : 0.0f; }
    const LiveBrewLeaseDiagnostics &diagnostics() const { return diag_; }
    const LiveBrewLeaseConfig &config() const { return cfg_; }

  private:
    LiveBrewLeaseConfig cfg_{};
    bool active_ = false;
    bool leasedFullEnvelope_ = false;
    bool hasLeasedYieldStop_ = false;
    float leasedYieldStopG_ = 0.0f;
    uint32_t issuedAtMs_ = 0;
    uint32_t activeLeaseMs_ = 0;
    uint32_t lastUpdateMs_ = 0;
    LiveLeasePumpMode leasedMode_ = LiveLeasePumpMode::SIMPLE;
    float leasedPressureBar_ = 0.0f;
    float leasedFlowMlS_ = 0.0f;
    bool hasPrevTarget_ = false;
    LiveLeasePumpMode prevMode_ = LiveLeasePumpMode::SIMPLE;
    float prevTarget_ = 0.0f;
    bool hasPrevDualPressure_ = false;
    bool hasPrevDualFlow_ = false;
    uint32_t lastDualPressureUpdateMs_ = 0;
    uint32_t lastDualFlowUpdateMs_ = 0;
    float prevDualPressure_ = 0.0f;
    float prevDualFlow_ = 4.0f;
    LiveBrewLeaseDiagnostics diag_{};
};

#endif // LIVEBREWLEASE_H
