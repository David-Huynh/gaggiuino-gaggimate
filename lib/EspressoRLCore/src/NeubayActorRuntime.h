#ifndef ESPRESSORL_CORE_NEUBAY_ACTOR_RUNTIME_H
#define ESPRESSORL_CORE_NEUBAY_ACTOR_RUNTIME_H

#include "HydraulicControl.h"
#include "PreferenceH3Encoder.h"
#include "SequenceRbRLEncoder.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace EspressoRL {

constexpr std::uint32_t ACTOR_BIN_MAGIC = 0x31544341u; // "ACT1" little-endian
constexpr std::uint32_t ACTOR_FLAG_SKIP_BEAN_CONTEXT = 0x0002u;
constexpr std::uint32_t ACTOR_FLAG_DUAL_LIMIT = 0x0004u;
constexpr std::uint32_t ACTOR_FLAG_WINNER_SUMMARY = 0x0008u;
constexpr std::uint32_t ACTOR_FLAG_DEEPSETS = 0x0010u;
constexpr std::uint32_t ACTOR_FLAG_DEEPSETS_H3_ONLY = 0x0020u;
constexpr std::uint32_t ACTOR_FLAG_INT8_PER_CHANNEL = 0x0040u;
constexpr std::uint32_t ACTOR_FLAG_ENCODER_SEQUENCE_A3 = 0x0080u;
constexpr std::uint32_t ACTOR_FLAG_DEEPSETS_DECONFOUNDED = 0x0100u;
constexpr double HISTORY_DECONFOUND_SIGMA_LOG_G0 = 0.50;
constexpr double HISTORY_DECONFOUND_MIN_WEIGHT = 0.05;
constexpr double HISTORY_DECONFOUND_MIN_G = 0.05;
constexpr double HISTORY_DECONFOUND_MAX_ABS_DLG = 3.0;
constexpr float MAX_INT8_ROW_SCALE = 1.0e6f;
constexpr std::size_t MAX_ACTOR_BIN_BYTES = 2u * 1024u * 1024u;

constexpr std::size_t POLICY_LIVE_OBS_DIM = 10u;
constexpr std::size_t DUAL_POLICY_LIVE_OBS_DIM = 12u;
constexpr std::size_t BEAN_CONTEXT_META_DIM = 4u;
constexpr std::size_t STYLE_PRIOR_META_DIM = 4u;
constexpr std::size_t DUAL_BEAN_CONTEXT_META_DIM = BEAN_CONTEXT_META_DIM + STYLE_PRIOR_META_DIM;
constexpr std::size_t POLICY_ACTION_DIM = 2u;
constexpr std::size_t DUAL_POLICY_ACTION_DIM = 4u;
constexpr std::size_t HISTORY_PHYS_SUMMARY_DIM = 8u;
constexpr std::size_t HISTORY_SPLIT_MARGIN_DIM = 4u;
constexpr std::size_t HISTORY_WINNER_SUMMARY_EXTRA_DIM = HISTORY_PHYS_SUMMARY_DIM + 2u * HISTORY_SPLIT_MARGIN_DIM;

enum class HistoryEncodingMode : std::uint8_t {
    LegacyMeanDiff = 0,
    WinnerSummary = 1,
    DeepSetsAttention = 2,
    DeepSetsH3Only = 3,
    DeepSetsDeconfounded = 4,
};

enum class HistoryEncoderType : std::uint8_t {
    H3V2 = 0,
    SequenceRbRLA3 = 1,
};

enum class StylePumpMode : std::uint8_t {
    Adaptive = 0,
    Pressure = 1,
    Flow = 2,
};

/// Zero-trust sanitize a raw control-mode byte into StylePumpMode (out-of-range defaults to Adaptive).
StylePumpMode sanitizeControlModeOverride(std::uint8_t rawMode);

/// Canonical string key ("adaptive", "pressure_only", or "flow_only") for a StylePumpMode override.
const char *controlModeOverrideKey(StylePumpMode mode);

/// Parse a canonical control-mode string key into StylePumpMode (returns false on invalid input).
bool parseControlModeOverrideKey(const char *key, StylePumpMode &outMode);

/// Apply an Adaptive / Pressure-Only / Flow-Only override to a BrewStylePrior while preserving its corridor.
/// Adaptive returns `base` unchanged; Pressure/Flow pins `primaryPumpMode` so single-mode ceiling semantics apply.
struct BrewStylePrior;
BrewStylePrior applyControlModeOverride(const BrewStylePrior &base, StylePumpMode overrideMode);

/// User-equipped starting profile / brew style corridor conditioning closed-loop Dual-Limit RL.
struct BrewStylePrior {
    float minPressureBar = 0.5f;
    float maxPressureBar = 10.5f;
    float minFlowMlS = 0.4f;
    float maxFlowMlS = 8.0f;
    float defaultBrewRatio = 2.0f;
    StylePumpMode primaryPumpMode = StylePumpMode::Adaptive;
    float defaultTemperatureC = 93.0f;

    bool isValid() const;
    std::array<float, STYLE_PRIOR_META_DIM> styleMetaFeatures() const;
    float suggestedYieldG(float doseInG, float minYieldG = 15.0f, float maxYieldG = 85.0f) const;

    static BrewStylePrior openAdaptive();
    static BrewStylePrior soup();
    static BrewStylePrior modernTurbo();
    static BrewStylePrior classic9Bar();
    static BrewStylePrior ristretto();
};

/// Hard machine-agnostic safety bounds embedded in `ACT1` and enforced on every 4 Hz Actor output.
struct PolicySafetyConfig {
    float minPressureBar = 0.5f;
    float maxPressureBar = 10.5f;
    float maxPressureSlewBarS = 3.0f;
    float defaultFlowLimitMlS = 6.0f;
    float minFlowMlS = 0.4f;
    float maxFlowMlS = 8.0f;
    float maxFlowSlewMlS2 = 4.0f;
    float minYieldStopG = 15.0f;
    float maxYieldStopG = 85.0f;
    float minYieldRatioMult = 0.65f;
    float maxYieldRatioMult = 1.45f;
    std::uint32_t minShotSteps = 20u;
    std::uint32_t maxShotSteps = 240u;

    bool isValid() const;
    void effectivePressureCorridor(const BrewStylePrior *stylePrior, float &outLo, float &outHi) const;
    void effectiveFlowCorridor(const BrewStylePrior *stylePrior, float &outLo, float &outHi) const;
    void yieldCorridor(float targetYieldHintG, float &outLo, float &outHi) const;

    bool decodeSafeAction(const float *rawActionNorm2, float previousPressureBar, float targetYieldHintG,
                          ControlCommand &outCmd, float dtS = 0.25f) const;

    bool decodeSafeDualAction(const float *rawActionNorm4, float previousPressureBar, float previousFlowMlS,
                              float targetYieldHintG, const BrewStylePrior *stylePrior, ControlCommand &outCmd,
                              float dtS = 0.25f) const;

    /// Decode a dual-limit action with an optional tightened yield corridor `[overrideMinMult, overrideMaxMult]`.
    /// Zero-trust invariant: overrides can ONLY tighten inside `[minYieldRatioMult, maxYieldRatioMult]` and
    /// `[minYieldStopG, maxYieldStopG]` (never widen past hard safety bounds).
    bool decodeSafeDualActionWithYieldCorridor(const float *rawActionNorm4, float previousPressureBar,
                                               float previousFlowMlS, float targetYieldHintG,
                                               const BrewStylePrior *stylePrior, float overrideMinYieldMult,
                                               float overrideMaxYieldMult, ControlCommand &outCmd,
                                               float dtS = 0.25f) const;
};

/// Canonical 4 Hz live telemetry inputs for one closed-loop NEUBAY Actor tick.
struct LivePolicyTelemetry {
    float pressureBar = 0.0f;
    float pumpFlowMlS = 0.0f;
    float beverageFlowGS = 0.0f;
    float weightG = 0.0f;
    float waterPumpedMl = 0.0f;
    float temperatureC = 93.0f;
    float elapsedS = 0.0f;
    float prevPressureTargetBar = 1.0f;
    float prevFlowTargetMlS = 4.0f;
    float prevYieldStopG = 36.0f;
    float targetYieldHintG = 36.0f;
    PumpMode prevPumpMode = PumpMode::PRESSURE;
};

/// Pre-allocated per-shot scratch buffers so 4 Hz Actor inference executes with ZERO heap allocations.
struct NeubayActorWorkspace {
    std::vector<float> obs;
    std::vector<float> hidden;
    std::vector<float> nextHidden;
    std::vector<float> emb;
    std::vector<float> gi;
    std::vector<float> gh;
    std::vector<float> headIn;
    std::vector<float> u1;
    std::vector<float> u2;
    std::array<float, DUAL_POLICY_ACTION_DIM> rawAction{};

    void resizeFor(std::size_t obsDim, std::size_t rnnH, std::size_t mlpH, std::size_t fc1In);
    void resetHidden();
};

/// Resolve the canonical target yield hint for closed-loop Actor conditioning.
/// On `[RL] Adaptive Espresso` (`isAdaptiveProfile == true`), NEVER feed back the profile's
/// EMA-updated deadman fallback volumetric target (`profileVolumetricTargetG`) — always pass
/// the neutral training nominal `stylePrior.suggestedYieldG(doseG)` (2.0 * dose for Open Adaptive)
/// so previous shots or beans never drift the Actor's yield corridor.
/// On standard profiles (`isAdaptiveProfile == false`), honor a valid profile target (>= 10 g)
/// clamped to `[minYieldG, maxYieldG]`, falling back to `stylePrior.suggestedYieldG(doseG)`.
float resolveTargetYieldHintG(bool isAdaptiveProfile, float profileVolumetricTargetG, float doseG,
                              const BrewStylePrior &stylePrior, float minYieldG = 15.0f, float maxYieldG = 85.0f);

/// Initial slew-limiter and observation targets seeded on the first valve-open tick.
struct InitialLiveTargets {
    float pressureTargetBar = 1.0f;
    float flowTargetMlS = 4.0f;
    PumpMode pumpMode = PumpMode::PRESSURE;
};

/// Resolve initial slew-state targets on the first valve-open tick (`valve_open: 0 -> 1`).
/// - On `[RL] Adaptive Espresso` (`isAdaptiveProfile == true`), always preserve the neutral
///   training initialization (`minPressureBar + 0.5`, `maxFlowMlS * 0.6`, style primary mode)
///   so deadman fallback preview curves never bias the Actor's starting state.
/// - On standard profiles (`isAdaptiveProfile == false`), seed any explicitly positive finite
///   Phase-0 base target clamped to the effective safety corridor and seed `PRESSURE` / `FLOW`
///   mode so high-pressure or low-flow starting phases do not experience an artificial slew dip.
InitialLiveTargets resolveInitialLiveTargets(bool isAdaptiveProfile, const BrewStylePrior &stylePrior,
                                             const PolicySafetyConfig &safetyConfig, PumpMode basePumpMode,
                                             float basePressureTargetBar, float baseFlowTargetMlS);

/// Staged Dial-In -> Actor Fine-Tuning gate for per-bean preference history `H_bean`.
/// - Returns false when no matching bean is active (Live Assist — No Learning / bean switch).
/// - Returns false during Stage 1 active CPBO Dial-In (`cpboDialInActive && !cpboLocallyConverged`)
///   so the 4 Hz Actor stays steady on live puck physics + style prior while grind/dose move.
/// - Returns true in Stage 2 (once CPBO converges, or when Dial-In is off and `tasteLearningEnabled`
///   has been armed by the user or by Stage 1 -> Stage 2 handoff).
bool shouldUseActorPreferenceHistory(bool hasMatchingBeanContext, bool cpboDialInActive, bool cpboLocallyConverged,
                                     bool tasteLearningEnabled);

/// Extract 8 normalized physical summary features from a 22D reward feature vector.
bool extractShotPhysicalSummary8d(const RewardShotFeatures22 &features,
                                  std::array<float, HISTORY_PHYS_SUMMARY_DIM> &outSummary);

/// Pure-STL C++17 runtime for the closed-loop Recurrent NEUBAY RL Actor (`ACT1`).
/// Supports all 4 history encoding modes (including `v6_deepsets` DeepSets Attention pooling)
/// and executes 4 Hz closed-loop inference with zero per-tick heap allocations.
class NeubayActorRuntime {
  public:
    NeubayActorRuntime() = default;

    /// Zero-trust decode & verify an `ACT1` binary buffer (magic, version, flags, CRC32,
    /// optional RFC 8032 Ed25519 signature, dimension consistency, finiteness, exact byte count).
    bool loadFromBinary(const std::uint8_t *data, std::size_t size,
                        const std::uint8_t *publicKey = nullptr, bool requireSignature = false);

    void clear();

    bool isLoaded() const { return loaded_; }
    bool isQuantizedInt8() const { return quantizedInt8_; }
    std::size_t obsDim() const { return obsDim_; }
    std::size_t h3EmbDim() const { return h3EmbDim_; }
    std::size_t rnnHiddenDim() const { return rnnHiddenDim_; }
    std::size_t mlpHiddenDim() const { return mlpHiddenDim_; }
    std::size_t actionDim() const { return actionDim_; }
    std::size_t liveObsDim() const { return liveObsDim_; }
    std::size_t beanContextDim() const { return (obsDim_ >= liveObsDim_) ? (obsDim_ - liveObsDim_) : 0u; }
    bool skipBeanContext() const { return skipBeanContext_; }
    bool dualLimit() const { return dualLimit_; }
    HistoryEncodingMode historyEncodingMode() const { return historyEncodingMode_; }
    HistoryEncoderType historyEncoderType() const { return historyEncoderType_; }
    bool usesSequenceA3Encoder() const { return historyEncoderType_ == HistoryEncoderType::SequenceRbRLA3; }
    std::size_t historySetHiddenDim() const { return historySetHiddenDim_; }
    std::size_t historySetOutDim() const { return historySetOutDim_; }
    bool hasHistorySetEncoder() const {
        return historyEncodingMode_ == HistoryEncodingMode::DeepSetsAttention ||
               historyEncodingMode_ == HistoryEncodingMode::DeepSetsH3Only ||
               historyEncodingMode_ == HistoryEncodingMode::DeepSetsDeconfounded;
    }
    const PolicySafetyConfig &safetyConfig() const { return safetyConfig_; }

    /// Size a reusable scratch workspace once after loading so all subsequent 4 Hz ticks are zero-heap.
    bool initWorkspace(NeubayActorWorkspace &workspace) const;

    /// Compute the fixed-size pre-shot `BeanTasteContext` vector using a legacy `H3R1` encoder.
    /// Call once between shots / pre-shot (not inside the 4 Hz loop).
    bool buildRuntimeBeanContext(const PreferenceH3Encoder &h3, const BeanPreferenceHistory &history, float doseInG,
                                 float targetYieldHintG, float roastLevelCode, const BrewStylePrior *stylePrior,
                                 std::vector<float> &outBeanContext) const;

    /// Compute the fixed-size pre-shot `BeanTasteContext` vector using an `A3E1` Sequence RbRL encoder
    /// from pre-encoded per-shot base embeddings (zero raw trajectory reads at brew start).
    bool buildRuntimeBeanContextSequence(const SequenceRbRLEncoder &a3, const SequencePrecomputedHistory &history,
                                         float doseInG, float targetYieldHintG, float roastLevelCode,
                                         const BrewStylePrior *stylePrior, std::vector<float> &outBeanContext) const;

    /// Build the full `obsDim()` live observation vector into `workspace.obs` (zero heap allocation).
    bool buildLiveObservation(const LivePolicyTelemetry &telemetry, const float *beanContext,
                              std::size_t beanContextLen, NeubayActorWorkspace &workspace) const;

    /// Execute one deterministic 4 Hz GRU + Skip-Context + LayerNorm MLP forward pass (zero heap allocation).
    /// Reads `workspace.obs` and `workspace.hidden`, writes `workspace.rawAction` and updates `workspace.hidden`.
    bool stepRaw(NeubayActorWorkspace &workspace) const;

    /// Full 1-tick closed-loop step: builds live observation, advances GRU, and maps through hard safety clamping.
    bool actSafe(const LivePolicyTelemetry &telemetry, const float *beanContext, std::size_t beanContextLen,
                 const BrewStylePrior *stylePrior, NeubayActorWorkspace &workspace, ControlCommand &outCmd,
                 float dtS = 0.25f) const;

    /// Closed-loop step with an optional tightened yield ratio corridor (strictly intersected inside hard safety bounds).
    bool actSafeWithYieldCorridor(const LivePolicyTelemetry &telemetry, const float *beanContext,
                                  std::size_t beanContextLen, const BrewStylePrior *stylePrior,
                                  float overrideMinYieldMult, float overrideMaxYieldMult,
                                  NeubayActorWorkspace &workspace, ControlCommand &outCmd, float dtS = 0.25f) const;

  private:
    /// Compact 2D weight matrix supporting both legacy FP32 and per-channel symmetric INT8 (`[-127, +127]`).
    /// Only one storage representation is populated at runtime, keeping INT8 models at ~191 KiB RAM/PSRAM.
    struct WeightMatrix {
        std::size_t rows = 0;
        std::size_t cols = 0;
        bool isInt8 = false;
        std::vector<float> f32;
        std::vector<std::int8_t> i8;
        std::vector<float> scales;

        void clear() {
            rows = 0;
            cols = 0;
            isInt8 = false;
            f32.clear();
            i8.clear();
            scales.clear();
        }
    };

    static bool readWeightMatrix(const std::uint8_t *buf, std::size_t size, std::size_t &offset, WeightMatrix &dst,
                                 std::size_t rows, std::size_t cols, bool useInt8);
    static void linearForwardF32(const float *x, const WeightMatrix &w, const float *b, float *y);
    static double dotRowF64(const WeightMatrix &w, std::size_t rowIdx, const double *x);
    static double dotRowF64FromF32(const WeightMatrix &w, std::size_t rowIdx, const float *x);

    bool encodeHistorySet(const std::vector<float> &pairFeatsFlat, const std::vector<float> &pairLogConf,
                          std::size_t pairCount, std::vector<float> &outSetEmb) const;

    bool loaded_ = false;
    bool quantizedInt8_ = false;
    std::size_t obsDim_ = 0;
    std::size_t h3EmbDim_ = 0;
    std::size_t rnnHiddenDim_ = 0;
    std::size_t mlpHiddenDim_ = 0;
    std::size_t actionDim_ = 0;
    std::size_t liveObsDim_ = 0;
    std::size_t fc1InDim_ = 0;
    bool skipBeanContext_ = false;
    bool dualLimit_ = false;
    HistoryEncodingMode historyEncodingMode_ = HistoryEncodingMode::LegacyMeanDiff;
    HistoryEncoderType historyEncoderType_ = HistoryEncoderType::H3V2;
    std::size_t historySetHiddenDim_ = 0;
    std::size_t historySetOutDim_ = 0;
    std::size_t pairFeatureDim_ = 0;
    std::uint32_t worldModelEnsembleSize_ = 0;
    std::uint32_t trainingSteps_ = 0;

    PolicySafetyConfig safetyConfig_{};

    // Core Recurrent Actor weights (exact ACTOR_WEIGHT_ORDER)
    WeightMatrix encInW_;
    std::vector<float> encInB_, encLnW_, encLnB_;
    WeightMatrix gruWIh_, gruWHh_;
    std::vector<float> gruBIh_, gruBHh_;
    WeightMatrix fc1W_, fc2W_, muW_;
    std::vector<float> fc1B_, ln1W_, ln1B_;
    std::vector<float> fc2B_, ln2W_, ln2B_;
    std::vector<float> muB_;

    // DeepSets + Attention History Encoder weights (exact ACTOR_HISTORY_SET_WEIGHT_ORDER)
    WeightMatrix histFc1W_, histValW_, histAttnW_, histPoolW_;
    std::vector<float> histFc1B_, histLn1W_, histLn1B_;
    std::vector<float> histValB_, histAttnB_;
    std::vector<float> histPoolB_, histPoolLnW_, histPoolLnB_;
};

struct NeubayModelSource {
    const std::uint8_t *data = nullptr;
    std::size_t size = 0;
};

struct NeubayPairLoadResult {
    bool loaded = false;
    bool usedActorOverride = false;
    bool usedH3Override = false;
    bool usedSequenceA3 = false;
    std::size_t activeActorBytes = 0;
    std::size_t activeH3Bytes = 0;
};

/// Zero-trust paired loader for legacy `ACT1(H3) + H3R1` pairs.
bool loadVerifiedNeubayPair(const NeubayModelSource &actorOverride, const NeubayModelSource &actorBundled,
                            const NeubayModelSource &h3Override, const NeubayModelSource &h3Bundled,
                            NeubayActorRuntime &outActor, PreferenceH3Encoder &outH3,
                            NeubayPairLoadResult &outResult, const std::uint8_t *publicKey = nullptr,
                            bool requireSignature = false);

/// Zero-trust unified paired loader supporting BOTH `ACT1(A3) + A3E1` and legacy `ACT1(H3) + H3R1`.
/// Enforces strict magic + encoder-type + embedding-dimension pairing and falls back atomically to the
/// bundled pair if an override is missing, corrupted, tampered, or mismatched.
bool loadVerifiedNeubayWithEncoder(const NeubayModelSource &actorOverride, const NeubayModelSource &actorBundled,
                                   const NeubayModelSource &encoderOverride, const NeubayModelSource &encoderBundled,
                                   NeubayActorRuntime &outActor, PreferenceH3Encoder &outH3,
                                   SequenceRbRLEncoder &outA3, NeubayPairLoadResult &outResult,
                                   const std::uint8_t *publicKey = nullptr, bool requireSignature = false);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_NEUBAY_ACTOR_RUNTIME_H
