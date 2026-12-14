#ifndef ESPRESSORL_CORE_SEQUENCE_RBRL_ENCODER_H
#define ESPRESSORL_CORE_SEQUENCE_RBRL_ENCODER_H

#include "PreferenceH3Encoder.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace EspressoRL {

constexpr std::uint32_t A3_BIN_MAGIC = 0x31453341u; // "A3E1" little-endian
constexpr std::uint32_t A3_FLAG_TCN_V2 = 0x0002u;
constexpr std::size_t MAX_A3_BIN_BYTES = 512u * 1024u;

constexpr std::size_t SEQ_REWARD_IN_DIM = 10u;
constexpr std::size_t SEQ_REWARD_TERM_DIM = 8u;
constexpr std::size_t SEQ_REWARD_V2_IN_DIM = 13u;
constexpr std::size_t SEQ_REWARD_V2_TERM_DIM = 11u;
constexpr std::size_t SEQ_REWARD_TCN_KERNEL_SIZE = 5u;
constexpr std::size_t SEQ_REWARD_TCN_DILATION2 = 2u;
constexpr std::size_t SEQ_REWARD_MAX_LEN = 128u;
constexpr float SEQ_REWARD_DT_S = 0.5f;
constexpr double SEQ_REWARD_STEP_BOUND = 3.0;
constexpr double SEQ_REWARD_TERM_BOUND = 3.0;
constexpr std::size_t A3_PHYS_SUMMARY_DIM = 8u;
constexpr std::size_t A3_DEFAULT_EMB_DIM = 32u;

/// Canonical 2 Hz hydraulic trajectory observation for Sequence RbRL (`A3E1` v1 10D/8D or v2 13D/11D).
struct SequenceShotObservation {
    std::size_t stepCount = 0; // [2, SEQ_REWARD_MAX_LEN]
    std::size_t inDim = SEQ_REWARD_IN_DIM;
    std::size_t termDim = SEQ_REWARD_TERM_DIM;
    std::vector<float> seq;    // stepCount * inDim (row-major)
    std::vector<float> mass;   // stepCount (strictly > 0)
    std::array<float, SEQ_REWARD_V2_TERM_DIM> term{}; // valid prefix length = termDim

    std::uint8_t featureVersion() const { return (inDim == SEQ_REWARD_V2_IN_DIM) ? 2u : 1u; }
    bool isValid() const;
};

/// Compact pre-encoded shot summary cached once at shot completion (persisted in OnBoardStateCodec V6).
struct SequencePrecomputedShot {
    std::vector<float> baseEmb; // length = embDim() (32 floats = 128 B)
    std::array<float, A3_PHYS_SUMMARY_DIM> phys8d{};
    float rCurve = 0.0f;
    float rTerm = 0.0f;

    bool isValid(std::size_t expectedEmbDim) const;
};

struct SequencePrecomputedPair {
    SequencePrecomputedShot winner;
    SequencePrecomputedShot loser;
    float confidence = 1.0f;
};

struct SequencePrecomputedHistory {
    std::vector<SequencePrecomputedPair> comparisons;
    std::vector<SequencePrecomputedShot> priorShots;

    bool empty() const { return comparisons.empty() && priorShots.empty(); }
};

/// Build a canonical 2 Hz `SequenceShotObservation` from raw telemetry samples with zero-trust filtering
/// (matches Python `extract_sequence_reward_observation` identically for v1 10D/8D and v2 13D/11D).
bool extractSequenceTrajectory(const RewardTrajectorySample *samples, std::size_t count, float doseG,
                               SequenceShotObservation &outObs, float roastLevelCode = 0.0f,
                               std::uint8_t featureVersion = 1u);

/// Extract 8 normalized physical control-axis summary scalars directly from a 2 Hz `SequenceShotObservation`
/// (matches Python `extract_shot_physical_summary_8d_from_sequence` identically).
bool extractShotPhysicalSummary8dFromSequence(const SequenceShotObservation &obs,
                                              std::array<float, A3_PHYS_SUMMARY_DIM> &outPhys);

/// Pure-STL C++17 runtime for the Extraction-Physics Per-Step Sequence RbRL Encoder (`A3E1`).
/// Zero Arduino/ESP-IDF/TFLite dependencies; runs identically on ESP32-S3 and native host.
class SequenceRbRLEncoder {
  public:
    SequenceRbRLEncoder() = default;

    /// Zero-trust decode & verify an `A3E1` binary buffer (magic, version, flags, CRC32,
    /// optional RFC 8032 Ed25519 signature, dimension bounds, finiteness, and exact byte count).
    bool loadFromBinary(const std::uint8_t *data, std::size_t size,
                        const std::uint8_t *publicKey = nullptr, bool requireSignature = false);

    void clear();

    bool isLoaded() const { return loaded_; }
    bool isTcnV2() const { return isTcnV2_; }
    std::uint8_t featureVersion() const { return isTcnV2_ ? 2u : 1u; }
    std::size_t inDim() const { return inDim_; }
    std::size_t termDim() const { return termDim_; }
    std::size_t tcnKernelSize() const { return tcnKernelSize_; }
    std::size_t tcnDilation2() const { return tcnDilation2_; }
    std::size_t stepHiddenDim() const { return stepHiddenDim_; }
    std::size_t embDim() const { return embDim_; }
    std::size_t phiHiddenDim() const { return phiHiddenDim_; }
    std::size_t maxHistoryPairs() const { return maxHistoryPairs_; }
    float logLengthscale() const { return logLengthscale_; }
    float kernelWeight() const { return kernelWeight_; }
    float temperature() const { return temperature_; }
    float priorStrength() const { return priorStrength_; }
    float localPriorDecay() const { return localPriorDecay_; }

    /// Run the per-step + pooled trajectory encoder once at shot completion (< 2 ms on ESP32-S3).
    /// Produces `outShot.baseEmb` [E], `outShot.phys8d` [8], `outShot.rCurve`, and `outShot.rTerm`.
    bool encodeTrajectory(const SequenceShotObservation &obs, SequencePrecomputedShot &outShot) const;

    /// Contextualize a pre-encoded base embedding `e` relative to `meanEmb` (nullptr -> zero relative vector).
    bool encodePhiFromBase(const float *baseEmb, const double *meanEmbOrNull, std::vector<double> &outPhi) const;

    /// Compute the bean-session mean base embedding `e_mean` over `priorShots` (or recent comparison pairs).
    bool computeHistoryMeanBaseEmb(const SequencePrecomputedHistory &history, std::vector<double> &outMeanEmb,
                                   bool &outHasHistory) const;

    /// Compute unscaled history-conditioned taste utility `R_psi(tau | H_bean)` from pre-encoded shots.
    bool scoreRawFromPrecomputed(const SequencePrecomputedShot &queryShot, const SequencePrecomputedHistory &history,
                                 double &outScore) const;

    /// Compute temperature-calibrated taste reward `R_psi(tau | H_bean) / temperature` from pre-encoded shots.
    bool scoreFromPrecomputed(const SequencePrecomputedShot &queryShot, const SequencePrecomputedHistory &history,
                              double &outScore) const;

  private:
    bool loaded_ = false;
    bool isTcnV2_ = false;
    std::size_t inDim_ = SEQ_REWARD_IN_DIM;
    std::size_t termDim_ = SEQ_REWARD_TERM_DIM;
    std::size_t tcnKernelSize_ = 1u;
    std::size_t tcnDilation2_ = 1u;
    std::size_t stepHiddenDim_ = 0;
    std::size_t embDim_ = 0;
    std::size_t phiHiddenDim_ = 0;
    std::size_t maxHistoryPairs_ = 10;

    float logLengthscale_ = 0.0f;
    float kernelWeight_ = 1.0f;
    float temperature_ = 1.0f;
    float priorStrength_ = 2.0f;
    float localPriorDecay_ = 0.0f;

    std::vector<float> stepSkipW_; // [H * 13] when isTcnV2_
    std::vector<float> stepSkipB_; // [H] when isTcnV2_
    std::vector<float> stepFc1W_;  // [H * 10] (v1) or [H * (5*13)] (v2)
    std::vector<float> stepFc1B_; // [H]
    std::vector<float> stepLn1W_; // [H]
    std::vector<float> stepLn1B_; // [H]
    std::vector<float> stepFc2W_; // [H * H]
    std::vector<float> stepFc2B_; // [H]
    std::vector<float> stepLn2W_; // [H]
    std::vector<float> stepLn2B_; // [H]
    std::vector<float> stepRewW_; // [H]
    float stepRewB_ = 0.0f;

    std::vector<float> termFc1W_; // [H * (2H + 8)]
    std::vector<float> termFc1B_; // [H]
    std::vector<float> termLnW_;  // [H]
    std::vector<float> termLnB_;  // [H]
    std::vector<float> termFc2W_; // [H]
    float termFc2B_ = 0.0f;

    std::vector<float> baseFcW_; // [E * (2H + 8)]
    std::vector<float> baseFcB_; // [E]
    std::vector<float> baseLnW_; // [E]
    std::vector<float> baseLnB_; // [E]

    std::vector<float> phiFc1W_; // [P_H * 2E]
    std::vector<float> phiFc1B_; // [P_H]
    std::vector<float> phiLnW_;  // [P_H]
    std::vector<float> phiLnB_;  // [P_H]
    std::vector<float> phiFc2W_; // [E * P_H]
    std::vector<float> phiFc2B_; // [E]
};

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_SEQUENCE_RBRL_ENCODER_H
