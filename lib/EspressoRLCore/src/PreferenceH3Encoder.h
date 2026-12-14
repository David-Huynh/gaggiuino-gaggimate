#ifndef ESPRESSORL_CORE_PREFERENCE_H3_ENCODER_H
#define ESPRESSORL_CORE_PREFERENCE_H3_ENCODER_H

#include "Ed25519Verify.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace EspressoRL {

constexpr std::uint32_t H3_BIN_MAGIC = 0x31523348u; // "H3R1" little-endian
constexpr std::uint32_t BIN_FORMAT_VERSION = 1u;
constexpr std::size_t BIN_HEADER_SIZE = 20u;
constexpr std::uint32_t BIN_FLAG_SIGNED = 0x0001u;
constexpr std::uint32_t H3_FLAG_USE_LOCAL_OVERRIDE = 0x0002u;
constexpr std::uint32_t H3_FLAG_HAS_INTERACTION_PRIOR = 0x0004u;
constexpr std::size_t MAX_H3_BIN_BYTES = 512u * 1024u;

constexpr std::size_t REWARD_FEATURE_DIM = 22u;
constexpr std::size_t TRAJECTORY_FEATURE_DIM = 14u;
constexpr float REWARD_STANDARDIZED_CLIP = 4.0f;
constexpr std::uint8_t REWARD_SYSTEM_INFO_EXTENDED_RECORDING = 1u << 4;

using RewardShotFeatures22 = std::array<float, REWARD_FEATURE_DIM>;

struct HistoricalPreferencePair {
    RewardShotFeatures22 winner{};
    RewardShotFeatures22 loser{};
    float confidence = 1.0f;
};

struct BeanPreferenceHistory {
    std::vector<HistoricalPreferencePair> comparisons;
    std::vector<RewardShotFeatures22> priorShotFeatures;

    bool empty() const { return comparisons.empty() && priorShotFeatures.empty(); }
};

/// Machine-agnostic telemetry sample for 22D H3 preference reward feature extraction.
struct RewardTrajectorySample {
    float elapsedS = 0.0f;
    float pressureBar = 0.0f;
    float pressureTargetBar = 0.0f;
    float beverageFlowGS = 0.0f;
    float weightG = 0.0f;
    float temperatureC = 93.0f;
    bool valveOpen = true;
    std::uint8_t systemInfo = 0;
    float pumpFlowMlS = std::numeric_limits<float>::quiet_NaN();
};

/// Standard IEEE-802.3 CRC32 (matches Python `zlib.crc32` bit-for-bit).
std::uint32_t computeBinaryCrc32(const std::uint8_t *data, std::size_t len);

/// Compute canonical 22D hydraulic + puck-conductance features from any machine trajectory.
/// Filters extended-recording samples, non-finite samples, and post-cup-removal weight drops.
bool extractRewardFeatures22d(const RewardTrajectorySample *samples, std::size_t count, float doseG,
                              RewardShotFeatures22 &outFeatures, float roastLevelCode = 0.0f,
                              float beverageOutG = -1.0f, float shotTimeS = -1.0f, bool hasPressureTarget = true);

/// Pure-STL C++17 runtime for the Distance-Gated Local Override H3 Preference Encoder (`H3R1`).
/// Zero Arduino/ESP-IDF/TFLite dependencies; runs identically on ESP32-S3 and native host.
class PreferenceH3Encoder {
  public:
    PreferenceH3Encoder() = default;

    /// Zero-trust decode & verify an `H3R1` binary buffer (magic, version, flags, CRC32,
    /// optional RFC 8032 Ed25519 signature, shape bounds, finiteness, and exact byte count).
    bool loadFromBinary(const std::uint8_t *data, std::size_t size,
                        const std::uint8_t *publicKey = nullptr, bool requireSignature = false);

    void clear();

    bool isLoaded() const { return loaded_; }
    std::size_t hiddenDim() const { return hiddenDim_; }
    std::size_t embDim() const { return embDim_; }
    std::size_t maxHistoryPairs() const { return maxHistoryPairs_; }
    bool useLocalOverride() const { return useLocalOverride_; }
    bool hasInteractionPrior() const { return hasInteractionPrior_; }
    std::size_t interactionHiddenDim() const { return interactionHiddenDim_; }
    float logLengthscale() const { return logLengthscale_; }
    float kernelWeight() const { return kernelWeight_; }
    float temperature() const { return temperature_; }
    float priorStrength() const { return priorStrength_; }
    float localPriorDecay() const { return localPriorDecay_; }

    /// Standardize one 22D shot feature vector using robust median/IQR stats clipped to [-4, 4].
    bool standardize(const RewardShotFeatures22 &raw, std::array<double, REWARD_FEATURE_DIM> &outStd) const;

    /// Compute one H3 neural embedding `phi([x_std, rel_std])` of length `embDim()`.
    bool encode(const std::array<double, REWARD_FEATURE_DIM> &xStd,
                const std::array<double, REWARD_FEATURE_DIM> &relStd, std::vector<double> &outEmb) const;

    /// Compute unscaled history-conditioned taste utility `R_psi(tau | H_bean)`.
    bool scoreRaw(const RewardShotFeatures22 &features, const BeanPreferenceHistory &history, double &outScore) const;

    /// Compute temperature-calibrated taste reward `R_psi(tau | H_bean) / temperature`.
    bool score(const RewardShotFeatures22 &features, const BeanPreferenceHistory &history, double &outScore) const;

    /// Compute standardized bean-history mean `x_mean_s` matching Python `build_bean_taste_context` / `score_raw`.
    /// When `useOnlyRecentIfNoPriorShots` is true, falls back to the most recent `maxHistoryPairs()` pairs
    /// (matching `build_bean_taste_context`); when false, uses all comparisons (matching `score_raw`).
    bool computeHistoryMeanStd(const BeanPreferenceHistory &history, bool useOnlyRecentIfNoPriorShots,
                               std::array<double, REWARD_FEATURE_DIM> &outMeanStd, bool &outHasHistory) const;

  private:
    bool loaded_ = false;
    std::size_t hiddenDim_ = 0;
    std::size_t embDim_ = 0;
    std::size_t maxHistoryPairs_ = 10;
    bool useLocalOverride_ = false;
    bool hasInteractionPrior_ = false;
    std::size_t interactionHiddenDim_ = 0;
    float logLengthscale_ = 0.0f;
    float kernelWeight_ = 1.0f;
    float temperature_ = 1.0f;
    float priorStrength_ = 2.0f;
    float localPriorDecay_ = 0.0f;

    std::array<float, REWARD_FEATURE_DIM> featureMedian_{};
    std::array<float, REWARD_FEATURE_DIM> featureScale_{};
    std::array<float, REWARD_FEATURE_DIM> gLin_{};
    std::array<float, REWARD_FEATURE_DIM> gQuad_{};
    std::array<float, REWARD_FEATURE_DIM> gRelQuad_{};

    std::vector<float> phiFc1W_; // [H * 44]
    std::vector<float> phiFc1B_; // [H]
    std::vector<float> phiLnW_;  // [H]
    std::vector<float> phiLnB_;  // [H]
    std::vector<float> phiFc2W_; // [E * H]
    std::vector<float> phiFc2B_; // [E]

    std::vector<float> gIntFc1W_; // [H_int * 22]
    std::vector<float> gIntFc1B_; // [H_int]
    std::vector<float> gIntLnW_;  // [H_int]
    std::vector<float> gIntLnB_;  // [H_int]
    std::vector<float> gIntFc2W_; // [H_int]
    float gIntFc2B_ = 0.0f;
};

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_PREFERENCE_H3_ENCODER_H
