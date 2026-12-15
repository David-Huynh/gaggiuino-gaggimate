#ifndef ESPRESSORL_CORE_FOLLOWER_VALUE_SURFACE_H
#define ESPRESSORL_CORE_FOLLOWER_VALUE_SURFACE_H

#include "NeubayActorRuntime.h"
#include "PreferenceH3Encoder.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace EspressoRL {

constexpr std::uint32_t FV_BIN_MAGIC = 0x31535646u; // "FVS1" little-endian
constexpr std::size_t MAX_FV_BIN_BYTES = 128u * 1024u;
constexpr std::size_t FOLLOWER_VALUE_BASE_FEAT_DIM = 8u;

struct FollowerValuePrediction {
    double expectedReward = 0.0;
    double rewardStd = 0.2;
    double timeoutProb = 0.0;
    double expectedDurationS = 30.0;
};

/// Pure-STL C++17 runtime for the distilled Stackelberg Follower Value Surface `V^{pi*}` (`FVS1`).
/// Zero Arduino/ESP-IDF/TFLite dependencies; exact bit-parity with Python `FollowerValueSurfaceArtifact`.
class FollowerValueSurface {
  public:
    FollowerValueSurface() = default;

    /// Zero-trust decode & verify an `FVS1` binary buffer (magic, version, flags, CRC32,
    /// optional RFC 8032 Ed25519 signature, dimension bounds, finiteness, and exact byte count).
    bool loadFromBinary(const std::uint8_t *data, std::size_t size, const std::uint8_t *publicKey = nullptr,
                        bool requireSignature = false);

    void clear();

    bool isLoaded() const { return loaded_; }
    std::size_t inputDim() const { return inputDim_; }
    std::size_t hiddenDim() const { return hiddenDim_; }
    std::size_t historyDim() const { return historyDim_; }

    /// Point prediction at `(logG0, doseG, stylePrior)`.
    bool predict(double logG0, double doseG, const BrewStylePrior &stylePrior, FollowerValuePrediction &outPred,
                 double targetYieldHintG = -1.0, double temperatureC = -1.0) const;

    /// 5-point Gauss-Hermite expectation integrating over `logG0 ~ N(meanLogG0, stdLogG0^2)`.
    bool expectedValueUnderGaussianLogG0(double meanLogG0, double stdLogG0, double doseG,
                                         const BrewStylePrior &stylePrior, FollowerValuePrediction &outPred,
                                         double targetYieldHintG = -1.0, double temperatureC = -1.0) const;

  private:
    bool forwardRaw(const float *features, FollowerValuePrediction &outPred) const;

    bool loaded_ = false;
    std::size_t inputDim_ = 0u;
    std::size_t hiddenDim_ = 0u;
    std::size_t historyDim_ = 0u;

    std::vector<float> fc1W_;
    std::vector<float> fc1B_;
    std::vector<float> ln1W_;
    std::vector<float> ln1B_;
    std::vector<float> fc2W_;
    std::vector<float> fc2B_;
    std::vector<float> ln2W_;
    std::vector<float> ln2B_;
    std::vector<float> headW_;
    std::vector<float> headB_;
};

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_FOLLOWER_VALUE_SURFACE_H
