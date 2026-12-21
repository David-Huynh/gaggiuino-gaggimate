#include "FollowerValueSurface.h"
#include "PuckHydraulicsKalman.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace EspressoRL {

namespace {

inline bool fvReadU32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::uint32_t &out) {
    if (offset + 4u > size) {
        return false;
    }
    out = static_cast<std::uint32_t>(buf[offset]) | (static_cast<std::uint32_t>(buf[offset + 1u]) << 8u) |
          (static_cast<std::uint32_t>(buf[offset + 2u]) << 16u) |
          (static_cast<std::uint32_t>(buf[offset + 3u]) << 24u);
    offset += 4u;
    return true;
}

inline bool fvReadF32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, float &out) {
    std::uint32_t bits = 0u;
    if (!fvReadU32LE(buf, size, offset, bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(float));
    return std::isfinite(out);
}

inline bool fvReadF32VecLE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::vector<float> &dst,
                           std::size_t count) {
    if (count > (size - offset) / 4u) {
        return false;
    }
    dst.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (!fvReadF32LE(buf, size, offset, dst[i])) {
            dst.clear();
            return false;
        }
    }
    return true;
}

void linearLayerNormSilu(const float *in, std::size_t inDim, const float *w, const float *b, const float *lnW,
                         const float *lnB, float *out, std::size_t outDim) {
    float mean = 0.0f;
    for (std::size_t r = 0u; r < outDim; ++r) {
        float acc = b[r];
        const float *wRow = w + r * inDim;
        for (std::size_t c = 0u; c < inDim; ++c) {
            acc += in[c] * wRow[c];
        }
        out[r] = acc;
        mean += acc;
    }
    mean /= static_cast<float>(outDim);
    float var = 0.0f;
    for (std::size_t r = 0u; r < outDim; ++r) {
        const float d = out[r] - mean;
        var += d * d;
    }
    var /= static_cast<float>(outDim);
    const float invStd = 1.0f / std::sqrt(var + 1e-5f);
    for (std::size_t r = 0u; r < outDim; ++r) {
        const float z = ((out[r] - mean) * invStd) * lnW[r] + lnB[r];
        const float zc = std::clamp(z, -40.0f, 40.0f);
        out[r] = zc / (1.0f + std::exp(-zc));
    }
}

void buildFeatures(double logG0, double doseG, const BrewStylePrior &style, double targetYieldHintG,
                   double temperatureC, std::size_t inputDim, float *outFeat) {
    for (std::size_t i = FOLLOWER_VALUE_BASE_FEAT_DIM; i < inputDim; ++i) {
        outFeat[i] = 0.0f;
    }
    const float lg = static_cast<float>(std::clamp(logG0, PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX));
    const float dose = static_cast<float>(std::clamp(doseG, 6.0, 30.0));
    const float yHint = (std::isfinite(targetYieldHintG) && targetYieldHintG > 0.0)
                            ? static_cast<float>(std::clamp(targetYieldHintG, 12.0, 120.0))
                            : std::clamp(dose * style.defaultBrewRatio, 15.0f, 85.0f);
    const float ratio = std::clamp(yHint / std::max(dose, 1.0f), 0.8f, 6.0f);
    const float temp = (std::isfinite(temperatureC) && temperatureC > 0.0)
                           ? static_cast<float>(std::clamp(temperatureC, 70.0, 105.0))
                           : style.defaultTemperatureC;
    const float modeFlag = (style.primaryPumpMode == StylePumpMode::Flow)
                               ? 1.0f
                               : ((style.primaryPumpMode == StylePumpMode::Adaptive) ? 0.5f : 0.0f);

    outFeat[0] = lg * 0.5f;
    outFeat[1] = (dose - 18.0f) * 0.25f;
    outFeat[2] = ratio - 2.2f;
    outFeat[3] = (temp - 92.0f) / 6.0f;
    outFeat[4] = style.maxPressureBar * 0.1f;
    outFeat[5] = style.minPressureBar * 0.1f;
    outFeat[6] = style.maxFlowMlS / 6.0f;
    outFeat[7] = modeFlag;
}

} // namespace

void FollowerValueSurface::clear() {
    loaded_ = false;
    inputDim_ = 0u;
    hiddenDim_ = 0u;
    historyDim_ = 0u;
    fc1W_.clear();
    fc1B_.clear();
    ln1W_.clear();
    ln1B_.clear();
    fc2W_.clear();
    fc2B_.clear();
    ln2W_.clear();
    ln2B_.clear();
    headW_.clear();
    headB_.clear();
}

bool FollowerValueSurface::loadFromBinary(const std::uint8_t *data, std::size_t size, const std::uint8_t *publicKey,
                                          bool requireSignature) {
    clear();
    if (data == nullptr || size < BIN_HEADER_SIZE || size > MAX_FV_BIN_BYTES) {
        return false;
    }

    std::size_t hdrOff = 0u;
    std::uint32_t magic = 0u, version = 0u, flags = 0u, payloadBytes = 0u, expectedCrc = 0u;
    if (!fvReadU32LE(data, size, hdrOff, magic) || !fvReadU32LE(data, size, hdrOff, version) ||
        !fvReadU32LE(data, size, hdrOff, flags) || !fvReadU32LE(data, size, hdrOff, payloadBytes) ||
        !fvReadU32LE(data, size, hdrOff, expectedCrc)) {
        return false;
    }
    if (magic != FV_BIN_MAGIC || version != BIN_FORMAT_VERSION) {
        return false;
    }
    if ((flags & ~BIN_FLAG_SIGNED) != 0u) {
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

    std::size_t off = 0u;
    std::uint32_t inD = 0u, hidD = 0u, histD = 0u;
    if (!fvReadU32LE(payload, payloadBytes, off, inD) || !fvReadU32LE(payload, payloadBytes, off, hidD) ||
        !fvReadU32LE(payload, payloadBytes, off, histD)) {
        return false;
    }
    if (inD != FOLLOWER_VALUE_BASE_FEAT_DIM + histD || hidD < 8u || hidD > 256u || histD > 64u) {
        return false;
    }

    const std::size_t d = static_cast<std::size_t>(inD);
    const std::size_t h = static_cast<std::size_t>(hidD);
    if (!fvReadF32VecLE(payload, payloadBytes, off, fc1W_, h * d) ||
        !fvReadF32VecLE(payload, payloadBytes, off, fc1B_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, ln1W_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, ln1B_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, fc2W_, h * h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, fc2B_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, ln2W_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, ln2B_, h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, headW_, 4u * h) ||
        !fvReadF32VecLE(payload, payloadBytes, off, headB_, 4u)) {
        clear();
        return false;
    }
    if (off != static_cast<std::size_t>(payloadBytes)) {
        clear();
        return false;
    }

    inputDim_ = d;
    hiddenDim_ = h;
    historyDim_ = static_cast<std::size_t>(histD);
    loaded_ = true;
    return true;
}

bool FollowerValueSurface::forwardRaw(const float *features, FollowerValuePrediction &outPred) const {
    if (!loaded_ || features == nullptr) {
        return false;
    }
    for (std::size_t i = 0u; i < inputDim_; ++i) {
        if (!std::isfinite(features[i])) {
            return false;
        }
    }

    // Use zero-allocation stack scratch buffers for all typical hidden sizes (<=128, production is 64)
    // and execute the entire MLP in hardware single-precision float (matching Python float32 predict_batch
    // and avoiding software-emulated double on ESP32-S3 Xtensa LX7).
    static constexpr std::size_t kStackHiddenCap = 128u;
    float h1Stack[kStackHiddenCap];
    float h2Stack[kStackHiddenCap];
    std::vector<float> h1Heap;
    std::vector<float> h2Heap;
    float *h1 = h1Stack;
    float *h2 = h2Stack;
    if (hiddenDim_ > kStackHiddenCap) {
        h1Heap.resize(hiddenDim_);
        h2Heap.resize(hiddenDim_);
        h1 = h1Heap.data();
        h2 = h2Heap.data();
    }

    linearLayerNormSilu(features, inputDim_, fc1W_.data(), fc1B_.data(), ln1W_.data(), ln1B_.data(), h1, hiddenDim_);
    linearLayerNormSilu(h1, hiddenDim_, fc2W_.data(), fc2B_.data(), ln2W_.data(), ln2B_.data(), h2, hiddenDim_);

    float raw[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (std::size_t r = 0u; r < 4u; ++r) {
        float acc = headB_[r];
        const float *wRow = headW_.data() + r * hiddenDim_;
        for (std::size_t c = 0u; c < hiddenDim_; ++c) {
            acc += h2[c] * wRow[c];
        }
        raw[r] = acc;
    }

    const float sp = std::log1p(std::exp(-std::fabs(raw[1]))) + std::max(raw[1], 0.0f);
    const float sig = 1.0f / (1.0f + std::exp(-std::clamp(raw[2], -40.0f, 40.0f)));
    outPred.expectedReward = static_cast<double>(raw[0]);
    outPred.rewardStd = static_cast<double>(0.02f + sp);
    outPred.timeoutProb = static_cast<double>(sig);
    outPred.expectedDurationS = static_cast<double>(std::clamp(30.0f + 25.0f * raw[3], 6.0f, 65.0f));
    return std::isfinite(outPred.expectedReward) && std::isfinite(outPred.rewardStd) &&
           std::isfinite(outPred.timeoutProb) && std::isfinite(outPred.expectedDurationS);
}

bool FollowerValueSurface::predict(double logG0, double doseG, const BrewStylePrior &stylePrior,
                                   FollowerValuePrediction &outPred, double targetYieldHintG,
                                   double temperatureC) const {
    if (!loaded_ || !std::isfinite(logG0) || !std::isfinite(doseG) || inputDim_ > FOLLOWER_VALUE_BASE_FEAT_DIM + 64u) {
        return false;
    }
    float feat[FOLLOWER_VALUE_BASE_FEAT_DIM + 64u];
    buildFeatures(logG0, doseG, stylePrior, targetYieldHintG, temperatureC, inputDim_, feat);
    return forwardRaw(feat, outPred);
}

bool FollowerValueSurface::expectedValueUnderGaussianLogG0(double meanLogG0, double stdLogG0, double doseG,
                                                           const BrewStylePrior &stylePrior,
                                                           FollowerValuePrediction &outPred, double targetYieldHintG,
                                                           double temperatureC) const {
    if (!loaded_ || !std::isfinite(meanLogG0) || !std::isfinite(stdLogG0) || !std::isfinite(doseG)) {
        return false;
    }
    const double sig = std::max(0.0, stdLogG0);
    if (sig < 1e-4) {
        return predict(meanLogG0, doseG, stylePrior, outPred, targetYieldHintG, temperatureC);
    }

    static constexpr double kNodes[5] = {-2.0201828704560856, -0.9585724646138185, 0.0, 0.9585724646138185,
                                         2.0201828704560856};
    static constexpr double kWeights[5] = {0.011257411327720689, 0.22207592200561264, 0.5333333333333333,
                                           0.22207592200561264, 0.011257411327720689};

    FollowerValuePrediction pts[5];
    double expR = 0.0, expTo = 0.0, expDur = 0.0;
    for (int k = 0; k < 5; ++k) {
        if (!predict(meanLogG0 + sig * kNodes[k], doseG, stylePrior, pts[k], targetYieldHintG, temperatureC)) {
            return false;
        }
        expR += kWeights[k] * pts[k].expectedReward;
        expTo += kWeights[k] * pts[k].timeoutProb;
        expDur += kWeights[k] * pts[k].expectedDurationS;
    }
    double varR = 0.0;
    for (int k = 0; k < 5; ++k) {
        const double dr = pts[k].expectedReward - expR;
        varR += kWeights[k] * (pts[k].rewardStd * pts[k].rewardStd + dr * dr);
    }
    outPred.expectedReward = expR;
    outPred.rewardStd = std::sqrt(std::max(1e-6, varR));
    outPred.timeoutProb = std::clamp(expTo, 0.0, 1.0);
    outPred.expectedDurationS = expDur;
    return true;
}

} // namespace EspressoRL
