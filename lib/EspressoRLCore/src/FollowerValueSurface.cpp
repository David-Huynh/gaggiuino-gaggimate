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

void linearLayerNormSilu(const double *in, std::size_t inDim, const float *w, const float *b, const float *lnW,
                         const float *lnB, double *out, std::size_t outDim) {
    double mean = 0.0;
    for (std::size_t r = 0; r < outDim; ++r) {
        double acc = static_cast<double>(b[r]);
        const float *wRow = w + r * inDim;
        for (std::size_t c = 0; c < inDim; ++c) {
            acc += in[c] * static_cast<double>(wRow[c]);
        }
        out[r] = acc;
        mean += acc;
    }
    mean /= static_cast<double>(outDim);
    double var = 0.0;
    for (std::size_t r = 0; r < outDim; ++r) {
        const double d = out[r] - mean;
        var += d * d;
    }
    var /= static_cast<double>(outDim);
    const double invStd = 1.0 / std::sqrt(var + 1e-5);
    for (std::size_t r = 0; r < outDim; ++r) {
        const double z = ((out[r] - mean) * invStd) * static_cast<double>(lnW[r]) + static_cast<double>(lnB[r]);
        const double zc = std::clamp(z, -40.0, 40.0);
        out[r] = zc / (1.0 + std::exp(-zc));
    }
}

void buildFeatures(double logG0, double doseG, const BrewStylePrior &style, double targetYieldHintG,
                   double temperatureC, std::size_t inputDim, std::vector<float> &outFeat) {
    outFeat.assign(inputDim, 0.0f);
    const double lg = std::clamp(logG0, PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
    const double dose = std::clamp(doseG, 6.0, 30.0);
    const double yHint = (std::isfinite(targetYieldHintG) && targetYieldHintG > 0.0)
                             ? std::clamp(targetYieldHintG, 12.0, 120.0)
                             : std::clamp(dose * static_cast<double>(style.defaultBrewRatio), 15.0, 85.0);
    const double ratio = std::clamp(yHint / std::max(dose, 1.0), 0.8, 6.0);
    const double temp = (std::isfinite(temperatureC) && temperatureC > 0.0)
                            ? std::clamp(temperatureC, 70.0, 105.0)
                            : static_cast<double>(style.defaultTemperatureC);
    const float modeFlag = (style.primaryPumpMode == StylePumpMode::Flow)
                               ? 1.0f
                               : ((style.primaryPumpMode == StylePumpMode::Adaptive) ? 0.5f : 0.0f);

    outFeat[0] = static_cast<float>(lg / 2.0);
    outFeat[1] = static_cast<float>((dose - 18.0) / 4.0);
    outFeat[2] = static_cast<float>((ratio - 2.2) / 1.0);
    outFeat[3] = static_cast<float>((temp - 92.0) / 6.0);
    outFeat[4] = style.maxPressureBar / 10.0f;
    outFeat[5] = style.minPressureBar / 10.0f;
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
    std::vector<double> x(inputDim_, 0.0);
    for (std::size_t i = 0; i < inputDim_; ++i) {
        if (!std::isfinite(features[i])) {
            return false;
        }
        x[i] = static_cast<double>(features[i]);
    }
    std::vector<double> h1(hiddenDim_, 0.0);
    std::vector<double> h2(hiddenDim_, 0.0);
    linearLayerNormSilu(x.data(), inputDim_, fc1W_.data(), fc1B_.data(), ln1W_.data(), ln1B_.data(), h1.data(),
                        hiddenDim_);
    linearLayerNormSilu(h1.data(), hiddenDim_, fc2W_.data(), fc2B_.data(), ln2W_.data(), ln2B_.data(), h2.data(),
                        hiddenDim_);

    double raw[4] = {0.0, 0.0, 0.0, 0.0};
    for (std::size_t r = 0; r < 4u; ++r) {
        double acc = static_cast<double>(headB_[r]);
        const float *wRow = headW_.data() + r * hiddenDim_;
        for (std::size_t c = 0; c < hiddenDim_; ++c) {
            acc += h2[c] * static_cast<double>(wRow[c]);
        }
        raw[r] = acc;
    }

    const double sp = std::log1p(std::exp(-std::fabs(raw[1]))) + std::max(raw[1], 0.0);
    const double sig = 1.0 / (1.0 + std::exp(-std::clamp(raw[2], -40.0, 40.0)));
    outPred.expectedReward = raw[0];
    outPred.rewardStd = 0.02 + sp;
    outPred.timeoutProb = sig;
    outPred.expectedDurationS = std::clamp(30.0 + 25.0 * raw[3], 6.0, 65.0);
    return std::isfinite(outPred.expectedReward) && std::isfinite(outPred.rewardStd) &&
           std::isfinite(outPred.timeoutProb) && std::isfinite(outPred.expectedDurationS);
}

bool FollowerValueSurface::predict(double logG0, double doseG, const BrewStylePrior &stylePrior,
                                   FollowerValuePrediction &outPred, double targetYieldHintG,
                                   double temperatureC) const {
    if (!loaded_ || !std::isfinite(logG0) || !std::isfinite(doseG)) {
        return false;
    }
    std::vector<float> feat;
    buildFeatures(logG0, doseG, stylePrior, targetYieldHintG, temperatureC, inputDim_, feat);
    return forwardRaw(feat.data(), outPred);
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
