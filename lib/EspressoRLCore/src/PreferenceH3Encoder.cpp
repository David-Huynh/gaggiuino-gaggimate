#include "PreferenceH3Encoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace EspressoRL {

namespace {

inline bool h3ReadU32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::uint32_t &out) {
    if (offset + 4u > size) {
        return false;
    }
    out = static_cast<std::uint32_t>(buf[offset]) | (static_cast<std::uint32_t>(buf[offset + 1u]) << 8u) |
          (static_cast<std::uint32_t>(buf[offset + 2u]) << 16u) |
          (static_cast<std::uint32_t>(buf[offset + 3u]) << 24u);
    offset += 4u;
    return true;
}

inline bool h3ReadF32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, float &out) {
    std::uint32_t bits = 0;
    if (!h3ReadU32LE(buf, size, offset, bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(float));
    return std::isfinite(out);
}

inline bool h3ReadF32ArrayLE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, float *dst,
                             std::size_t count) {
    if (count > (size - offset) / 4u) {
        return false;
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (!h3ReadF32LE(buf, size, offset, dst[i])) {
            return false;
        }
    }
    return true;
}

inline bool isFinite22(const RewardShotFeatures22 &v) {
    for (float x : v) {
        if (!std::isfinite(x)) {
            return false;
        }
    }
    return true;
}

inline double linearInterpolate(const std::vector<double> &xs, const std::vector<double> &ys, double u) {
    const std::size_t n = xs.size();
    if (n == 0) {
        return 0.0;
    }
    if (n == 1 || u <= xs.front()) {
        return ys.front();
    }
    if (u >= xs.back()) {
        return ys.back();
    }
    auto it = std::upper_bound(xs.begin(), xs.end(), u);
    const std::size_t hi = static_cast<std::size_t>(it - xs.begin());
    const std::size_t lo = hi - 1u;
    const double dx = xs[hi] - xs[lo];
    if (dx <= 1e-12) {
        return ys[lo];
    }
    const double frac = (u - xs[lo]) / dx;
    return ys[lo] + frac * (ys[hi] - ys[lo]);
}

inline double numpyPercentileLinear(std::vector<double> vals, double qPct) {
    if (vals.empty()) {
        return 0.0;
    }
    std::sort(vals.begin(), vals.end());
    if (vals.size() == 1u) {
        return vals[0];
    }
    const double pos = std::clamp(qPct / 100.0, 0.0, 1.0) * static_cast<double>(vals.size() - 1u);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
    const double frac = pos - static_cast<double>(lo);
    return vals[lo] + frac * (vals[hi] - vals[lo]);
}

inline double bandMean(const std::vector<double> &values, const std::vector<double> &progress, double lo, double hi,
                       double fallback) {
    double sum = 0.0;
    std::size_t cnt = 0;
    for (std::size_t i = 0; i < values.size(); ++i) {
        const double pr = progress[i];
        const bool inBand = (hi >= 1.0) ? (pr >= lo && pr <= hi) : (pr >= lo && pr < hi);
        if (inBand) {
            sum += values[i];
            ++cnt;
        }
    }
    return (cnt > 0u) ? (sum / static_cast<double>(cnt)) : fallback;
}

} // namespace

std::uint32_t computeBinaryCrc32(const std::uint8_t *data, std::size_t len) {
    std::uint32_t crc = 0xFFFFFFFFu;
    if (data == nullptr) {
        return 0u;
    }
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1u) ? ((crc >> 1u) ^ 0xEDB88320u) : (crc >> 1u);
        }
    }
    return ~crc;
}

bool extractRewardFeatures22d(const RewardTrajectorySample *samples, std::size_t count, float doseG,
                              RewardShotFeatures22 &outFeatures, float roastLevelCode, float beverageOutG,
                              float shotTimeS, bool hasPressureTarget) {
    if (samples == nullptr || count < 2u || !std::isfinite(doseG) || doseG <= 0.1f || doseG > 100.0f ||
        !std::isfinite(roastLevelCode)) {
        return false;
    }

    std::vector<std::size_t> validIdx;
    validIdx.reserve(count);
    double maxW = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto &s = samples[i];
        if ((s.systemInfo & REWARD_SYSTEM_INFO_EXTENDED_RECORDING) != 0u) {
            continue;
        }
        if (!std::isfinite(s.elapsedS) || !std::isfinite(s.pressureBar) || !std::isfinite(s.beverageFlowGS) ||
            !std::isfinite(s.weightG)) {
            continue;
        }
        const double w = static_cast<double>(s.weightG);
        if (w + 1.0 < maxW) {
            continue;
        }
        if (w > maxW) {
            maxW = w;
        }
        validIdx.push_back(i);
    }
    if (validIdx.size() < 2u) {
        return false;
    }

    const std::size_t m = validIdx.size();
    std::vector<double> tV(m), pV(m), qV(m), wV(m), tempV(m);
    std::vector<double> tRaw(m), pRaw20(m), ptRaw20(m), qRaw20(m);
    std::vector<bool> valveV(m);

    double maxWV = 0.0;
    for (std::size_t k = 0; k < m; ++k) {
        const auto &s = samples[validIdx[k]];
        const double t = static_cast<double>(s.elapsedS);
        const double p = static_cast<double>(s.pressureBar);
        const double q = static_cast<double>(s.beverageFlowGS);
        const double w = static_cast<double>(s.weightG);
        const double tc = static_cast<double>(s.temperatureC);
        tRaw[k] = t;
        tV[k] = std::clamp(t, 0.0, 300.0);
        pV[k] = std::clamp(p, 0.0, 15.0);
        qV[k] = std::clamp(q, 0.0, 12.0);
        wV[k] = std::clamp(w, 0.0, 300.0);
        tempV[k] = (std::isfinite(tc) && tc >= 60.0 && tc <= 110.0) ? tc : 93.0;
        valveV[k] = s.valveOpen;

        pRaw20[k] = std::clamp(p, 0.0, 20.0);
        if (hasPressureTarget && std::isfinite(s.pressureTargetBar)) {
            ptRaw20[k] = std::clamp(static_cast<double>(s.pressureTargetBar), 0.0, 20.0);
        } else {
            ptRaw20[k] = pRaw20[k];
        }
        qRaw20[k] = std::clamp(q, 0.0, 20.0);
        if (wV[k] > maxWV) {
            maxWV = wV[k];
        }
    }

    // ---- Part 1: Canonical 14D trajectory features ----
    const double dose = static_cast<double>(doseG);
    double finalWeight =
        (std::isfinite(beverageOutG) && beverageOutG > 0.0f) ? static_cast<double>(beverageOutG) : maxWV;
    finalWeight = std::clamp(finalWeight, 0.5, 300.0);
    const double brewRatio = std::clamp(finalWeight / dose, 0.2, 20.0);

    double totalTime = (std::isfinite(shotTimeS) && shotTimeS > 0.0f) ? static_cast<double>(shotTimeS)
                                                                      : (tV.back() - tV.front());
    totalTime = std::clamp(totalTime, 1.0, 180.0);

    double ttfd = std::min(totalTime, 10.0);
    for (std::size_t k = 0; k < m; ++k) {
        if (wV[k] >= 0.5) {
            ttfd = tV[k] - tV.front();
            break;
        }
    }
    ttfd = std::clamp(ttfd, 0.0, totalTime);

    std::vector<std::size_t> activeIdx;
    activeIdx.reserve(m);
    for (std::size_t k = 0; k < m; ++k) {
        if (valveV[k] && pV[k] >= 1.0 && (wV[k] >= 0.5 || qV[k] >= 0.15)) {
            activeIdx.push_back(k);
        }
    }
    if (activeIdx.size() < 2u) {
        activeIdx.clear();
        for (std::size_t k = 0; k < m; ++k) {
            if (valveV[k] && pV[k] >= 0.5) {
                activeIdx.push_back(k);
            }
        }
    }
    if (activeIdx.size() < 2u) {
        activeIdx.clear();
        for (std::size_t k = 0; k < m; ++k) {
            activeIdx.push_back(k);
        }
    }

    const std::size_t na = activeIdx.size();
    std::vector<double> qAct(na), pAct(na), progAct(na);
    double sumQ = 0.0, sumP = 0.0, sumTemp = 0.0;
    double peakP = pV[activeIdx[0]];
    const double progDenom = std::max(finalWeight, 1.0);
    for (std::size_t i = 0; i < na; ++i) {
        const std::size_t k = activeIdx[i];
        qAct[i] = qV[k];
        pAct[i] = pV[k];
        progAct[i] = std::clamp(wV[k] / progDenom, 0.0, 1.0);
        sumQ += qAct[i];
        sumP += pAct[i];
        sumTemp += tempV[k];
        if (pAct[i] > peakP) {
            peakP = pAct[i];
        }
    }
    const double meanFlow = sumQ / static_cast<double>(na);
    const double meanP = sumP / static_cast<double>(na);
    const double meanTemp = sumTemp / static_cast<double>(na);

    const double earlyFlow = bandMean(qAct, progAct, 0.0, 1.0 / 3.0, meanFlow);
    const double midFlow = bandMean(qAct, progAct, 1.0 / 3.0, 2.0 / 3.0, meanFlow);
    const double lateFlow = bandMean(qAct, progAct, 2.0 / 3.0, 1.0, meanFlow);
    const double flowSlope = lateFlow - earlyFlow;

    const double tailP = bandMean(pAct, progAct, 0.75, 1.0, pAct.back());
    const double pressureDecline = std::clamp(peakP - tailP, -5.0, 15.0);

    double flowRoughness = 0.0;
    if (na >= 2u) {
        double sqSum = 0.0;
        for (std::size_t i = 1; i < na; ++i) {
            const double d = qAct[i] - qAct[i - 1u];
            sqSum += d * d;
        }
        flowRoughness = std::sqrt(sqSum / static_cast<double>(na - 1u));
    }

    // ---- Part 2: 8D Hydraulic conductance, breakdown, tracking, and roast features ----
    std::size_t activeValveCount = 0;
    std::size_t lastValvePos = 0;
    for (std::size_t k = 0; k < m; ++k) {
        if (valveV[k]) {
            ++activeValveCount;
            lastValvePos = k;
        }
    }
    std::size_t endPos = (activeValveCount >= 2u) ? (lastValvePos + 1u) : m;
    endPos = std::max<std::size_t>(2u, std::min<std::size_t>(endPos, m));

    std::vector<double> srcU(endPos), pA(endPos), ptA(endPos), gRaw(endPos), dgRaw(endPos, 0.0);
    for (std::size_t i = 0; i < endPos; ++i) {
        srcU[i] = static_cast<double>(i) / static_cast<double>(endPos - 1u);
        pA[i] = pRaw20[i];
        ptA[i] = ptRaw20[i];
        gRaw[i] = std::clamp(qRaw20[i] / std::sqrt(std::max(pA[i], 0.25)), 0.0, 4.0);
    }
    for (std::size_t i = 1; i < endPos; ++i) {
        const double dt = std::max(tRaw[i] - tRaw[i - 1u], 1e-3);
        dgRaw[i] = std::clamp((gRaw[i] - gRaw[i - 1u]) / dt, -4.0, 4.0);
    }

    constexpr std::size_t kSteps = 64u;
    std::array<double, kSteps> p64{}, pt64{}, g64{}, dg64{};
    for (std::size_t j = 0; j < kSteps; ++j) {
        const double u = static_cast<double>(j) / static_cast<double>(kSteps - 1u);
        p64[j] = linearInterpolate(srcU, pA, u);
        pt64[j] = linearInterpolate(srcU, ptA, u);
        g64[j] = linearInterpolate(srcU, gRaw, u);
        dg64[j] = linearInterpolate(srcU, dgRaw, u);
    }

    double sumG = 0.0, peakG = g64[0];
    double sumPreinf = 0.0, sumTrackErr = 0.0;
    for (std::size_t j = 0; j < kSteps; ++j) {
        sumG += g64[j];
        if (g64[j] > peakG) {
            peakG = g64[j];
        }
        if (p64[j] < 3.0) {
            sumPreinf += 1.0;
        }
        sumTrackErr += std::fabs(p64[j] - pt64[j]);
    }
    const double meanG = sumG / static_cast<double>(kSteps);
    const double preinfFrac = sumPreinf / static_cast<double>(kSteps);
    const double pTrackErr = sumTrackErr / static_cast<double>(kSteps);

    double earlyG = 0.0, midG = 0.0, lateG = 0.0;
    for (std::size_t j = 8u; j < 24u; ++j) {
        earlyG += g64[j];
    }
    earlyG /= 16.0;
    for (std::size_t j = 24u; j < 44u; ++j) {
        midG += g64[j];
    }
    midG /= 20.0;
    for (std::size_t j = 44u; j < 60u; ++j) {
        lateG += g64[j];
    }
    lateG /= 16.0;

    const double gSlope = lateG - earlyG;
    const double gBreakdownRatio = std::clamp(lateG / std::max(midG, 0.05), 0.0, 5.0);

    std::vector<double> dgTail(dg64.begin() + 8, dg64.end());
    const double p95Dg = numpyPercentileLinear(dgTail, 95.0);

    const double rc = static_cast<double>(roastLevelCode);
    const double roastNorm = (rc >= 1.0 && rc <= 5.0) ? ((rc - 3.0) / 2.0) : 0.0;

    const std::array<double, REWARD_FEATURE_DIM> rawVals = {
        brewRatio,      dose,            totalTime, ttfd,     meanFlow,        earlyFlow,    midFlow,   lateFlow,
        flowSlope,      peakP,           meanP,     pressureDecline, flowRoughness, meanTemp, meanG,     peakG,
        gSlope,         gBreakdownRatio, p95Dg,     preinfFrac, pTrackErr,     roastNorm,
    };
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        if (!std::isfinite(rawVals[i])) {
            return false;
        }
        outFeatures[i] = static_cast<float>(rawVals[i]);
    }
    return true;
}

void PreferenceH3Encoder::clear() {
    loaded_ = false;
    hiddenDim_ = 0;
    embDim_ = 0;
    maxHistoryPairs_ = 10;
    useLocalOverride_ = false;
    hasInteractionPrior_ = false;
    interactionHiddenDim_ = 0;
    logLengthscale_ = 0.0f;
    kernelWeight_ = 1.0f;
    temperature_ = 1.0f;
    priorStrength_ = 2.0f;
    localPriorDecay_ = 0.0f;
    featureMedian_.fill(0.0f);
    featureScale_.fill(1.0f);
    gLin_.fill(0.0f);
    gQuad_.fill(0.0f);
    gRelQuad_.fill(0.0f);
    phiFc1W_.clear();
    phiFc1B_.clear();
    phiLnW_.clear();
    phiLnB_.clear();
    phiFc2W_.clear();
    phiFc2B_.clear();
    gIntFc1W_.clear();
    gIntFc1B_.clear();
    gIntLnW_.clear();
    gIntLnB_.clear();
    gIntFc2W_.clear();
    gIntFc2B_ = 0.0f;
}

bool PreferenceH3Encoder::loadFromBinary(const std::uint8_t *data, std::size_t size, const std::uint8_t *publicKey,
                                         bool requireSignature) {
    clear();
    if (data == nullptr || size < BIN_HEADER_SIZE || size > MAX_H3_BIN_BYTES) {
        return false;
    }

    std::size_t hdrOff = 0u;
    std::uint32_t magic = 0u, version = 0u, flags = 0u, payloadBytes = 0u, expectedCrc = 0u;
    if (!h3ReadU32LE(data, size, hdrOff, magic) || !h3ReadU32LE(data, size, hdrOff, version) ||
        !h3ReadU32LE(data, size, hdrOff, flags) || !h3ReadU32LE(data, size, hdrOff, payloadBytes) ||
        !h3ReadU32LE(data, size, hdrOff, expectedCrc)) {
        return false;
    }

    if (magic != H3_BIN_MAGIC || version != BIN_FORMAT_VERSION) {
        return false;
    }
    const std::uint32_t knownFlags = BIN_FLAG_SIGNED | H3_FLAG_USE_LOCAL_OVERRIDE | H3_FLAG_HAS_INTERACTION_PRIOR;
    if ((flags & ~knownFlags) != 0u) {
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
    const std::uint32_t actualCrc = computeBinaryCrc32(payload, payloadBytes);
    if (actualCrc != expectedCrc) {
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

    // Parse 36-byte metadata header: <4I5f
    std::size_t off = 0u;
    std::uint32_t featDim = 0u, hDim = 0u, eDim = 0u, maxHist = 0u;
    float logLs = 0.0f, kw = 0.0f, temp = 0.0f, ps = 0.0f, lpd = 0.0f;
    if (!h3ReadU32LE(payload, payloadBytes, off, featDim) || !h3ReadU32LE(payload, payloadBytes, off, hDim) ||
        !h3ReadU32LE(payload, payloadBytes, off, eDim) || !h3ReadU32LE(payload, payloadBytes, off, maxHist) ||
        !h3ReadF32LE(payload, payloadBytes, off, logLs) || !h3ReadF32LE(payload, payloadBytes, off, kw) ||
        !h3ReadF32LE(payload, payloadBytes, off, temp) || !h3ReadF32LE(payload, payloadBytes, off, ps) ||
        !h3ReadF32LE(payload, payloadBytes, off, lpd)) {
        return false;
    }

    if (featDim != REWARD_FEATURE_DIM || hDim < 4u || hDim > 512u || eDim < 4u || eDim > 256u || maxHist < 1u ||
        maxHist > 100u) {
        return false;
    }
    if (temp < 0.05f || temp > 20.0f || ps < 0.05f || ps > 100.0f || lpd < 0.0f || lpd > 1.0f) {
        return false;
    }

    std::array<float, REWARD_FEATURE_DIM> med{}, sc{}, gl{}, gq{}, gr{};
    if (!h3ReadF32ArrayLE(payload, payloadBytes, off, med.data(), REWARD_FEATURE_DIM) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, sc.data(), REWARD_FEATURE_DIM) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, gl.data(), REWARD_FEATURE_DIM) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, gq.data(), REWARD_FEATURE_DIM) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, gr.data(), REWARD_FEATURE_DIM)) {
        return false;
    }
    for (float s : sc) {
        if (s <= 0.0f) {
            return false;
        }
    }

    const std::size_t h = static_cast<std::size_t>(hDim);
    const std::size_t e = static_cast<std::size_t>(eDim);
    std::vector<float> w1(h * 2u * REWARD_FEATURE_DIM);
    std::vector<float> b1(h);
    std::vector<float> lnW(h);
    std::vector<float> lnB(h);
    std::vector<float> w2(e * h);
    std::vector<float> b2(e);

    if (!h3ReadF32ArrayLE(payload, payloadBytes, off, w1.data(), w1.size()) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, b1.data(), b1.size()) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, lnW.data(), lnW.size()) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, lnB.data(), lnB.size()) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, w2.data(), w2.size()) ||
        !h3ReadF32ArrayLE(payload, payloadBytes, off, b2.data(), b2.size())) {
        return false;
    }

    const bool hasInt = (flags & H3_FLAG_HAS_INTERACTION_PRIOR) != 0u;
    std::size_t hInt = 0u;
    std::vector<float> iw1, ib1, ilnW, ilnB, iw2;
    float ib2 = 0.0f;
    if (hasInt) {
        std::uint32_t intDim = 0u;
        if (!h3ReadU32LE(payload, payloadBytes, off, intDim) || intDim < 4u || intDim > 256u) {
            return false;
        }
        hInt = static_cast<std::size_t>(intDim);
        iw1.resize(hInt * REWARD_FEATURE_DIM);
        ib1.resize(hInt);
        ilnW.resize(hInt);
        ilnB.resize(hInt);
        iw2.resize(hInt);
        if (!h3ReadF32ArrayLE(payload, payloadBytes, off, iw1.data(), iw1.size()) ||
            !h3ReadF32ArrayLE(payload, payloadBytes, off, ib1.data(), ib1.size()) ||
            !h3ReadF32ArrayLE(payload, payloadBytes, off, ilnW.data(), ilnW.size()) ||
            !h3ReadF32ArrayLE(payload, payloadBytes, off, ilnB.data(), ilnB.size()) ||
            !h3ReadF32ArrayLE(payload, payloadBytes, off, iw2.data(), iw2.size()) ||
            !h3ReadF32LE(payload, payloadBytes, off, ib2)) {
            return false;
        }
    }
    if (off != payloadBytes) {
        return false; // Reject trailing unread bytes.
    }

    hiddenDim_ = h;
    embDim_ = e;
    maxHistoryPairs_ = static_cast<std::size_t>(maxHist);
    useLocalOverride_ = (flags & H3_FLAG_USE_LOCAL_OVERRIDE) != 0u;
    hasInteractionPrior_ = hasInt;
    interactionHiddenDim_ = hInt;
    logLengthscale_ = logLs;
    kernelWeight_ = kw;
    temperature_ = temp;
    priorStrength_ = ps;
    localPriorDecay_ = lpd;
    featureMedian_ = med;
    featureScale_ = sc;
    gLin_ = gl;
    gQuad_ = gq;
    gRelQuad_ = gr;
    phiFc1W_ = std::move(w1);
    phiFc1B_ = std::move(b1);
    phiLnW_ = std::move(lnW);
    phiLnB_ = std::move(lnB);
    phiFc2W_ = std::move(w2);
    phiFc2B_ = std::move(b2);
    gIntFc1W_ = std::move(iw1);
    gIntFc1B_ = std::move(ib1);
    gIntLnW_ = std::move(ilnW);
    gIntLnB_ = std::move(ilnB);
    gIntFc2W_ = std::move(iw2);
    gIntFc2B_ = ib2;
    loaded_ = true;
    return true;
}

bool PreferenceH3Encoder::standardize(const RewardShotFeatures22 &raw,
                                      std::array<double, REWARD_FEATURE_DIM> &outStd) const {
    if (!loaded_ || !isFinite22(raw)) {
        return false;
    }
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        const float denom = std::max(featureScale_[i], 1e-4f);
        const float z = std::clamp((raw[i] - featureMedian_[i]) / denom, -REWARD_STANDARDIZED_CLIP,
                                   REWARD_STANDARDIZED_CLIP);
        outStd[i] = static_cast<double>(z);
    }
    return true;
}

bool PreferenceH3Encoder::encode(const std::array<double, REWARD_FEATURE_DIM> &xStd,
                                 const std::array<double, REWARD_FEATURE_DIM> &relStd,
                                 std::vector<double> &outEmb) const {
    if (!loaded_) {
        return false;
    }
    std::array<double, 2u * REWARD_FEATURE_DIM> inp{};
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        if (!std::isfinite(xStd[i]) || !std::isfinite(relStd[i])) {
            return false;
        }
        inp[i] = xStd[i];
        inp[REWARD_FEATURE_DIM + i] = relStd[i];
    }

    const std::size_t h = hiddenDim_;
    const std::size_t e = embDim_;
    const std::size_t inDim = 2u * REWARD_FEATURE_DIM;

    std::vector<double> pre(h, 0.0);
    double mean = 0.0;
    for (std::size_t j = 0; j < h; ++j) {
        const float *row = phiFc1W_.data() + j * inDim;
        double acc = static_cast<double>(phiFc1B_[j]);
        for (std::size_t k = 0; k < inDim; ++k) {
            acc += inp[k] * static_cast<double>(row[k]);
        }
        pre[j] = acc;
        mean += acc;
    }
    mean /= static_cast<double>(h);

    double var = 0.0;
    for (std::size_t j = 0; j < h; ++j) {
        const double d = pre[j] - mean;
        var += d * d;
    }
    var /= static_cast<double>(h);
    const double invStd = 1.0 / std::sqrt(var + 1e-5);

    std::vector<double> hidden(h, 0.0);
    for (std::size_t j = 0; j < h; ++j) {
        const double ln = (pre[j] - mean) * invStd * static_cast<double>(phiLnW_[j]) + static_cast<double>(phiLnB_[j]);
        const double xc = std::clamp(ln, -60.0, 60.0);
        hidden[j] = xc / (1.0 + std::exp(-xc)); // SiLU
    }

    outEmb.assign(e, 0.0);
    for (std::size_t i = 0; i < e; ++i) {
        const float *row = phiFc2W_.data() + i * h;
        double acc = static_cast<double>(phiFc2B_[i]);
        for (std::size_t j = 0; j < h; ++j) {
            acc += hidden[j] * static_cast<double>(row[j]);
        }
        outEmb[i] = acc;
    }
    return true;
}

bool PreferenceH3Encoder::computeHistoryMeanStd(const BeanPreferenceHistory &history, bool useOnlyRecentIfNoPriorShots,
                                                std::array<double, REWARD_FEATURE_DIM> &outMeanStd,
                                                bool &outHasHistory) const {
    outMeanStd.fill(0.0);
    outHasHistory = false;
    if (!loaded_) {
        return false;
    }

    std::array<double, REWARD_FEATURE_DIM> tmp{};
    if (!history.priorShotFeatures.empty()) {
        for (const auto &feat : history.priorShotFeatures) {
            if (!standardize(feat, tmp)) {
                return false;
            }
            for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
                outMeanStd[i] += tmp[i];
            }
        }
        const double invN = 1.0 / static_cast<double>(history.priorShotFeatures.size());
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            outMeanStd[i] *= invN;
        }
        outHasHistory = true;
        return true;
    }

    if (history.comparisons.empty()) {
        return true;
    }

    const std::size_t startIdx =
        (useOnlyRecentIfNoPriorShots && history.comparisons.size() > maxHistoryPairs_)
            ? (history.comparisons.size() - maxHistoryPairs_)
            : 0u;
    const std::size_t nPairs = history.comparisons.size() - startIdx;
    for (std::size_t p = startIdx; p < history.comparisons.size(); ++p) {
        if (!standardize(history.comparisons[p].winner, tmp)) {
            return false;
        }
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            outMeanStd[i] += tmp[i];
        }
        if (!standardize(history.comparisons[p].loser, tmp)) {
            return false;
        }
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            outMeanStd[i] += tmp[i];
        }
    }
    const double invPts = 1.0 / static_cast<double>(2u * nPairs);
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        outMeanStd[i] *= invPts;
    }
    outHasHistory = true;
    return true;
}

bool PreferenceH3Encoder::scoreRaw(const RewardShotFeatures22 &features, const BeanPreferenceHistory &history,
                                   double &outScore) const {
    if (!loaded_) {
        return false;
    }
    std::array<double, REWARD_FEATURE_DIM> xStd{};
    if (!standardize(features, xStd)) {
        return false;
    }

    std::array<double, REWARD_FEATURE_DIM> xMeanStd{};
    bool hasHistoryMean = false;
    if (!computeHistoryMeanStd(history, false, xMeanStd, hasHistoryMean)) {
        return false;
    }

    std::array<double, REWARD_FEATURE_DIM> relStd{};
    if (hasHistoryMean) {
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            relStd[i] = xStd[i] - xMeanStd[i];
        }
    }

    double gVal = 0.0;
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        gVal += xStd[i] * static_cast<double>(gLin_[i]) + (xStd[i] * xStd[i]) * static_cast<double>(gQuad_[i]) +
                (relStd[i] * relStd[i]) * static_cast<double>(gRelQuad_[i]);
    }
    if (hasInteractionPrior_) {
        const std::size_t hInt = interactionHiddenDim_;
        std::vector<double> pre(hInt, 0.0);
        double mean = 0.0;
        for (std::size_t j = 0; j < hInt; ++j) {
            const float *row = gIntFc1W_.data() + j * REWARD_FEATURE_DIM;
            double acc = static_cast<double>(gIntFc1B_[j]);
            for (std::size_t k = 0; k < REWARD_FEATURE_DIM; ++k) {
                acc += xStd[k] * static_cast<double>(row[k]);
            }
            pre[j] = acc;
            mean += acc;
        }
        mean /= static_cast<double>(hInt);
        double var = 0.0;
        for (std::size_t j = 0; j < hInt; ++j) {
            const double d = pre[j] - mean;
            var += d * d;
        }
        var /= static_cast<double>(hInt);
        const double invStd = 1.0 / std::sqrt(var + 1e-5);
        double gIntAcc = static_cast<double>(gIntFc2B_);
        for (std::size_t j = 0; j < hInt; ++j) {
            const double ln =
                (pre[j] - mean) * invStd * static_cast<double>(gIntLnW_[j]) + static_cast<double>(gIntLnB_[j]);
            const double xc = std::clamp(ln, -60.0, 60.0);
            const double act = xc / (1.0 + std::exp(-xc)); // SiLU
            gIntAcc += act * static_cast<double>(gIntFc2W_[j]);
        }
        gVal += gIntAcc;
    }

    if (history.comparisons.empty()) {
        outScore = gVal;
        return true;
    }

    const std::size_t startIdx = (history.comparisons.size() > maxHistoryPairs_)
                                     ? (history.comparisons.size() - maxHistoryPairs_)
                                     : 0u;
    const std::size_t nRecent = history.comparisons.size() - startIdx;

    std::vector<double> qEmb;
    if (!encode(xStd, relStd, qEmb)) {
        return false;
    }

    const double clampedLogLs = std::clamp(static_cast<double>(logLengthscale_), -1.5, 2.5);
    const double ls2 = std::exp(2.0 * clampedLogLs);
    const double invEmb = 1.0 / static_cast<double>(embDim_);

    double sLoc = 0.0;
    double dLoc = 0.0;
    std::array<double, REWARD_FEATURE_DIM> wStd{}, lStd{}, wRel{}, lRel{};
    std::vector<double> wEmb, lEmb;

    for (std::size_t p = startIdx; p < history.comparisons.size(); ++p) {
        const auto &obs = history.comparisons[p];
        if (!std::isfinite(obs.confidence) || obs.confidence <= 0.0f || obs.confidence > 5.0f) {
            return false;
        }
        if (!standardize(obs.winner, wStd) || !standardize(obs.loser, lStd)) {
            return false;
        }
        for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
            wRel[i] = wStd[i] - xMeanStd[i];
            lRel[i] = lStd[i] - xMeanStd[i];
        }
        if (!encode(wStd, wRel, wEmb) || !encode(lStd, lRel, lEmb)) {
            return false;
        }

        double sqW = 0.0, sqL = 0.0;
        for (std::size_t e = 0; e < embDim_; ++e) {
            const double dw = qEmb[e] - wEmb[e];
            const double dl = qEmb[e] - lEmb[e];
            sqW += dw * dw;
            sqL += dl * dl;
        }
        const double kW = std::exp(-(sqW * invEmb) / ls2);
        const double kL = std::exp(-(sqL * invEmb) / ls2);
        const double conf = static_cast<double>(obs.confidence);
        sLoc += (kW + kL) * conf;
        dLoc += (kW - kL) * conf;
    }

    if (useLocalOverride_) {
        const double denom = sLoc + static_cast<double>(priorStrength_);
        const double alphaLoc = sLoc / denom;
        const double vote = dLoc / denom;
        outScore = (1.0 - static_cast<double>(localPriorDecay_) * alphaLoc) * gVal +
                   static_cast<double>(kernelWeight_) * vote;
    } else {
        const double vote = dLoc / (static_cast<double>(nRecent) + 2.0);
        outScore = gVal + static_cast<double>(kernelWeight_) * vote;
    }
    return std::isfinite(outScore);
}

bool PreferenceH3Encoder::score(const RewardShotFeatures22 &features, const BeanPreferenceHistory &history,
                                double &outScore) const {
    double raw = 0.0;
    if (!scoreRaw(features, history, raw)) {
        return false;
    }
    outScore = raw / static_cast<double>(temperature_);
    return std::isfinite(outScore);
}

} // namespace EspressoRL
