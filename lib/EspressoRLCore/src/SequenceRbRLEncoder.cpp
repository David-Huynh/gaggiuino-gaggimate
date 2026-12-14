#include "SequenceRbRLEncoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace EspressoRL {

namespace {

inline bool a3ReadU32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::uint32_t &out) {
    if (offset + 4u > size) {
        return false;
    }
    out = static_cast<std::uint32_t>(buf[offset]) | (static_cast<std::uint32_t>(buf[offset + 1u]) << 8u) |
          (static_cast<std::uint32_t>(buf[offset + 2u]) << 16u) |
          (static_cast<std::uint32_t>(buf[offset + 3u]) << 24u);
    offset += 4u;
    return true;
}

inline bool a3ReadF32LE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, float &out) {
    std::uint32_t bits = 0u;
    if (!a3ReadU32LE(buf, size, offset, bits)) {
        return false;
    }
    std::memcpy(&out, &bits, sizeof(float));
    return std::isfinite(out);
}

inline bool a3ReadF32VecLE(const std::uint8_t *buf, std::size_t size, std::size_t &offset, std::vector<float> &dst,
                           std::size_t count) {
    if (count > (size - offset) / 4u) {
        return false;
    }
    dst.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        if (!a3ReadF32LE(buf, size, offset, dst[i])) {
            dst.clear();
            return false;
        }
    }
    return true;
}

inline double linearInterpolateA3(const std::vector<double> &xs, const std::vector<double> &ys, double u) {
    const std::size_t n = xs.size();
    if (n == 0u) {
        return 0.0;
    }
    if (n == 1u || u <= xs.front()) {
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

inline float medianFloat(std::vector<float> vals) {
    if (vals.empty()) {
        return 0.0f;
    }
    std::sort(vals.begin(), vals.end());
    const std::size_t n = vals.size();
    if ((n & 1u) != 0u) {
        return vals[n / 2u];
    }
    return 0.5f * (vals[n / 2u - 1u] + vals[n / 2u]);
}

inline void layerNormSiluInPlaceF64(double *v, std::size_t n, const float *lnW, const float *lnB) {
    double mean = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        mean += v[i];
    }
    mean /= static_cast<double>(n);
    double var = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double d = v[i] - mean;
        var += d * d;
    }
    var /= static_cast<double>(n);
    const double invStd = 1.0 / std::sqrt(var + 1e-5);
    for (std::size_t i = 0; i < n; ++i) {
        const double norm = (v[i] - mean) * invStd * static_cast<double>(lnW[i]) + static_cast<double>(lnB[i]);
        const double xc = std::clamp(norm, -60.0, 60.0);
        v[i] = xc / (1.0 + std::exp(-xc));
    }
}

inline void linearF64(const double *x, std::size_t inDim, const float *w, const float *b, double *y,
                      std::size_t outDim) {
    for (std::size_t o = 0; o < outDim; ++o) {
        const float *row = w + o * inDim;
        double acc = static_cast<double>(b[o]);
        for (std::size_t i = 0; i < inDim; ++i) {
            acc += x[i] * static_cast<double>(row[i]);
        }
        y[o] = acc;
    }
}

} // namespace

bool SequenceShotObservation::isValid() const {
    if (stepCount < 2u || stepCount > SEQ_REWARD_MAX_LEN) {
        return false;
    }
    const bool validV1 = (inDim == SEQ_REWARD_IN_DIM && termDim == SEQ_REWARD_TERM_DIM);
    const bool validV2 = (inDim == SEQ_REWARD_V2_IN_DIM && termDim == SEQ_REWARD_V2_TERM_DIM);
    if (!validV1 && !validV2) {
        return false;
    }
    if (seq.size() != stepCount * inDim || mass.size() != stepCount) {
        return false;
    }
    for (float v : seq) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    for (float m : mass) {
        if (!std::isfinite(m) || m <= 0.0f) {
            return false;
        }
    }
    for (std::size_t i = 0; i < termDim; ++i) {
        if (!std::isfinite(term[i])) {
            return false;
        }
    }
    return true;
}

bool SequencePrecomputedShot::isValid(std::size_t expectedEmbDim) const {
    if (baseEmb.size() != expectedEmbDim || !std::isfinite(rCurve) || !std::isfinite(rTerm)) {
        return false;
    }
    for (float v : baseEmb) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    for (float v : phys8d) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

bool extractSequenceTrajectory(const RewardTrajectorySample *samples, std::size_t count, float doseG,
                               SequenceShotObservation &outObs, float roastLevelCode, std::uint8_t featureVersion) {
    outObs = SequenceShotObservation{};
    if ((featureVersion != 1u && featureVersion != 2u) || samples == nullptr || count < 4u || !std::isfinite(doseG) ||
        doseG < 4.0f || doseG > 40.0f || !std::isfinite(roastLevelCode)) {
        return false;
    }
    const bool isV2 = (featureVersion == 2u);
    const std::size_t inDim = isV2 ? SEQ_REWARD_V2_IN_DIM : SEQ_REWARD_IN_DIM;
    const std::size_t termDim = isV2 ? SEQ_REWARD_V2_TERM_DIM : SEQ_REWARD_TERM_DIM;

    const float roastNorm = (roastLevelCode >= 1.0f && roastLevelCode <= 5.0f)
                                ? static_cast<float>((static_cast<double>(roastLevelCode) - 3.0) / 2.0)
                                : (std::fabs(roastLevelCode) <= 1.0f ? std::clamp(roastLevelCode, -1.0f, 1.0f) : 0.0f);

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
        if (isV2 && !std::isfinite(s.pumpFlowMlS)) {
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
    if (validIdx.size() < 4u) {
        return false;
    }

    // Trim trailing closed-valve ticks after last open valve (when >= 4 open-valve ticks exist).
    std::size_t openCount = 0u;
    std::size_t lastOpenPos = 0u;
    for (std::size_t k = 0; k < validIdx.size(); ++k) {
        if (samples[validIdx[k]].valveOpen) {
            ++openCount;
            lastOpenPos = k;
        }
    }
    if (openCount >= 4u) {
        const std::size_t keepN = std::max<std::size_t>(4u, lastOpenPos + 1u);
        if (keepN < validIdx.size()) {
            validIdx.resize(keepN);
        }
    }

    const std::size_t m = validIdx.size();
    std::vector<double> tRel(m), pV(m), qV(m), wV(m), tempV(m);
    std::vector<double> qpV;
    if (isV2) {
        qpV.resize(m);
    }
    const double t0 = std::clamp(static_cast<double>(samples[validIdx[0]].elapsedS), 0.0, 300.0);
    double prevT = 0.0;
    for (std::size_t k = 0; k < m; ++k) {
        const auto &s = samples[validIdx[k]];
        const double tc = std::clamp(static_cast<double>(s.elapsedS), 0.0, 300.0);
        const double tr = std::max(prevT, std::max(0.0, tc - t0));
        prevT = tr;
        tRel[k] = tr;
        pV[k] = std::clamp(static_cast<double>(s.pressureBar), 0.0, 15.0);
        qV[k] = std::clamp(static_cast<double>(s.beverageFlowGS), 0.0, 12.0);
        wV[k] = std::clamp(static_cast<double>(s.weightG), 0.0, 300.0);
        const double rawTemp = static_cast<double>(s.temperatureC);
        tempV[k] = (std::isfinite(rawTemp) && rawTemp >= 60.0 && rawTemp <= 110.0) ? rawTemp : 93.0;
        if (isV2) {
            qpV[k] = std::clamp(static_cast<double>(s.pumpFlowMlS), 0.0, 10.0);
        }
    }

    // Resample onto uniform 4 Hz (0.25 s) knots so jittered timestamps match exact physical cadence.
    std::vector<float> p4, q4, w4, temp4, qp4;
    const double tEnd = tRel.back();
    if (tEnd >= 0.75) {
        const long long rounded = std::llrint(tEnd / 0.25);
        const std::size_t n4 =
            std::clamp<std::size_t>(static_cast<std::size_t>(std::max<long long>(3, rounded)) + 1u, 4u,
                                      SEQ_REWARD_MAX_LEN * 2u);
        p4.resize(n4);
        q4.resize(n4);
        w4.resize(n4);
        temp4.resize(n4);
        if (isV2) {
            qp4.resize(n4);
        }
        float wMaxAcc = 0.0f;
        for (std::size_t i = 0; i < n4; ++i) {
            const double u = static_cast<double>(i) * 0.25;
            p4[i] = static_cast<float>(std::clamp(linearInterpolateA3(tRel, pV, u), 0.0, 15.0));
            q4[i] = static_cast<float>(std::clamp(linearInterpolateA3(tRel, qV, u), 0.0, 12.0));
            const float wi = static_cast<float>(std::clamp(linearInterpolateA3(tRel, wV, u), 0.0, 300.0));
            if (wi > wMaxAcc) {
                wMaxAcc = wi;
            }
            w4[i] = wMaxAcc;
            temp4[i] = static_cast<float>(linearInterpolateA3(tRel, tempV, u));
            if (isV2) {
                qp4[i] = static_cast<float>(std::clamp(linearInterpolateA3(tRel, qpV, u), 0.0, 10.0));
            }
        }
    } else {
        const std::size_t n4 = std::min<std::size_t>(m, SEQ_REWARD_MAX_LEN * 2u);
        p4.resize(n4);
        q4.resize(n4);
        w4.resize(n4);
        temp4.resize(n4);
        if (isV2) {
            qp4.resize(n4);
        }
        float wMaxAcc = 0.0f;
        for (std::size_t i = 0; i < n4; ++i) {
            p4[i] = static_cast<float>(pV[i]);
            q4[i] = static_cast<float>(qV[i]);
            const float wi = static_cast<float>(wV[i]);
            if (wi > wMaxAcc) {
                wMaxAcc = wi;
            }
            w4[i] = wMaxAcc;
            temp4[i] = static_cast<float>(tempV[i]);
            if (isV2) {
                qp4[i] = static_cast<float>(qpV[i]);
            }
        }
    }

    // 4 Hz -> 2 Hz bin averaging (bin_size = 2).
    const std::size_t n2 = std::clamp<std::size_t>(p4.size() / 2u, 2u, SEQ_REWARD_MAX_LEN);
    std::vector<float> p2(n2), q2(n2), w2(n2), temp2(n2), qp2;
    if (isV2) {
        qp2.resize(n2);
    }
    for (std::size_t k = 0; k < n2; ++k) {
        const std::size_t i0 = 2u * k;
        const std::size_t i1 = i0 + 1u;
        p2[k] = 0.5f * (p4[i0] + p4[i1]);
        q2[k] = 0.5f * (q4[i0] + q4[i1]);
        w2[k] = w4[i1];
        temp2[k] = 0.5f * (temp4[i0] + temp4[i1]);
        if (isV2) {
            qp2[k] = 0.5f * (qp4[i0] + qp4[i1]);
        }
    }

    std::vector<float> ratioT(n2), dp(n2, 0.0f), dq(n2, 0.0f), dqp(n2, 0.0f), logG(n2);
    std::vector<bool> flowing(n2, false);
    std::vector<std::size_t> flIdx;
    flIdx.reserve(n2);
    for (std::size_t k = 0; k < n2; ++k) {
        ratioT[k] = std::clamp(w2[k] / doseG, 0.0f, 12.0f);
        if (k > 0u) {
            dp[k] = std::clamp((p2[k] - p2[k - 1u]) / SEQ_REWARD_DT_S, -6.0f, 6.0f);
            dq[k] = std::clamp((q2[k] - q2[k - 1u]) / SEQ_REWARD_DT_S, -6.0f, 6.0f);
            if (isV2) {
                dqp[k] = std::clamp((qp2[k] - qp2[k - 1u]) / SEQ_REWARD_DT_S, -6.0f, 6.0f);
            }
        }
        const float gInst = std::clamp(q2[k] / std::sqrt(std::max(p2[k], 0.25f)), 0.05f, 4.0f);
        logG[k] = std::log(gInst);
        if (w2[k] >= 1.0f && p2[k] >= 0.3f && q2[k] >= 0.15f) {
            flowing[k] = true;
            flIdx.push_back(k);
        }
    }

    float logGBase = -0.3f;
    if (flIdx.size() >= 3u) {
        const std::size_t earlyLen = std::max<std::size_t>(2u, std::min<std::size_t>(6u, flIdx.size() / 3u));
        std::vector<float> earlyVals;
        earlyVals.reserve(earlyLen);
        for (std::size_t j = 0; j < earlyLen; ++j) {
            earlyVals.push_back(logG[flIdx[j]]);
        }
        logGBase = medianFloat(std::move(earlyVals));
    }

    outObs.stepCount = n2;
    outObs.inDim = inDim;
    outObs.termDim = termDim;
    outObs.seq.assign(n2 * inDim, 0.0f);
    outObs.mass.assign(n2, 0.0f);
    outObs.term.fill(0.0f);

    std::vector<float> activeP;
    activeP.reserve(n2);
    std::vector<float> qFlowing;
    if (isV2) {
        qFlowing.reserve(n2);
    }
    float preinfCount = 0.0f;
    float soakCount = 0.0f;
    double sumQp = 0.0;
    float ttfd = -1.0f;

    for (std::size_t k = 0; k < n2; ++k) {
        const float elapsed = (static_cast<float>(k) + 1.0f) * SEQ_REWARD_DT_S;
        const float dLogG = flowing[k] ? std::clamp(logG[k] - logGBase, -2.5f, 2.5f) : 0.0f;
        const float dw = (k == 0u) ? std::max(0.0f, w2[0]) : std::max(0.0f, w2[k] - w2[k - 1u]);
        outObs.mass[k] = dw + 0.02f * SEQ_REWARD_DT_S;

        float *row = outObs.seq.data() + k * inDim;
        row[0] = p2[k] / 10.0f;
        row[1] = q2[k] / 4.0f;
        row[2] = ratioT[k] / 3.0f;
        row[3] = dp[k] / 2.0f;
        row[4] = dq[k] / 2.0f;
        row[5] = logG[k] / 2.0f;
        row[6] = dLogG / 1.5f;
        row[7] = (temp2[k] - 90.0f) / 10.0f;
        row[8] = elapsed / 60.0f;
        row[9] = roastNorm;
        if (isV2) {
            const float qdiff = std::clamp(qp2[k] - q2[k], -2.0f, 10.0f);
            row[10] = qp2[k] / 6.0f;
            row[11] = dqp[k] / 3.0f;
            row[12] = qdiff / 4.0f;
            sumQp += static_cast<double>(qp2[k]);
            if (w2[k] < 0.5f) {
                soakCount += 1.0f;
            }
            if (w2[k] >= 0.5f || q2[k] >= 0.15f) {
                qFlowing.push_back(q2[k]);
            }
        }

        if (p2[k] >= 1.0f && (w2[k] >= 0.5f || q2[k] >= 0.15f)) {
            activeP.push_back(p2[k]);
        }
        if (p2[k] < 3.0f) {
            preinfCount += 1.0f;
        }
        if (ttfd < 0.0f && w2[k] >= 0.5f) {
            ttfd = elapsed;
        }
    }

    const std::vector<float> &pAct = (activeP.size() >= 2u) ? activeP : p2;
    float peakP = pAct[0];
    double sumP = 0.0;
    for (float pv : pAct) {
        if (pv > peakP) {
            peakP = pv;
        }
        sumP += static_cast<double>(pv);
    }
    const float meanP = static_cast<float>(sumP / static_cast<double>(pAct.size()));
    const std::size_t tailN = std::max<std::size_t>(1u, pAct.size() / 4u);
    double tailSum = 0.0;
    for (std::size_t k = pAct.size() - tailN; k < pAct.size(); ++k) {
        tailSum += static_cast<double>(pAct[k]);
    }
    const float tailP = static_cast<float>(tailSum / static_cast<double>(tailN));
    const float pDecline = std::clamp(peakP - tailP, -3.0f, 12.0f);
    const float preinfFrac = preinfCount / static_cast<float>(n2);
    const float totalTime = std::clamp(static_cast<float>(n2) * SEQ_REWARD_DT_S, 2.0f, 120.0f);
    if (ttfd < 0.0f) {
        ttfd = std::min(totalTime, 15.0f);
    }
    const float finalW = std::max(w2.back(), 0.5f);
    const float finalRatio = std::clamp(finalW / doseG, 0.3f, 8.0f);

    outObs.term[0] = static_cast<float>(std::log(static_cast<double>(finalRatio) / 2.0));
    outObs.term[1] = static_cast<float>(std::log(static_cast<double>(totalTime) / 25.0));
    outObs.term[2] = peakP / 10.0f;
    outObs.term[3] = meanP / 10.0f;
    outObs.term[4] = pDecline / 5.0f;
    outObs.term[5] = isV2 ? (soakCount / static_cast<float>(n2)) : preinfFrac;
    outObs.term[6] = std::min(ttfd, 30.0f) / 20.0f;
    outObs.term[7] = roastNorm;
    if (isV2) {
        const std::vector<float> &qFl = (qFlowing.size() >= 2u) ? qFlowing : q2;
        double sumQb = 0.0;
        for (float qv : qFl) {
            sumQb += static_cast<double>(qv);
        }
        const float meanQb = static_cast<float>(std::clamp(sumQb / static_cast<double>(qFl.size()), 0.0, 10.0));
        double roughSum = 0.0;
        if (qFl.size() >= 2u) {
            for (std::size_t j = 1u; j < qFl.size(); ++j) {
                roughSum += std::fabs(static_cast<double>(qFl[j]) - static_cast<double>(qFl[j - 1u]));
            }
            roughSum /= static_cast<double>(qFl.size() - 1u);
        }
        const float roughQb = static_cast<float>(std::clamp(roughSum, 0.0, 4.0));
        const float meanQp = static_cast<float>(std::clamp(sumQp / static_cast<double>(n2), 0.0, 10.0));
        outObs.term[8] = meanQb / 4.0f;
        outObs.term[9] = roughQb / 2.0f;
        outObs.term[10] = meanQp / 6.0f;
    }
    return outObs.isValid();
}

bool extractShotPhysicalSummary8dFromSequence(const SequenceShotObservation &obs,
                                              std::array<float, A3_PHYS_SUMMARY_DIM> &outPhys) {
    if (!obs.isValid()) {
        return false;
    }
    const double finalRatio = 2.0 * std::exp(static_cast<double>(obs.term[0]));
    const double totalTime = 25.0 * std::exp(static_cast<double>(obs.term[1]));
    const double peakP = static_cast<double>(obs.term[2]) * 10.0;
    const double meanP = static_cast<double>(obs.term[3]) * 10.0;
    const double pDecline = static_cast<double>(obs.term[4]) * 5.0;
    const double preinfFrac = static_cast<double>(obs.term[5]);

    double flowSumFlowing = 0.0, gSumFlowing = 0.0;
    std::size_t flowingCnt = 0u;
    double flowSumAll = 0.0, gSumAll = 0.0;
    for (std::size_t t = 0; t < obs.stepCount; ++t) {
        const float *row = obs.seq.data() + t * obs.inDim;
        const double q = static_cast<double>(row[1]) * 4.0;
        const double g = std::exp(std::clamp(static_cast<double>(row[5]) * 2.0, -4.0, 4.0));
        flowSumAll += q;
        gSumAll += g;
        if (q >= 0.15) {
            flowSumFlowing += q;
            gSumFlowing += g;
            ++flowingCnt;
        }
    }
    const double meanFlow = (flowingCnt > 0u) ? (flowSumFlowing / static_cast<double>(flowingCnt))
                                              : (flowSumAll / static_cast<double>(obs.stepCount));
    const double meanG = (flowingCnt > 0u) ? (gSumFlowing / static_cast<double>(flowingCnt))
                                           : (gSumAll / static_cast<double>(obs.stepCount));

    outPhys = {
        static_cast<float>(std::clamp((finalRatio - 2.0) / 1.5, -2.5, 4.0)),
        static_cast<float>(std::clamp((totalTime - 30.0) / 15.0, -2.5, 4.0)),
        static_cast<float>(std::clamp(meanFlow / 2.5, 0.0, 4.0)),
        static_cast<float>(std::clamp(peakP / 10.0, 0.0, 1.5)),
        static_cast<float>(std::clamp(meanP / 10.0, 0.0, 1.5)),
        static_cast<float>(std::clamp(pDecline / 5.0, -2.0, 2.0)),
        static_cast<float>(std::clamp(meanG / 2.0, 0.0, 3.0)),
        static_cast<float>(std::clamp(preinfFrac, 0.0, 1.0)),
    };
    return true;
}

void SequenceRbRLEncoder::clear() {
    loaded_ = false;
    isTcnV2_ = false;
    inDim_ = SEQ_REWARD_IN_DIM;
    termDim_ = SEQ_REWARD_TERM_DIM;
    tcnKernelSize_ = 1u;
    tcnDilation2_ = 1u;
    stepHiddenDim_ = 0u;
    embDim_ = 0u;
    phiHiddenDim_ = 0u;
    maxHistoryPairs_ = 10u;
    logLengthscale_ = 0.0f;
    kernelWeight_ = 1.0f;
    temperature_ = 1.0f;
    priorStrength_ = 2.0f;
    localPriorDecay_ = 0.0f;
    stepSkipW_.clear();
    stepSkipB_.clear();
    stepFc1W_.clear();
    stepFc1B_.clear();
    stepLn1W_.clear();
    stepLn1B_.clear();
    stepFc2W_.clear();
    stepFc2B_.clear();
    stepLn2W_.clear();
    stepLn2B_.clear();
    stepRewW_.clear();
    stepRewB_ = 0.0f;
    termFc1W_.clear();
    termFc1B_.clear();
    termLnW_.clear();
    termLnB_.clear();
    termFc2W_.clear();
    termFc2B_ = 0.0f;
    baseFcW_.clear();
    baseFcB_.clear();
    baseLnW_.clear();
    baseLnB_.clear();
    phiFc1W_.clear();
    phiFc1B_.clear();
    phiLnW_.clear();
    phiLnB_.clear();
    phiFc2W_.clear();
    phiFc2B_.clear();
}

bool SequenceRbRLEncoder::loadFromBinary(const std::uint8_t *data, std::size_t size, const std::uint8_t *publicKey,
                                         bool requireSignature) {
    clear();
    if (data == nullptr || size < BIN_HEADER_SIZE || size > MAX_A3_BIN_BYTES) {
        return false;
    }

    std::size_t hdrOff = 0u;
    std::uint32_t magic = 0u, version = 0u, flags = 0u, payloadBytes = 0u, expectedCrc = 0u;
    if (!a3ReadU32LE(data, size, hdrOff, magic) || !a3ReadU32LE(data, size, hdrOff, version) ||
        !a3ReadU32LE(data, size, hdrOff, flags) || !a3ReadU32LE(data, size, hdrOff, payloadBytes) ||
        !a3ReadU32LE(data, size, hdrOff, expectedCrc)) {
        return false;
    }
    if (magic != A3_BIN_MAGIC || version != BIN_FORMAT_VERSION) {
        return false;
    }
    const std::uint32_t knownFlags = BIN_FLAG_SIGNED | A3_FLAG_TCN_V2;
    if ((flags & ~knownFlags) != 0u) {
        return false;
    }
    const bool isTcn = (flags & A3_FLAG_TCN_V2) != 0u;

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

    // Parse 44-byte A3_META_STRUCT: <6I5f
    std::size_t off = 0u;
    std::uint32_t inD = 0u, termD = 0u, h = 0u, e = 0u, pH = 0u, maxHist = 0u;
    float logLs = 0.0f, kw = 0.0f, temp = 0.0f, ps = 0.0f, lpd = 0.0f;
    if (!a3ReadU32LE(payload, payloadBytes, off, inD) || !a3ReadU32LE(payload, payloadBytes, off, termD) ||
        !a3ReadU32LE(payload, payloadBytes, off, h) || !a3ReadU32LE(payload, payloadBytes, off, e) ||
        !a3ReadU32LE(payload, payloadBytes, off, pH) || !a3ReadU32LE(payload, payloadBytes, off, maxHist) ||
        !a3ReadF32LE(payload, payloadBytes, off, logLs) || !a3ReadF32LE(payload, payloadBytes, off, kw) ||
        !a3ReadF32LE(payload, payloadBytes, off, temp) || !a3ReadF32LE(payload, payloadBytes, off, ps) ||
        !a3ReadF32LE(payload, payloadBytes, off, lpd)) {
        return false;
    }

    const std::size_t expectedIn = isTcn ? SEQ_REWARD_V2_IN_DIM : SEQ_REWARD_IN_DIM;
    const std::size_t expectedTerm = isTcn ? SEQ_REWARD_V2_TERM_DIM : SEQ_REWARD_TERM_DIM;
    if (inD != expectedIn || termD != expectedTerm || h < 4u || h > 256u || e < 4u || e > 128u || pH < 4u ||
        pH > 256u || maxHist < 1u || maxHist > 100u) {
        return false;
    }
    if (!(kw > 0.0f) || temp < 0.05f || temp > 20.0f || ps < 0.05f || ps > 100.0f || lpd < 0.0f || lpd > 1.0f) {
        return false;
    }

    const std::size_t H = static_cast<std::size_t>(h);
    const std::size_t E = static_cast<std::size_t>(e);
    const std::size_t PH = static_cast<std::size_t>(pH);
    const std::size_t sumDim = 2u * H + expectedTerm;

    std::size_t kSz = 1u;
    std::size_t dil2 = 1u;
    if (isTcn) {
        std::uint32_t kRaw = 0u, dRaw = 0u;
        if (!a3ReadU32LE(payload, payloadBytes, off, kRaw) || !a3ReadU32LE(payload, payloadBytes, off, dRaw)) {
            clear();
            return false;
        }
        if (kRaw != SEQ_REWARD_TCN_KERNEL_SIZE || dRaw != SEQ_REWARD_TCN_DILATION2) {
            clear();
            return false;
        }
        kSz = static_cast<std::size_t>(kRaw);
        dil2 = static_cast<std::size_t>(dRaw);
        if (!a3ReadF32VecLE(payload, payloadBytes, off, stepSkipW_, H * expectedIn) ||
            !a3ReadF32VecLE(payload, payloadBytes, off, stepSkipB_, H)) {
            clear();
            return false;
        }
    }

    const std::size_t fc1In = isTcn ? (kSz * expectedIn) : expectedIn;
    const std::size_t fc2In = isTcn ? (kSz * H) : H;

    if (!a3ReadF32VecLE(payload, payloadBytes, off, stepFc1W_, H * fc1In) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepFc1B_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepLn1W_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepLn1B_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepFc2W_, H * fc2In) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepFc2B_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepLn2W_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepLn2B_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, stepRewW_, H) ||
        !a3ReadF32LE(payload, payloadBytes, off, stepRewB_) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, termFc1W_, H * sumDim) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, termFc1B_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, termLnW_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, termLnB_, H) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, termFc2W_, H) ||
        !a3ReadF32LE(payload, payloadBytes, off, termFc2B_) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, baseFcW_, E * sumDim) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, baseFcB_, E) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, baseLnW_, E) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, baseLnB_, E) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiFc1W_, PH * 2u * E) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiFc1B_, PH) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiLnW_, PH) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiLnB_, PH) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiFc2W_, E * PH) ||
        !a3ReadF32VecLE(payload, payloadBytes, off, phiFc2B_, E)) {
        clear();
        return false;
    }

    if (off != payloadBytes) {
        clear();
        return false; // Reject trailing unread bytes.
    }

    isTcnV2_ = isTcn;
    inDim_ = expectedIn;
    termDim_ = expectedTerm;
    tcnKernelSize_ = kSz;
    tcnDilation2_ = dil2;
    stepHiddenDim_ = H;
    embDim_ = E;
    phiHiddenDim_ = PH;
    maxHistoryPairs_ = static_cast<std::size_t>(maxHist);
    logLengthscale_ = logLs;
    kernelWeight_ = kw;
    temperature_ = temp;
    priorStrength_ = ps;
    localPriorDecay_ = lpd;
    loaded_ = true;
    return true;
}

bool SequenceRbRLEncoder::encodeTrajectory(const SequenceShotObservation &obs,
                                           SequencePrecomputedShot &outShot) const {
    outShot = SequencePrecomputedShot{};
    if (!loaded_ || !obs.isValid() || obs.inDim != inDim_ || obs.termDim != termDim_) {
        return false;
    }

    const std::size_t T = obs.stepCount;
    const std::size_t H = stepHiddenDim_;
    const std::size_t E = embDim_;
    const std::size_t sumDim = 2u * H + termDim_;

    double massSum = 0.0;
    for (std::size_t t = 0; t < T; ++t) {
        massSum += static_cast<double>(obs.mass[t]);
    }
    const double invMassSum = 1.0 / std::max(massSum, 1e-5);

    std::vector<double> hMass(H, 0.0);
    std::vector<double> hMax(H, -1e300);
    double rCurve = 0.0;

    if (isTcnV2_) {
        const std::size_t kSz = tcnKernelSize_;
        const std::size_t dil2 = tcnDilation2_;
        const std::size_t pad1Len = kSz - 1u;
        const std::size_t pad2Len = (kSz - 1u) * dil2;
        const std::size_t fc1In = kSz * inDim_;
        const std::size_t fc2In = kSz * H;

        std::vector<double> win1(fc1In, 0.0);
        std::vector<double> xCur(inDim_, 0.0);
        std::vector<double> skipBuf(H, 0.0);
        std::vector<double> h1All(T * H, 0.0);

        // Causal Conv1 (k=5, d=1, replicate-pad left) + skip projection + LN1 + SiLU.
        for (std::size_t t = 0; t < T; ++t) {
            for (std::size_t tap = 0; tap < kSz; ++tap) {
                const std::size_t pos = t + tap;
                const std::size_t srcIdx = (pos >= pad1Len) ? (pos - pad1Len) : 0u;
                const float *srcRow = obs.seq.data() + srcIdx * inDim_;
                double *dst = win1.data() + tap * inDim_;
                for (std::size_t i = 0; i < inDim_; ++i) {
                    dst[i] = static_cast<double>(srcRow[i]);
                }
            }
            const float *curRow = obs.seq.data() + t * inDim_;
            for (std::size_t i = 0; i < inDim_; ++i) {
                xCur[i] = static_cast<double>(curRow[i]);
            }
            double *h1Row = h1All.data() + t * H;
            linearF64(win1.data(), fc1In, stepFc1W_.data(), stepFc1B_.data(), h1Row, H);
            linearF64(xCur.data(), inDim_, stepSkipW_.data(), stepSkipB_.data(), skipBuf.data(), H);
            for (std::size_t j = 0; j < H; ++j) {
                h1Row[j] += skipBuf[j];
            }
            layerNormSiluInPlaceF64(h1Row, H, stepLn1W_.data(), stepLn1B_.data());
        }

        // Causal Conv2 (k=5, d=2, replicate-pad left) + residual h1[t] + LN2 + SiLU.
        std::vector<double> win2(fc2In, 0.0);
        std::vector<double> h2(H, 0.0);
        for (std::size_t t = 0; t < T; ++t) {
            for (std::size_t tap = 0; tap < kSz; ++tap) {
                const std::size_t pos = tap * dil2 + t;
                const std::size_t srcIdx = (pos >= pad2Len) ? (pos - pad2Len) : 0u;
                const double *srcH1 = h1All.data() + srcIdx * H;
                double *dst = win2.data() + tap * H;
                std::memcpy(dst, srcH1, H * sizeof(double));
            }
            linearF64(win2.data(), fc2In, stepFc2W_.data(), stepFc2B_.data(), h2.data(), H);
            const double *curH1 = h1All.data() + t * H;
            for (std::size_t j = 0; j < H; ++j) {
                h2[j] += curH1[j];
            }
            layerNormSiluInPlaceF64(h2.data(), H, stepLn2W_.data(), stepLn2B_.data());

            double rStepRaw = static_cast<double>(stepRewB_);
            const double mNorm = static_cast<double>(obs.mass[t]) * invMassSum;
            for (std::size_t j = 0; j < H; ++j) {
                rStepRaw += h2[j] * static_cast<double>(stepRewW_[j]);
                hMass[j] += h2[j] * mNorm;
                if (h2[j] > hMax[j]) {
                    hMax[j] = h2[j];
                }
            }
            const double rStep = SEQ_REWARD_STEP_BOUND * std::tanh(rStepRaw / SEQ_REWARD_STEP_BOUND);
            rCurve += rStep * mNorm;
        }
    } else {
        std::vector<double> xStep(SEQ_REWARD_IN_DIM, 0.0);
        std::vector<double> h1(H, 0.0);
        std::vector<double> h2(H, 0.0);
        for (std::size_t t = 0; t < T; ++t) {
            const float *row = obs.seq.data() + t * SEQ_REWARD_IN_DIM;
            for (std::size_t i = 0; i < SEQ_REWARD_IN_DIM; ++i) {
                xStep[i] = static_cast<double>(row[i]);
            }
            linearF64(xStep.data(), SEQ_REWARD_IN_DIM, stepFc1W_.data(), stepFc1B_.data(), h1.data(), H);
            layerNormSiluInPlaceF64(h1.data(), H, stepLn1W_.data(), stepLn1B_.data());

            linearF64(h1.data(), H, stepFc2W_.data(), stepFc2B_.data(), h2.data(), H);
            layerNormSiluInPlaceF64(h2.data(), H, stepLn2W_.data(), stepLn2B_.data());

            double rStepRaw = static_cast<double>(stepRewB_);
            const double mNorm = static_cast<double>(obs.mass[t]) * invMassSum;
            for (std::size_t j = 0; j < H; ++j) {
                rStepRaw += h2[j] * static_cast<double>(stepRewW_[j]);
                hMass[j] += h2[j] * mNorm;
                if (h2[j] > hMax[j]) {
                    hMax[j] = h2[j];
                }
            }
            const double rStep = SEQ_REWARD_STEP_BOUND * std::tanh(rStepRaw / SEQ_REWARD_STEP_BOUND);
            rCurve += rStep * mNorm;
        }
    }

    std::vector<double> summary(sumDim, 0.0);
    for (std::size_t j = 0; j < H; ++j) {
        summary[j] = hMass[j];
        summary[H + j] = hMax[j];
    }
    for (std::size_t k = 0; k < termDim_; ++k) {
        summary[2u * H + k] = static_cast<double>(obs.term[k]);
    }

    std::vector<double> th(H, 0.0);
    linearF64(summary.data(), sumDim, termFc1W_.data(), termFc1B_.data(), th.data(), H);
    layerNormSiluInPlaceF64(th.data(), H, termLnW_.data(), termLnB_.data());
    double rTermRaw = static_cast<double>(termFc2B_);
    for (std::size_t j = 0; j < H; ++j) {
        rTermRaw += th[j] * static_cast<double>(termFc2W_[j]);
    }
    const double rTerm = SEQ_REWARD_TERM_BOUND * std::tanh(rTermRaw / SEQ_REWARD_TERM_BOUND);

    std::vector<double> baseEmbD(E, 0.0);
    linearF64(summary.data(), sumDim, baseFcW_.data(), baseFcB_.data(), baseEmbD.data(), E);
    layerNormSiluInPlaceF64(baseEmbD.data(), E, baseLnW_.data(), baseLnB_.data());

    outShot.baseEmb.resize(E);
    for (std::size_t i = 0; i < E; ++i) {
        if (!std::isfinite(baseEmbD[i])) {
            outShot = SequencePrecomputedShot{};
            return false;
        }
        outShot.baseEmb[i] = static_cast<float>(baseEmbD[i]);
    }
    if (!std::isfinite(rCurve) || !std::isfinite(rTerm)) {
        outShot = SequencePrecomputedShot{};
        return false;
    }
    outShot.rCurve = static_cast<float>(rCurve);
    outShot.rTerm = static_cast<float>(rTerm);
    if (!extractShotPhysicalSummary8dFromSequence(obs, outShot.phys8d)) {
        outShot = SequencePrecomputedShot{};
        return false;
    }
    return true;
}

bool SequenceRbRLEncoder::encodePhiFromBase(const float *baseEmb, const double *meanEmbOrNull,
                                            std::vector<double> &outPhi) const {
    if (!loaded_ || baseEmb == nullptr) {
        return false;
    }
    const std::size_t E = embDim_;
    const std::size_t PH = phiHiddenDim_;
    std::vector<double> inp(2u * E, 0.0);
    for (std::size_t i = 0; i < E; ++i) {
        const double b = static_cast<double>(baseEmb[i]);
        if (!std::isfinite(b)) {
            return false;
        }
        inp[i] = b;
        inp[E + i] = (meanEmbOrNull != nullptr) ? (b - meanEmbOrNull[i]) : 0.0;
    }
    std::vector<double> h(PH, 0.0);
    linearF64(inp.data(), 2u * E, phiFc1W_.data(), phiFc1B_.data(), h.data(), PH);
    layerNormSiluInPlaceF64(h.data(), PH, phiLnW_.data(), phiLnB_.data());

    outPhi.resize(E);
    linearF64(h.data(), PH, phiFc2W_.data(), phiFc2B_.data(), outPhi.data(), E);
    for (double v : outPhi) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

bool SequenceRbRLEncoder::computeHistoryMeanBaseEmb(const SequencePrecomputedHistory &history,
                                                    std::vector<double> &outMeanEmb, bool &outHasHistory) const {
    outHasHistory = false;
    if (!loaded_) {
        return false;
    }
    const std::size_t E = embDim_;
    outMeanEmb.assign(E, 0.0);
    if (history.empty()) {
        return true;
    }

    std::size_t count = 0u;
    if (!history.priorShots.empty()) {
        for (const auto &shot : history.priorShots) {
            if (!shot.isValid(E)) {
                return false;
            }
            for (std::size_t i = 0; i < E; ++i) {
                outMeanEmb[i] += static_cast<double>(shot.baseEmb[i]);
            }
            ++count;
        }
    } else {
        const std::size_t startIdx =
            (history.comparisons.size() > maxHistoryPairs_) ? (history.comparisons.size() - maxHistoryPairs_) : 0u;
        for (std::size_t p = startIdx; p < history.comparisons.size(); ++p) {
            const auto &pair = history.comparisons[p];
            if (!pair.winner.isValid(E) || !pair.loser.isValid(E)) {
                return false;
            }
            for (std::size_t i = 0; i < E; ++i) {
                outMeanEmb[i] += static_cast<double>(pair.winner.baseEmb[i]);
                outMeanEmb[i] += static_cast<double>(pair.loser.baseEmb[i]);
            }
            count += 2u;
        }
    }

    if (count > 0u) {
        const double invCount = 1.0 / static_cast<double>(count);
        for (std::size_t i = 0; i < E; ++i) {
            outMeanEmb[i] *= invCount;
        }
        outHasHistory = true;
    }
    return true;
}

bool SequenceRbRLEncoder::scoreRawFromPrecomputed(const SequencePrecomputedShot &queryShot,
                                                  const SequencePrecomputedHistory &history, double &outScore) const {
    if (!loaded_ || !queryShot.isValid(embDim_)) {
        return false;
    }
    const double baseTotal = static_cast<double>(queryShot.rCurve) + static_cast<double>(queryShot.rTerm);
    if (history.comparisons.empty()) {
        outScore = baseTotal;
        return std::isfinite(outScore);
    }

    std::vector<double> meanEmb;
    bool hasHist = false;
    if (!computeHistoryMeanBaseEmb(history, meanEmb, hasHist)) {
        return false;
    }

    std::vector<double> qPhi, wPhi, lPhi;
    if (!encodePhiFromBase(queryShot.baseEmb.data(), hasHist ? meanEmb.data() : nullptr, qPhi)) {
        return false;
    }

    const std::size_t E = embDim_;
    const double clampedLs = std::clamp(static_cast<double>(logLengthscale_), -1.5, 2.5);
    const double ls2 = std::exp(2.0 * clampedLs);

    const std::size_t startIdx =
        (history.comparisons.size() > maxHistoryPairs_) ? (history.comparisons.size() - maxHistoryPairs_) : 0u;
    double sLoc = 0.0;
    double dLoc = 0.0;
    for (std::size_t p = startIdx; p < history.comparisons.size(); ++p) {
        const auto &pair = history.comparisons[p];
        if (!std::isfinite(pair.confidence) || pair.confidence <= 0.0f || pair.confidence > 5.0f ||
            !pair.winner.isValid(E) || !pair.loser.isValid(E)) {
            return false;
        }
        if (!encodePhiFromBase(pair.winner.baseEmb.data(), hasHist ? meanEmb.data() : nullptr, wPhi) ||
            !encodePhiFromBase(pair.loser.baseEmb.data(), hasHist ? meanEmb.data() : nullptr, lPhi)) {
            return false;
        }
        double distW = 0.0;
        double distL = 0.0;
        for (std::size_t i = 0; i < E; ++i) {
            const double dw = qPhi[i] - wPhi[i];
            const double dl = qPhi[i] - lPhi[i];
            distW += dw * dw;
            distL += dl * dl;
        }
        const double kw = std::exp(-(distW / static_cast<double>(E)) / ls2);
        const double kl = std::exp(-(distL / static_cast<double>(E)) / ls2);
        const double c = static_cast<double>(pair.confidence);
        sLoc += (kw + kl) * c;
        dLoc += (kw - kl) * c;
    }

    const double denom = sLoc + static_cast<double>(priorStrength_);
    const double alphaLoc = sLoc / denom;
    const double priorScale = 1.0 - static_cast<double>(localPriorDecay_) * alphaLoc;
    const double localTerm = static_cast<double>(kernelWeight_) * (dLoc / denom);
    outScore = priorScale * baseTotal + localTerm;
    return std::isfinite(outScore);
}

bool SequenceRbRLEncoder::scoreFromPrecomputed(const SequencePrecomputedShot &queryShot,
                                               const SequencePrecomputedHistory &history, double &outScore) const {
    double raw = 0.0;
    if (!scoreRawFromPrecomputed(queryShot, history, raw)) {
        return false;
    }
    outScore = raw / static_cast<double>(temperature_);
    return std::isfinite(outScore);
}

} // namespace EspressoRL
