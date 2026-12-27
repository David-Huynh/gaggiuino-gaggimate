#include "UnifiedStackelbergController.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace EspressoRL {

namespace unified_detail {

constexpr double kSqrt2 = 1.4142135623730950488016887242097;
constexpr double kInvSqrt2Pi = 0.39894228040143267793994605993438;
constexpr double kGlobalRatioMin = 1.45;
constexpr double kGlobalRatioMax = 3.70;
constexpr double kGlobalPressureMin = 2.50;
constexpr double kGlobalPressureMax = 10.20;

constexpr std::array<double, 5> kGh5Nodes = {
    -2.0201828704560856, -0.9585724646138185, 0.0, 0.9585724646138185, 2.0201828704560856,
};
constexpr std::array<double, 5> kGh5Weights = {
    0.011257411327720689, 0.22207592200561264, 0.5333333333333333, 0.22207592200561264, 0.011257411327720689,
};
constexpr std::array<double, 11> kLogG0VmaxGrid = {
    -1.25, -1.01, -0.77, -0.53, -0.29, -0.05, 0.19, 0.43, 0.67, 0.91, 1.15,
};

inline double normCdf(double x) { return 0.5 * std::erfc(-x / kSqrt2); }
inline double normPdf(double x) { return std::exp(-0.5 * x * x) * kInvSqrt2Pi; }
inline double round3(double x) { return std::round(x * 1000.0) / 1000.0; }
inline double round2(double x) { return std::round(x * 100.0) / 100.0; }
inline double round4(double x) { return std::round(x * 10000.0) / 10000.0; }

inline double quantizeToGrid(double val, double lo, double hi, double res) {
    const double clipped = std::clamp(val, lo, hi);
    if (!std::isfinite(res) || res <= 0.0) {
        return clipped;
    }
    const double steps = std::floor(((clipped - lo) / res) + 0.5 + 1e-12);
    return std::clamp(lo + steps * res, lo, hi);
}

inline std::array<double, 2> normHw(double logG0, double doseG) {
    return {logG0 / 0.55, (doseG - 18.0) / 2.0};
}

inline std::array<double, 2> normIntent(double ratio, double maxP) {
    return {(ratio - kGlobalRatioMin) / (kGlobalRatioMax - kGlobalRatioMin),
            (maxP - kGlobalPressureMin) / (kGlobalPressureMax - kGlobalPressureMin)};
}

inline double rbf2(const std::array<double, 2> &a, const std::array<double, 2> &b, double ls0, double ls1,
                   double sigVar) {
    const double d0 = (a[0] - b[0]) / ls0;
    const double d1 = (a[1] - b[1]) / ls1;
    return sigVar * std::exp(-0.5 * (d0 * d0 + d1 * d1));
}

bool choleskyFactor(const std::vector<double> &A, std::size_t n, std::vector<double> &L) {
    L.assign(n * n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = 0u; j <= i; ++j) {
            double sum = A[i * n + j];
            for (std::size_t k = 0u; k < j; ++k) {
                sum -= L[i * n + k] * L[j * n + k];
            }
            if (i == j) {
                if (!std::isfinite(sum) || sum <= 1e-15) {
                    return false;
                }
                L[i * n + j] = std::sqrt(sum);
            } else {
                L[i * n + j] = sum / L[j * n + j];
            }
        }
    }
    return true;
}

void choleskySolveVec(const std::vector<double> &L, std::size_t n, const std::vector<double> &b,
                      std::vector<double> &x) {
    std::vector<double> y(n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        double sum = b[i];
        for (std::size_t k = 0u; k < i; ++k) {
            sum -= L[i * n + k] * y[k];
        }
        y[i] = sum / L[i * n + i];
    }
    x.assign(n, 0.0);
    for (std::size_t ii = n; ii > 0u; --ii) {
        const std::size_t i = ii - 1u;
        double sum = y[i];
        for (std::size_t k = i + 1u; k < n; ++k) {
            sum -= L[k * n + i] * x[k];
        }
        x[i] = sum / L[i * n + i];
    }
}

bool invertSpd(const std::vector<double> &A, std::size_t n, std::vector<double> &Ainv) {
    std::vector<double> L;
    bool ok = choleskyFactor(A, n, L);
    if (!ok) {
        std::vector<double> reg = A;
        double jitter = 1e-8;
        for (int attempt = 0; attempt < 6 && !ok; ++attempt) {
            for (std::size_t i = 0u; i < n; ++i) {
                reg[i * n + i] = A[i * n + i] + jitter;
            }
            ok = choleskyFactor(reg, n, L);
            jitter *= 10.0;
        }
    }
    if (!ok) {
        return false;
    }
    Ainv.assign(n * n, 0.0);
    std::vector<double> e(n, 0.0);
    std::vector<double> col(n, 0.0);
    for (std::size_t j = 0u; j < n; ++j) {
        std::fill(e.begin(), e.end(), 0.0);
        e[j] = 1.0;
        choleskySolveVec(L, n, e, col);
        for (std::size_t i = 0u; i < n; ++i) {
            Ainv[i * n + j] = col[i];
        }
    }
    return true;
}

bool solveSpd(const std::vector<double> &A, std::size_t n, const std::vector<double> &b, std::vector<double> &x) {
    std::vector<double> L;
    bool ok = choleskyFactor(A, n, L);
    if (!ok) {
        std::vector<double> reg = A;
        double jitter = 1e-8;
        for (int attempt = 0; attempt < 6 && !ok; ++attempt) {
            for (std::size_t i = 0u; i < n; ++i) {
                reg[i * n + i] = A[i * n + i] + jitter;
            }
            ok = choleskyFactor(reg, n, L);
            jitter *= 10.0;
        }
    }
    if (!ok) {
        return false;
    }
    choleskySolveVec(L, n, b, x);
    return true;
}

struct WeightedPair {
    std::size_t newIdx = 0u;
    std::size_t anchorIdx = 0u;
    PreferenceLabel label = PreferenceLabel::TIE;
    double weight = 1.0;
};

struct StyleHydSummary {
    double vMax = 0.0;
    double rewSpan = 0.0;
    double darcyW = 0.30;
    double darcyTarget = -0.30;
    double darcySigma = 0.55;
};

struct PriorEval {
    double mUni = 0.0;
    double rawHyd = 0.0;
    double timeoutProb = 0.0;
};

StyleHydSummary computeStyleHydSummary(const BrewStylePrior &sp, double doseG, const FollowerValueSurface *fv,
                                       const UnifiedStackelbergConfig &cfg) {
    StyleHydSummary out{};
    const ProfileHydraulicTarget darcy = deriveProfileHydraulicTarget(sp, doseG);
    out.darcyTarget = darcy.isInformative ? darcy.logConductanceTarget : -0.30;
    out.darcySigma = darcy.isInformative ? std::max(0.32, darcy.logConductanceSigma) : 0.55;

    if (fv == nullptr || !fv->isLoaded()) {
        out.vMax = 0.0;
        out.rewSpan = 0.0;
        out.darcyW = std::max(0.35, cfg.darcyFlatnessMaxWeight);
        return out;
    }

    std::array<double, 11> rews{};
    std::array<double, 11> tos{};
    std::array<double, 11> durs{};
    double minR = std::numeric_limits<double>::infinity();
    double maxR = -std::numeric_limits<double>::infinity();
    for (std::size_t k = 0u; k < kLogG0VmaxGrid.size(); ++k) {
        FollowerValuePrediction pr{};
        if (!fv->predict(kLogG0VmaxGrid[k], doseG, sp, pr)) {
            pr = FollowerValuePrediction{};
        }
        rews[k] = pr.expectedReward;
        tos[k] = std::clamp(pr.timeoutProb, 0.0, 1.0);
        durs[k] = pr.expectedDurationS;
        minR = std::min(minR, rews[k]);
        maxR = std::max(maxR, rews[k]);
    }
    out.rewSpan = std::max(0.0, maxR - minR);
    out.darcyW = std::clamp(cfg.darcyFlatnessMaxWeight * std::max(0.0, 1.0 - out.rewSpan / 0.60), 0.0,
                            cfg.darcyFlatnessMaxWeight);
    double vMax = -std::numeric_limits<double>::infinity();
    for (std::size_t k = 0u; k < kLogG0VmaxGrid.size(); ++k) {
        const double durOver = std::max(0.0, (durs[k] - cfg.durationSoftCapS) / 15.0);
        const double durPen = cfg.durationPenaltyWeight * durOver * durOver;
        const double dErr = (kLogG0VmaxGrid[k] - out.darcyTarget) / out.darcySigma;
        const double darcyPen = out.darcyW * std::log1p(0.5 * dErr * dErr);
        const double score = rews[k] - cfg.timeoutPenaltyWeight * tos[k] - durPen - darcyPen;
        vMax = std::max(vMax, score);
    }
    out.vMax = std::isfinite(vMax) ? vMax : 0.0;
    return out;
}

PriorEval evalUnifiedPriorSingle(double meanLogG0, double stdLogG0, double doseG, const BrewStylePrior &sp,
                                 const StyleHydSummary &sum, const FollowerValueSurface *fv,
                                 const UnifiedStackelbergConfig &cfg) {
    PriorEval res{};
    if (fv == nullptr || !fv->isLoaded()) {
        const double err2 = (meanLogG0 - sum.darcyTarget) * (meanLogG0 - sum.darcyTarget) + stdLogG0 * stdLogG0;
        double rawHyd = -0.55 * std::log1p(0.5 * err2 / (sum.darcySigma * sum.darcySigma));
        const UnifiedFeasibilityBounds b = computeG0FeasibleIntentBounds(meanLogG0, doseG);
        const double toProb =
            (static_cast<double>(sp.maxPressureBar) < b.maxPressureMinBar - 0.1 ||
             static_cast<double>(sp.defaultBrewRatio) > b.ratioMax + 0.1)
                ? 0.55
                : 0.05;
        rawHyd -= cfg.timeoutPenaltyWeight * toProb;
        res.mUni = rawHyd;
        res.rawHyd = rawHyd;
        res.timeoutProb = toProb;
        return res;
    }

    const double sig = std::max(0.0, stdLogG0);
    const std::size_t nNodes = (sig < 1e-4) ? 1u : kGh5Nodes.size();
    double rawHyd = 0.0;
    double expTo = 0.0;
    for (std::size_t q = 0u; q < nNodes; ++q) {
        const double z = (nNodes == 1u) ? 0.0 : kGh5Nodes[q];
        const double w = (nNodes == 1u) ? 1.0 : kGh5Weights[q];
        const double lg = meanLogG0 + sig * z;
        FollowerValuePrediction pr{};
        if (!fv->predict(lg, doseG, sp, pr)) {
            pr = FollowerValuePrediction{};
        }
        const double to = std::clamp(pr.timeoutProb, 0.0, 1.0);
        const double durOver = std::max(0.0, (pr.expectedDurationS - cfg.durationSoftCapS) / 15.0);
        const double durPen = cfg.durationPenaltyWeight * durOver * durOver;
        const double dErr = (lg - sum.darcyTarget) / sum.darcySigma;
        const double darcyPen = sum.darcyW * std::log1p(0.5 * dErr * dErr);
        rawHyd += w * (pr.expectedReward - cfg.timeoutPenaltyWeight * to - durPen - darcyPen);
        expTo += w * to;
    }
    res.rawHyd = rawHyd;
    res.timeoutProb = std::clamp(expTo, 0.0, 1.0);
    res.mUni = (rawHyd - sum.vMax) + cfg.populationStylePriorWeight * sum.vMax;
    return res;
}

struct AdditiveGpPosterior {
    std::vector<std::array<double, 2>> hwCoords;
    std::vector<std::array<double, 2>> inCoords;
    std::vector<std::array<double, 2>> obsRp;
    std::vector<double> obsPriors;
    std::vector<double> alpha;   // (N,)
    std::vector<double> postCov; // (N, N)
    std::vector<double> kInv;    // (N, N)
    std::vector<double> fMap;    // (N,)
};

bool fitAdditiveLaplaceGp(const std::vector<std::array<double, 2>> &hwCoords,
                          const std::vector<std::array<double, 2>> &inCoords, const std::vector<double> &priorMeans,
                          const std::vector<WeightedPair> &pairs, const UnifiedStackelbergConfig &cfg,
                          AdditiveGpPosterior &outPost) {
    const std::size_t n = hwCoords.size();
    outPost.hwCoords = hwCoords;
    outPost.inCoords = inCoords;
    outPost.obsPriors = priorMeans;

    std::vector<double> K(n * n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = 0u; j < n; ++j) {
            const double kh = rbf2(hwCoords[i], hwCoords[j], cfg.hwLengthscaleLogG, cfg.hwLengthscaleDose, cfg.hwSignalVar);
            const double ki = rbf2(inCoords[i], inCoords[j], cfg.intentLengthscaleRatio, cfg.intentLengthscalePressure,
                                   cfg.intentSignalVar);
            K[i * n + j] = kh + ki + ((i == j) ? 1e-4 : 0.0);
        }
    }
    if (!invertSpd(K, n, outPost.kInv)) {
        return false;
    }
    if (pairs.empty()) {
        outPost.alpha.assign(n, 0.0);
        outPost.postCov = std::move(K);
        outPost.fMap = priorMeans;
        return true;
    }
    // Release K before allocating Laplace Hessian H so peak internal SRAM stays bounded at high N.
    K.clear();
    K.shrink_to_fit();

    std::vector<double> delta(n, 0.0);
    const double invSig = 1.0 / std::max(0.05, kSqrt2 * cfg.gpNoiseSigma);
    const double jnd = cfg.gpJndGamma;

    std::vector<double> grad(n, 0.0);
    std::vector<double> H(n * n, 0.0);
    std::vector<double> step(n, 0.0);

    for (int iter = 0; iter < cfg.laplaceMaxIters; ++iter) {
        for (std::size_t i = 0u; i < n; ++i) {
            double kv = 0.0;
            for (std::size_t j = 0u; j < n; ++j) {
                kv += outPost.kInv[i * n + j] * delta[j];
            }
            grad[i] = -kv;
        }
        H = outPost.kInv;
        for (const auto &pr : pairs) {
            if (pr.weight <= 1e-4 || pr.newIdx == pr.anchorIdx || pr.newIdx >= n || pr.anchorIdx >= n) {
                continue;
            }
            const double diffF = (priorMeans[pr.newIdx] + delta[pr.newIdx]) - (priorMeans[pr.anchorIdx] + delta[pr.anchorIdx]);
            double gD = 0.0;
            double hD = 0.0;
            if (pr.label == PreferenceLabel::NEW_BETTER) {
                const double z = std::clamp((diffF - jnd) * invSig, -8.0, 8.0);
                const double cdf = std::clamp(normCdf(z), 1e-12, 1.0);
                const double ratio = normPdf(z) / cdf;
                gD = pr.weight * invSig * ratio;
                hD = pr.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
            } else if (pr.label == PreferenceLabel::ANCHOR_BETTER) {
                const double z = std::clamp((-diffF - jnd) * invSig, -8.0, 8.0);
                const double cdf = std::clamp(normCdf(z), 1e-12, 1.0);
                const double ratio = normPdf(z) / cdf;
                gD = -pr.weight * invSig * ratio;
                hD = pr.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
            } else {
                const double z1 = std::clamp((jnd - diffF) * invSig, -8.0, 8.0);
                const double z2 = std::clamp((-jnd - diffF) * invSig, -8.0, 8.0);
                const double p1 = normPdf(z1);
                const double p2 = normPdf(z2);
                const double prob = std::max(1e-12, normCdf(z1) - normCdf(z2));
                const double r = (p2 - p1) / prob;
                gD = pr.weight * invSig * r;
                const double num2 = (z1 * p1 - z2 * p2) / prob;
                hD = pr.weight * (invSig * invSig) * std::max(0.0, num2 + r * r);
            }
            grad[pr.newIdx] += gD;
            grad[pr.anchorIdx] -= gD;
            H[pr.newIdx * n + pr.newIdx] += hD;
            H[pr.anchorIdx * n + pr.anchorIdx] += hD;
            H[pr.newIdx * n + pr.anchorIdx] -= hD;
            H[pr.anchorIdx * n + pr.newIdx] -= hD;
        }
        for (std::size_t i = 0u; i < n; ++i) {
            H[i * n + i] += 1e-5;
        }
        if (!solveSpd(H, n, grad, step)) {
            return false;
        }
        double normSq = 0.0;
        for (double v : step) {
            normSq += v * v;
        }
        const double stepNorm = std::sqrt(normSq);
        const double scale = (stepNorm > 1.5) ? (1.5 / stepNorm) : 1.0;
        for (std::size_t i = 0u; i < n; ++i) {
            delta[i] += step[i] * scale;
        }
        if (stepNorm < 1e-5) {
            break;
        }
    }

    // Final Hessian at delta_map for exact posterior covariance.
    H = outPost.kInv;
    for (const auto &pr : pairs) {
        if (pr.weight <= 1e-4 || pr.newIdx == pr.anchorIdx || pr.newIdx >= n || pr.anchorIdx >= n) {
            continue;
        }
        const double diffF = (priorMeans[pr.newIdx] + delta[pr.newIdx]) - (priorMeans[pr.anchorIdx] + delta[pr.anchorIdx]);
        double hD = 0.0;
        if (pr.label == PreferenceLabel::NEW_BETTER) {
            const double z = std::clamp((diffF - jnd) * invSig, -8.0, 8.0);
            const double ratio = normPdf(z) / std::clamp(normCdf(z), 1e-12, 1.0);
            hD = pr.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
        } else if (pr.label == PreferenceLabel::ANCHOR_BETTER) {
            const double z = std::clamp((-diffF - jnd) * invSig, -8.0, 8.0);
            const double ratio = normPdf(z) / std::clamp(normCdf(z), 1e-12, 1.0);
            hD = pr.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
        } else {
            const double z1 = std::clamp((jnd - diffF) * invSig, -8.0, 8.0);
            const double z2 = std::clamp((-jnd - diffF) * invSig, -8.0, 8.0);
            const double p1 = normPdf(z1);
            const double p2 = normPdf(z2);
            const double prob = std::max(1e-12, normCdf(z1) - normCdf(z2));
            const double r = (p2 - p1) / prob;
            const double num2 = (z1 * p1 - z2 * p2) / prob;
            hD = pr.weight * (invSig * invSig) * std::max(0.0, num2 + r * r);
        }
        H[pr.newIdx * n + pr.newIdx] += hD;
        H[pr.anchorIdx * n + pr.anchorIdx] += hD;
        H[pr.newIdx * n + pr.anchorIdx] -= hD;
        H[pr.anchorIdx * n + pr.newIdx] -= hD;
    }
    for (std::size_t i = 0u; i < n; ++i) {
        H[i * n + i] += 1e-5;
    }
    if (!invertSpd(H, n, outPost.postCov)) {
        return false;
    }
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = i + 1u; j < n; ++j) {
            const double sym = 0.5 * (outPost.postCov[i * n + j] + outPost.postCov[j * n + i]);
            outPost.postCov[i * n + j] = sym;
            outPost.postCov[j * n + i] = sym;
        }
    }
    outPost.alpha.assign(n, 0.0);
    outPost.fMap.assign(n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        double a = 0.0;
        for (std::size_t j = 0u; j < n; ++j) {
            a += outPost.kInv[i * n + j] * delta[j];
        }
        outPost.alpha[i] = a;
        outPost.fMap[i] = priorMeans[i] + delta[i];
    }
    return true;
}

struct HwEvalOption {
    bool valid = false;
    bool cancelled = false;
    double grindStep = 0.0;
    double doseG = 18.0;
    double predLg = PUCK_LOG_G0_DEFAULT;
    double predLgStd = 0.0;
    double predTo = 0.0;
    double curTo = 0.0;
    double toDrop = 0.0;
    double directGain = 0.0;
    double evalGain = 0.0;
    double unlockGain = 0.0;
    bool wantFineUp = false;
    bool safetyClamped = false;
};

struct IntentGridCache {
    std::vector<std::array<double, 2>> phys; // [ratio, maxP]
    std::vector<std::array<double, 2>> norm;
    std::vector<BrewStylePrior> styles;
    std::vector<StyleHydSummary> hydSums;
};

inline UnifiedIntentPoint makeGridIntentPoint(const std::array<double, 2> &rp, const UnifiedStackelbergConfig &cfg) {
    UnifiedIntentPoint pt{};
    pt.targetRatio = round3(rp[0]);
    pt.maxPressureBar = round3(rp[1]);
    pt.flowModeBias = (rp[1] <= cfg.flowModePressureThresholdBar) ? 0.80 : 0.45;
    pt.temperatureC = (rp[1] <= cfg.flowModePressureThresholdBar) ? cfg.soupTemperatureC : cfg.defaultTemperatureC;
    return pt;
}

bool buildIntentGridCache(const UnifiedStackelbergConfig &cfg, const BrewStylePrior &equippedStyle, double curDose,
                          const FollowerValueSurface *fv, IntentGridCache &outCache, YieldCallback onYield,
                          void *yieldCtx) {
    const std::size_t nr = cfg.intentGridRatioCount;
    const std::size_t np = cfg.intentGridPressureCount;
    const std::size_t m = nr * np;
    outCache.phys.resize(m);
    outCache.norm.resize(m);
    outCache.styles.resize(m);
    outCache.hydSums.resize(m);

    std::size_t idx = 0u;
    for (std::size_t ir = 0u; ir < nr; ++ir) {
        const double r = (nr > 1u) ? (cfg.ratioMin + (cfg.ratioMax - cfg.ratioMin) * (static_cast<double>(ir) / static_cast<double>(nr - 1u)))
                                   : cfg.ratioMin;
        for (std::size_t ip = 0u; ip < np; ++ip) {
            if (onYield != nullptr && (idx & 15u) == 0u && !onYield(yieldCtx)) {
                return false;
            }
            const double p = (np > 1u) ? (cfg.pressureMinBar + (cfg.pressureMaxBar - cfg.pressureMinBar) *
                                                                   (static_cast<double>(ip) / static_cast<double>(np - 1u)))
                                       : cfg.pressureMinBar;
            outCache.phys[idx] = {r, p};
            outCache.norm[idx] = normIntent(r, p);

            if (cfg.mode == UnifiedControlMode::ProfileLocked) {
                outCache.styles[idx] = equippedStyle;
            } else {
                const UnifiedIntentPoint pt = makeGridIntentPoint(outCache.phys[idx], cfg);
                double dummyY = 36.0;
                outCache.styles[idx] = unifiedIntentToStylePrior(pt, curDose, dummyY, cfg.flowModePressureThresholdBar,
                                                                 cfg.soupTemperatureC, cfg.controlModeOverride, true);
            }
            outCache.hydSums[idx] = computeStyleHydSummary(outCache.styles[idx], curDose, fv, cfg);
            ++idx;
        }
    }
    return true;
}

bool evalIntentGridAtLogG0(const IntentGridCache &cache, double meanLg, double stdLg, double curDose,
                           const FollowerValueSurface *fv, const UnifiedStackelbergConfig &cfg,
                           std::vector<double> *outMUni, std::vector<double> &outRawHyd,
                           std::vector<double> &outTo, YieldCallback onYield, void *yieldCtx) {
    const std::size_t m = cache.phys.size();
    if (outMUni != nullptr) {
        outMUni->resize(m);
    }
    outRawHyd.resize(m);
    outTo.resize(m);
    for (std::size_t j = 0u; j < m; ++j) {
        if (onYield != nullptr && (j & 31u) == 0u && !onYield(yieldCtx)) {
            return false;
        }
        const PriorEval pe = evalUnifiedPriorSingle(meanLg, stdLg, curDose, cache.styles[j], cache.hydSums[j], fv, cfg);
        if (outMUni != nullptr) {
            (*outMUni)[j] = pe.mUni;
        }
        outRawHyd[j] = pe.rawHyd;
        outTo[j] = pe.timeoutProb;
    }
    return true;
}

HwEvalOption evaluateHwAxisOption(const UnifiedIntentPoint &targetIntent, double curGrind, double curDose,
                                  double evalTs, bool hasEvalTs, const PuckHydraulicsKalmanFilter &kf,
                                  const AdditiveGpPosterior &post, const BrewStylePrior &equippedStyle,
                                  const FollowerValueSurface *fv, const UnifiedStackelbergConfig &cfg,
                                  std::size_t validCount, bool includeUcbExplore, YieldCallback onYield,
                                  void *yieldCtx) {
    HwEvalOption out{};
    const double stepCap = kf.slopeCalibrated() ? cfg.maxGrindStepCalibrated : cfg.maxGrindStepUncalibrated;
    const double gLo = std::max(cfg.grindMin, curGrind - stepCap);
    const double gHi = std::min(cfg.grindMax, curGrind + stepCap);

    std::vector<double> gGrid;
    gGrid.reserve(cfg.hwGridGrindCount + 1u);
    for (std::size_t i = 0u; i < cfg.hwGridGrindCount; ++i) {
        const double g = (cfg.hwGridGrindCount > 1u)
                             ? (gLo + (gHi - gLo) * (static_cast<double>(i) / static_cast<double>(cfg.hwGridGrindCount - 1u)))
                             : gLo;
        gGrid.push_back(g);
    }
    gGrid.push_back(std::clamp(curGrind, gLo, gHi));
    std::sort(gGrid.begin(), gGrid.end());
    gGrid.erase(std::unique(gGrid.begin(), gGrid.end(), [](double a, double b) { return std::fabs(a - b) <= 1e-12; }),
                gGrid.end());

    std::vector<double> dGrid;
    if (cfg.allowDoseOptimization && cfg.maxDoseStepG > 0.0 && cfg.hwGridDoseCount > 1u) {
        const double dLo = std::max(cfg.doseMinG, curDose - cfg.maxDoseStepG);
        const double dHi = std::min(cfg.doseMaxG, curDose + cfg.maxDoseStepG);
        dGrid.reserve(cfg.hwGridDoseCount + 1u);
        for (std::size_t i = 0u; i < cfg.hwGridDoseCount; ++i) {
            dGrid.push_back(dLo + (dHi - dLo) * (static_cast<double>(i) / static_cast<double>(cfg.hwGridDoseCount - 1u)));
        }
        dGrid.push_back(std::clamp(curDose, dLo, dHi));
        std::sort(dGrid.begin(), dGrid.end());
        dGrid.erase(std::unique(dGrid.begin(), dGrid.end(), [](double a, double b) { return std::fabs(a - b) <= 1e-12; }),
                    dGrid.end());
    } else {
        dGrid.push_back(std::clamp(curDose, cfg.doseMinG, cfg.doseMaxG));
    }

    BrewStylePrior sp = equippedStyle;
    if (cfg.mode != UnifiedControlMode::ProfileLocked) {
        double dummyY = 36.0;
        sp = unifiedIntentToStylePrior(targetIntent, curDose, dummyY, cfg.flowModePressureThresholdBar,
                                       cfg.soupTemperatureC, cfg.controlModeOverride, true);
    }

    // Precompute style summary for each unique candidate dose (typically 1..6 values).
    std::vector<StyleHydSummary> doseSums(dGrid.size());
    for (std::size_t di = 0u; di < dGrid.size(); ++di) {
        doseSums[di] = computeStyleHydSummary(sp, dGrid[di], fv, cfg);
    }
    const StyleHydSummary curDoseSum = computeStyleHydSummary(sp, curDose, fv, cfg);

    // Precompute constant intent kernel vector `k_in_const(targetIntent, obs)`
    const std::size_t nObs = post.hwCoords.size();
    const std::array<double, 2> tInNorm = normIntent(targetIntent.targetRatio, targetIntent.maxPressureBar);
    std::vector<double> kInConst(nObs, 0.0);
    for (std::size_t j = 0u; j < nObs; ++j) {
        kInConst[j] = rbf2(tInNorm, post.inCoords[j], cfg.intentLengthscaleRatio, cfg.intentLengthscalePressure,
                           cfg.intentSignalVar);
    }

    // Evaluate current physical hardware score cleanly.
    const HydraulicsPrediction curPred = kf.predict(curGrind, curDose, hasEvalTs, evalTs);
    const PriorEval curPrior =
        evalUnifiedPriorSingle(curPred.meanLogG0, curPred.epistemicStd, curDose, sp, curDoseSum, fv, cfg);
    const std::array<double, 2> curHwC = normHw(curPred.meanLogG0, curDose);
    double curRHw = 0.0;
    for (std::size_t j = 0u; j < nObs; ++j) {
        curRHw += rbf2(curHwC, post.hwCoords[j], cfg.hwLengthscaleLogG, cfg.hwLengthscaleDose, cfg.hwSignalVar) *
                  post.alpha[j];
    }
    const double curMeanScore = curPrior.mUni + curRHw;

    const double totalVar = cfg.hwSignalVar + cfg.intentSignalVar;
    const double betaHw = includeUcbExplore ? (0.35 * std::max(0.20, 1.0 - 0.14 * static_cast<double>(validCount > 0u ? (validCount - 1u) : 0u))) : 0.0;

    double bestAcq = -std::numeric_limits<double>::infinity();
    double bestRawG = curGrind;
    double bestRawD = curDose;

    std::vector<double> kStar(nObs, 0.0);
    std::vector<double> kCross(nObs, 0.0);
    std::size_t iterCnt = 0u;

    for (double gVal : gGrid) {
        for (std::size_t di = 0u; di < dGrid.size(); ++di) {
            if (onYield != nullptr && (iterCnt & 15u) == 0u && !onYield(yieldCtx)) {
                out.cancelled = true;
                return out;
            }
            ++iterCnt;
            const double dVal = dGrid[di];
            const HydraulicsPrediction pred = kf.predict(gVal, dVal, hasEvalTs, evalTs);
            const PriorEval pe =
                evalUnifiedPriorSingle(pred.meanLogG0, pred.epistemicStd, dVal, sp, doseSums[di], fv, cfg);
            const std::array<double, 2> cHw = normHw(pred.meanLogG0, dVal);

            double rHw = 0.0;
            for (std::size_t j = 0u; j < nObs; ++j) {
                const double kh = rbf2(cHw, post.hwCoords[j], cfg.hwLengthscaleLogG, cfg.hwLengthscaleDose, cfg.hwSignalVar);
                rHw += kh * post.alpha[j];
                kStar[j] = kh + kInConst[j];
            }

            double acq = pe.mUni + rHw;
            if (includeUcbExplore) {
                for (std::size_t j = 0u; j < nObs; ++j) {
                    double s = 0.0;
                    for (std::size_t k = 0u; k < nObs; ++k) {
                        s += kStar[k] * post.kInv[k * nObs + j];
                    }
                    kCross[j] = s;
                }
                double term1 = 0.0;
                double term2 = 0.0;
                for (std::size_t j = 0u; j < nObs; ++j) {
                    term1 += kCross[j] * kStar[j];
                    double pc = 0.0;
                    for (std::size_t k = 0u; k < nObs; ++k) {
                        pc += post.postCov[j * nObs + k] * kCross[k];
                    }
                    term2 += kCross[j] * pc;
                }
                const double postStd = std::sqrt(std::max(1e-6, totalVar - term1 + term2));
                acq += betaHw * postStd;
            }
            if (curPrior.timeoutProb >= cfg.maxAllowedTimeoutProb) {
                acq -= 0.80 * std::max(0.0, pe.timeoutProb - curPrior.timeoutProb);
            }
            if (acq > bestAcq) {
                bestAcq = acq;
                bestRawG = gVal;
                bestRawD = dVal;
            }
        }
    }

    const double gClamped = quantizeToGrid(std::clamp(bestRawG, curGrind - stepCap, curGrind + stepCap), cfg.grindMin,
                                           cfg.grindMax, cfg.grindResolution);
    double dClamped = quantizeToGrid(std::clamp(bestRawD, curDose - cfg.maxDoseStepG, curDose + cfg.maxDoseStepG),
                                     cfg.doseMinG, cfg.doseMaxG, cfg.doseResolutionG);
    if (!cfg.allowDoseOptimization) {
        dClamped = std::clamp(curDose, cfg.doseMinG, cfg.doseMaxG);
    }

    const bool safetyClamped =
        (std::fabs(gClamped - cfg.grindMin) < 1e-6) || (std::fabs(gClamped - cfg.grindMax) < 1e-6) ||
        (std::fabs(gClamped - curGrind) >= stepCap - 1e-6);

    const HydraulicsPrediction qPred = kf.predict(gClamped, dClamped, hasEvalTs, evalTs);
    const StyleHydSummary qDoseSum = computeStyleHydSummary(sp, dClamped, fv, cfg);
    const PriorEval qPrior =
        evalUnifiedPriorSingle(qPred.meanLogG0, qPred.epistemicStd, dClamped, sp, qDoseSum, fv, cfg);
    const std::array<double, 2> qHwC = normHw(qPred.meanLogG0, dClamped);
    double qRHw = 0.0;
    for (std::size_t j = 0u; j < nObs; ++j) {
        qRHw += rbf2(qHwC, post.hwCoords[j], cfg.hwLengthscaleLogG, cfg.hwLengthscaleDose, cfg.hwSignalVar) *
                post.alpha[j];
    }
    const double qMeanScore = qPrior.mUni + qRHw;

    out.valid = true;
    out.grindStep = gClamped;
    out.doseG = dClamped;
    out.predLg = qPred.meanLogG0;
    out.predLgStd = qPred.epistemicStd;
    out.predTo = qPrior.timeoutProb;
    out.curTo = curPrior.timeoutProb;
    out.toDrop = curPrior.timeoutProb - qPrior.timeoutProb;
    out.directGain = qMeanScore - curMeanScore;
    out.evalGain = includeUcbExplore ? (bestAcq - curMeanScore) : out.directGain;
    out.safetyClamped = safetyClamped;
    return out;
}

} // namespace unified_detail

bool UnifiedIntentPoint::isValid() const {
    return std::isfinite(targetRatio) && targetRatio >= 1.2 && targetRatio <= 4.2 && std::isfinite(maxPressureBar) &&
           maxPressureBar >= 1.5 && maxPressureBar <= 10.5 && std::isfinite(flowModeBias) && flowModeBias >= 0.0 &&
           flowModeBias <= 1.0 && std::isfinite(temperatureC) && temperatureC >= 80.0 && temperatureC <= 100.0;
}

UnifiedFeasibilityBounds computeG0FeasibleIntentBounds(double logG0, double doseG, double minDarcyFlowGS) {
    UnifiedFeasibilityBounds out{};
    const double lg = std::isfinite(logG0) ? logG0 : PUCK_LOG_G0_DEFAULT;
    (void)doseG;
    const double qFloor = std::max(0.25, std::isfinite(minDarcyFlowGS) ? minDarcyFlowGS : 0.75);
    const double g0 = std::exp(std::clamp(lg, -2.5, 2.0));
    const double y = std::min(qFloor / std::max(g0, 1e-4), 5.0);
    const double pMinDarcy = 0.5 * (y * y + y * std::sqrt(y * y + 4.0));
    double pLo = std::clamp(pMinDarcy, 2.5, 8.2);
    const double pHi = 10.2;
    if (pLo >= pHi - 0.8) {
        pLo = pHi - 0.8;
    }

    double rLo = (lg <= 0.25) ? 1.45 : std::clamp(1.45 + 0.75 * (lg - 0.25), 1.45, 2.35);
    const double rHi = (lg >= -0.35) ? 3.70 : std::clamp(3.70 + 1.10 * (lg + 0.35), 2.30, 3.70);
    if (rLo >= rHi - 0.4) {
        rLo = std::max(1.35, rHi - 0.4);
    }

    out.ratioMin = unified_detail::round3(rLo);
    out.ratioMax = unified_detail::round3(rHi);
    out.maxPressureMinBar = unified_detail::round3(pLo);
    out.maxPressureMaxBar = unified_detail::round3(pHi);
    out.allowFlowMode = (lg >= -0.45);
    return out;
}

BrewStylePrior unifiedIntentToStylePrior(const UnifiedIntentPoint &intent, double doseG, double &outTargetYieldHintG,
                                         double flowModePressureThresholdBar, double soupTemperatureC,
                                         StylePumpMode pumpModeOverride, bool allowFlowMode) {
    const double safeDose = std::clamp(std::isfinite(doseG) ? doseG : 18.0, 8.0, 28.0);
    outTargetYieldHintG = std::clamp(intent.targetRatio * safeDose, 15.0, 85.0);
    const bool isLowPFlow = allowFlowMode && (intent.maxPressureBar <= flowModePressureThresholdBar);

    BrewStylePrior sp{};
    if (isLowPFlow || intent.flowModeBias >= 0.65) {
        sp.primaryPumpMode = StylePumpMode::Flow;
        sp.minPressureBar = static_cast<float>(std::min(0.5, std::max(0.5, intent.maxPressureBar - 0.8)));
        sp.minFlowMlS = 1.5f;
        sp.maxFlowMlS = 8.0f;
        sp.defaultTemperatureC = static_cast<float>(isLowPFlow ? std::min(intent.temperatureC, soupTemperatureC)
                                                               : intent.temperatureC);
    } else {
        sp.primaryPumpMode = StylePumpMode::Adaptive;
        const double minP = (intent.maxPressureBar <= 5.5) ? 0.5 : 1.0;
        sp.minPressureBar = static_cast<float>(std::min(minP, std::max(0.5, intent.maxPressureBar - 0.8)));
        sp.minFlowMlS = 0.4f;
        sp.maxFlowMlS = 7.5f;
        sp.defaultTemperatureC = static_cast<float>(intent.temperatureC);
    }
    sp.maxPressureBar = static_cast<float>(intent.maxPressureBar);
    sp.defaultBrewRatio = static_cast<float>(intent.targetRatio);

    if (pumpModeOverride != StylePumpMode::Adaptive) {
        sp = applyControlModeOverride(sp, pumpModeOverride);
    }
    return sp.isValid() ? sp : BrewStylePrior::openAdaptive();
}

UnifiedIntentPoint stylePriorToUnifiedIntent(const BrewStylePrior &stylePrior, double ratioMin, double ratioMax,
                                             double pressureMinBar, double pressureMaxBar) {
    UnifiedIntentPoint pt{};
    pt.targetRatio = unified_detail::round3(std::clamp(static_cast<double>(stylePrior.defaultBrewRatio), ratioMin, ratioMax));
    pt.maxPressureBar =
        unified_detail::round3(std::clamp(static_cast<double>(stylePrior.maxPressureBar), pressureMinBar, pressureMaxBar));
    pt.flowModeBias = (stylePrior.primaryPumpMode == StylePumpMode::Flow)
                          ? 0.85
                          : ((stylePrior.primaryPumpMode == StylePumpMode::Pressure) ? 0.15 : 0.45);
    pt.temperatureC = unified_detail::round2(std::clamp(static_cast<double>(stylePrior.defaultTemperatureC), 80.0, 100.0));
    return pt;
}

bool UnifiedStackelbergConfig::isValid() const {
    if (!std::isfinite(grindMin) || !std::isfinite(grindMax) || grindMax <= grindMin) {
        return false;
    }
    if (!std::isfinite(grindResolution) || grindResolution <= 0.0) {
        return false;
    }
    if (!std::isfinite(doseMinG) || !std::isfinite(doseMaxG) || doseMaxG <= doseMinG || doseMinG < 6.0 ||
        doseMaxG > 30.0) {
        return false;
    }
    if (!std::isfinite(doseResolutionG) || doseResolutionG <= 0.0) {
        return false;
    }
    if (!std::isfinite(maxGrindStepUncalibrated) || maxGrindStepUncalibrated <= 0.0 ||
        !std::isfinite(maxGrindStepCalibrated) || maxGrindStepCalibrated <= 0.0 || !std::isfinite(maxDoseStepG) ||
        maxDoseStepG < 0.0) {
        return false;
    }
    if (!std::isfinite(ratioMin) || !std::isfinite(ratioMax) || ratioMin < 1.2 || ratioMax > 4.2 ||
        ratioMin >= ratioMax) {
        return false;
    }
    if (!std::isfinite(pressureMinBar) || !std::isfinite(pressureMaxBar) || pressureMinBar < 1.5 ||
        pressureMaxBar > 10.5 || pressureMinBar >= pressureMaxBar) {
        return false;
    }
    if (!std::isfinite(yieldMinG) || !std::isfinite(yieldMaxG) || yieldMinG < 10.0 || yieldMaxG > 120.0 ||
        yieldMinG >= yieldMaxG) {
        return false;
    }
    if (!std::isfinite(yieldCorridorHalfWidth) || yieldCorridorHalfWidth < 0.04 || yieldCorridorHalfWidth > 0.50) {
        return false;
    }
    if (!std::isfinite(switchingCostHw) || switchingCostHw < 0.0 || !std::isfinite(maxAllowedTimeoutProb) ||
        maxAllowedTimeoutProb < 0.05 || maxAllowedTimeoutProb > 0.90) {
        return false;
    }
    if (!std::isfinite(gpNoiseSigma) || gpNoiseSigma <= 0.0 || !std::isfinite(hwSignalVar) || hwSignalVar <= 0.0 ||
        !std::isfinite(intentSignalVar) || intentSignalVar <= 0.0) {
        return false;
    }
    if (hwGridGrindCount < 3u || hwGridDoseCount < 1u || intentGridRatioCount < 3u || intentGridPressureCount < 3u) {
        return false;
    }
    return true;
}

void updateUnifiedMemoryOnShot(UnifiedReplayMemory &memory, const UnifiedStackelbergProposal *lastProposal,
                               const UnifiedStackelbergConfig &config, bool isFirstValidShot) {
    if (isFirstValidShot) {
        memory.shotsSinceIncumbentChange = 0;
    } else {
        memory.shotsSinceIncumbentChange += 1;
    }
    if (lastProposal == nullptr || !lastProposal->valid) {
        return;
    }
    if (lastProposal->axis == UnifiedDecisionAxis::HardwareGrindDose) {
        memory.requestedIntentsAtCurHw.clear();
        if (lastProposal->triggeredCorridorUnlock) {
            memory.pendingPostUnlockIntentProbe = true;
            memory.pendingUnlockDirection = lastProposal->unlockWantFineUp ? 1 : -1;
            memory.postUnlockEuboRemaining = std::max(memory.postUnlockEuboRemaining, config.postUnlockEuboShots);
        }
    } else {
        if (memory.requestedIntentsAtCurHw.size() >= UNIFIED_MAX_REQUESTED_INTENTS) {
            memory.requestedIntentsAtCurHw.erase(memory.requestedIntentsAtCurHw.begin());
        }
        memory.requestedIntentsAtCurHw.push_back(
            {lastProposal->intent.targetRatio, lastProposal->intent.maxPressureBar});
        memory.pendingPostUnlockIntentProbe = false;
        memory.pendingUnlockDirection = 0;
        if (memory.postUnlockEuboRemaining > 0) {
            memory.postUnlockEuboRemaining -= 1;
        }
    }
}

void updateUnifiedMemoryOnComparison(UnifiedReplayMemory &memory, const UnifiedStackelbergProposal *lastProposal,
                                     PreferenceLabel label, bool newShotIsLatest, bool anchorIsIncumbent) {
    if (lastProposal != nullptr && lastProposal->valid &&
        lastProposal->axis == UnifiedDecisionAxis::HardwareGrindDose && newShotIsLatest) {
        memory.lastHwMoveLost = (label == PreferenceLabel::ANCHOR_BETTER);
    } else if (newShotIsLatest) {
        memory.lastHwMoveLost = false;
    }
    if (label == PreferenceLabel::NEW_BETTER && anchorIsIncumbent) {
        memory.shotsSinceIncumbentChange = 0;
    }
}

UnifiedIntentPoint verifiedUnifiedIntentForObservation(const UnifiedShotObservation &obs,
                                                       const UnifiedStackelbergConfig &config) {
    using namespace unified_detail;
    const double rReal = obs.realizedRatio;
    const double pReal = obs.realizedPeakPressureBar;
    const bool isFlowOnlyOverride = (config.controlModeOverride == StylePumpMode::Flow);

    bool pFollowed = false;
    double pEff = pReal;
    if (obs.hasAppliedMaxPressureBar && std::isfinite(obs.appliedMaxPressureBar)) {
        const double ap = obs.appliedMaxPressureBar;
        const bool exceededCap = (pReal > ap + 0.60);
        const bool unexpectedLowPFlow = (!isFlowOnlyOverride) && (ap > config.flowModePressureThresholdBar + 1.0) &&
                                        (obs.realizedFlowModeFrac >= 0.70) &&
                                        (pReal <= config.flowModePressureThresholdBar + 0.30);
        if (!exceededCap && !unexpectedLowPFlow) {
            pEff = ap;
            pFollowed = true;
        }
    }

    double rEff = rReal;
    if (obs.hasAppliedTargetRatio && std::isfinite(obs.appliedTargetRatio) && !obs.timedOut) {
        const double ar = obs.appliedTargetRatio;
        const double relErr = std::fabs(rReal - ar) / std::max(ar, 0.5);
        const double corridorTol = std::max(config.yieldCorridorHalfWidth + 0.04, 0.16);
        if (relErr <= corridorTol) {
            rEff = ar;
        }
    }

    UnifiedIntentPoint pt{};
    pt.targetRatio = round3(std::clamp(rEff, config.ratioMin, config.ratioMax));
    pt.maxPressureBar = round3(std::clamp(pEff, config.pressureMinBar, config.pressureMaxBar));
    if (pFollowed) {
        pt.flowModeBias = (pt.maxPressureBar <= config.flowModePressureThresholdBar) ? 0.80 : 0.45;
    } else {
        pt.flowModeBias =
            (obs.realizedFlowModeFrac >= 0.50 || pt.maxPressureBar <= config.flowModePressureThresholdBar) ? 0.80 : 0.45;
    }
    pt.temperatureC = round2(std::clamp(obs.temperatureC, 80.0, 100.0));
    return pt;
}

bool runUnifiedStackelbergStep(const UnifiedShotObservation *observations, std::size_t observationCount,
                               const UnifiedComparison *comparisons, std::size_t comparisonCount, bool hasIncumbentIdx,
                               std::size_t incumbentIdx, const UnifiedReplayMemory &memory,
                               const UnifiedStackelbergConfig &config, double initialGrindStep, double initialDoseG,
                               const BrewStylePrior *equippedStylePrior, const FollowerValueSurface *followerValue,
                               const GrinderHydraulicsPrior &grinderPrior, const KalmanHydraulicsConfig &kalmanConfig,
                               bool hasQueryTimestamp, double queryTimestampS, UnifiedStackelbergProposal &outProposal,
                               YieldCallback onYield, void *yieldCtx) {
    using namespace unified_detail;
    outProposal = UnifiedStackelbergProposal{};

    if (!config.isValid() || !std::isfinite(initialGrindStep) || !std::isfinite(initialDoseG)) {
        return false;
    }
    if (initialGrindStep < config.grindMin || initialGrindStep > config.grindMax || initialDoseG < config.doseMinG ||
        initialDoseG > config.doseMaxG) {
        return false;
    }
    if (observationCount > UNIFIED_MAX_OBSERVATIONS || (observationCount > 0u && observations == nullptr)) {
        return false;
    }
    if (comparisonCount > 0u && comparisons == nullptr) {
        return false;
    }
    if (hasQueryTimestamp && !std::isfinite(queryTimestampS)) {
        return false;
    }

    BrewStylePrior effEquipped =
        (equippedStylePrior != nullptr && equippedStylePrior->isValid()) ? *equippedStylePrior
                                                                         : BrewStylePrior::openAdaptive();
    if (config.controlModeOverride != StylePumpMode::Adaptive) {
        effEquipped = applyControlModeOverride(effEquipped, config.controlModeOverride);
    }
    const UnifiedIntentPoint equippedIntent =
        stylePriorToUnifiedIntent(effEquipped, config.ratioMin, config.ratioMax, config.pressureMinBar,
                                  config.pressureMaxBar);

    const FollowerValueSurface *fv = (followerValue != nullptr && followerValue->isLoaded()) ? followerValue : nullptr;
    outProposal.usedFollowerValue = (fv != nullptr);

    // 1. Zero-trust filter out aborted/ignored observations and remap comparison/incumbent indices cleanly.
    std::vector<UnifiedShotObservation> validObs;
    validObs.reserve(observationCount);
    std::vector<int> rawToValid(observationCount, -1);
    std::size_t ignoredCount = 0u;

    for (std::size_t i = 0u; i < observationCount; ++i) {
        const auto &o = observations[i];
        if (o.abortedOrIgnored) {
            ++ignoredCount;
            continue;
        }
        if (!std::isfinite(o.timestampS) || !std::isfinite(o.actualGrindStep) || !std::isfinite(o.actualDoseG) ||
            o.actualDoseG < 6.0 || o.actualDoseG > 30.0 || !std::isfinite(o.realizedRatio) || o.realizedRatio < 0.4 ||
            o.realizedRatio > 8.0 || !std::isfinite(o.realizedPeakPressureBar) || o.realizedPeakPressureBar < 0.2 ||
            o.realizedPeakPressureBar > 13.0 || !std::isfinite(o.realizedFlowModeFrac) || o.realizedFlowModeFrac < 0.0 ||
            o.realizedFlowModeFrac > 1.0 || !std::isfinite(o.flowCapSaturatedFrac) || o.flowCapSaturatedFrac < 0.0 ||
            o.flowCapSaturatedFrac > 1.0 || !std::isfinite(o.shotTimeS) || o.shotTimeS < 1.0 || o.shotTimeS > 180.0 ||
            !std::isfinite(o.temperatureC) || o.temperatureC < 70.0 || o.temperatureC > 105.0) {
            return false;
        }
        if (o.hasObservedLogG0 &&
            (!std::isfinite(o.observedLogG0) || o.observedLogG0 < PUCK_LOG_G0_MIN - 0.5 ||
             o.observedLogG0 > PUCK_LOG_G0_MAX + 0.5)) {
            return false;
        }
        if (o.hasAppliedTargetRatio &&
            (!std::isfinite(o.appliedTargetRatio) || o.appliedTargetRatio < 0.4 || o.appliedTargetRatio > 8.0)) {
            return false;
        }
        if (o.hasAppliedMaxPressureBar && (!std::isfinite(o.appliedMaxPressureBar) || o.appliedMaxPressureBar < 0.5 ||
                                           o.appliedMaxPressureBar > 13.0)) {
            return false;
        }
        rawToValid[i] = static_cast<int>(validObs.size());
        validObs.push_back(o);
    }

    outProposal.validObservationCount = validObs.size();
    outProposal.ignoredObservationCount = ignoredCount;

    // 2. Initialize Kalman filter anchored at initialGrindStep.
    PuckHydraulicsKalmanFilter kf(config.higherIsCoarser, grinderPrior, kalmanConfig, true, initialGrindStep);

    // Shot 1 (0 valid observations): zero hardware friction safe baseline.
    if (validObs.empty()) {
        const double curG = unified_detail::quantizeToGrid(initialGrindStep, config.grindMin, config.grindMax, config.grindResolution);
        const double curD = unified_detail::quantizeToGrid(initialDoseG, config.doseMinG, config.doseMaxG, config.doseResolutionG);
        const HydraulicsPrediction pred = kf.predict(curG, curD, hasQueryTimestamp, queryTimestampS);
        const double yHint =
            std::clamp(static_cast<double>(effEquipped.suggestedYieldG(static_cast<float>(curD))), config.yieldMinG,
                       config.yieldMaxG);
        const StyleHydSummary sSum = computeStyleHydSummary(effEquipped, curD, fv, config);
        const PriorEval pe = evalUnifiedPriorSingle(pred.meanLogG0, pred.epistemicStd, curD, effEquipped, sSum, fv, config);

        outProposal.valid = true;
        outProposal.mode = config.mode;
        outProposal.axis = (config.mode == UnifiedControlMode::ProfileLocked)
                               ? UnifiedDecisionAxis::HardwareGrindDose
                               : UnifiedDecisionAxis::ProfileIntent;
        outProposal.grindStep = curG;
        outProposal.grindDeltaSteps = 0.0;
        outProposal.doseG = curD;
        outProposal.doseDeltaG = 0.0;
        outProposal.intent = equippedIntent;
        outProposal.stylePrior = effEquipped;
        outProposal.targetYieldHintG = yHint;
        outProposal.yieldCorridorMinMult = (config.mode == UnifiedControlMode::ProfileLocked) ? 0.85 : 0.50;
        outProposal.yieldCorridorMaxMult = (config.mode == UnifiedControlMode::ProfileLocked) ? 1.15 : 2.00;
        outProposal.predictedLogG0 = pred.meanLogG0;
        outProposal.predictedLogG0Std = pred.epistemicStd;
        outProposal.predictedTimeoutProb = pe.timeoutProb;
        outProposal.expectedHwGain = 0.0;
        outProposal.switchingCost = config.switchingCostHw;
        outProposal.triggeredCorridorUnlock = false;
        outProposal.acquisitionRegime = "shot1_baseline";
        outProposal.reason = (config.mode == UnifiedControlMode::ProfileLocked) ? "shot1_profile_locked_baseline"
                                                                                : "shot1_open_adaptive_baseline";
        outProposal.safetyClamped = false;
        outProposal.slopeCalibrated = kf.slopeCalibrated();
        outProposal.kalmanTheta0 = kf.theta0();
        outProposal.kalmanBetaG = kf.betaG();
        return true;
    }

    // 3. Assimilate chronological valid shots into Kalman filter.
    const std::size_t n = validObs.size();
    std::vector<bool> hasDiag(n, false);
    std::vector<HydraulicsUpdateDiagnostics> diags(n);
    std::size_t prepOutliers = 0u;
    double lastTs = validObs[0].timestampS;

    for (std::size_t i = 0u; i < n; ++i) {
        lastTs = std::max(lastTs, validObs[i].timestampS);
        if (validObs[i].hasObservedLogG0) {
            HydraulicsObservation hObs{};
            hObs.grindStep = validObs[i].actualGrindStep;
            hObs.doseG = validObs[i].actualDoseG;
            hObs.observedLogG0 = validObs[i].observedLogG0;
            hObs.timestampS = validObs[i].timestampS;
            HydraulicsUpdateDiagnostics d{};
            if (kf.update(hObs, d)) {
                hasDiag[i] = true;
                diags[i] = d;
                if (d.isPrepOutlier) {
                    ++prepOutliers;
                }
            }
        }
    }
    outProposal.slopeCalibrated = kf.slopeCalibrated();
    outProposal.kalmanTheta0 = kf.theta0();
    outProposal.kalmanBetaG = kf.betaG();
    outProposal.prepOutlierCount = prepOutliers;

    const double evalTs = hasQueryTimestamp ? queryTimestampS : lastTs;

    auto intentFromObs = [&](const UnifiedShotObservation &o) -> UnifiedIntentPoint {
        return verifiedUnifiedIntentForObservation(o, config);
    };

    auto styleForIntent = [&](const UnifiedIntentPoint &it, double dG, double &outY) -> BrewStylePrior {
        if (config.mode == UnifiedControlMode::ProfileLocked) {
            outY = std::clamp(static_cast<double>(effEquipped.suggestedYieldG(static_cast<float>(dG))), config.yieldMinG,
                              config.yieldMaxG);
            return effEquipped;
        }
        double yH = 36.0;
        BrewStylePrior sp = unifiedIntentToStylePrior(it, dG, yH, config.flowModePressureThresholdBar,
                                                      config.soupTemperatureC, config.controlModeOverride, true);
        outY = std::clamp(yH, config.yieldMinG, config.yieldMaxG);
        return sp;
    };

    // 4. Build physical coordinates & unified prior means for every valid observation.
    std::vector<std::array<double, 2>> hwCoords(n);
    std::vector<std::array<double, 2>> inCoords(n);
    std::vector<std::array<double, 2>> obsRp(n);
    std::vector<double> obsPriors(n, 0.0);

    for (std::size_t i = 0u; i < n; ++i) {
        const double lgI = validObs[i].hasObservedLogG0
                               ? validObs[i].observedLogG0
                               : kf.predict(validObs[i].actualGrindStep, validObs[i].actualDoseG, true,
                                            validObs[i].timestampS)
                                     .meanLogG0;
        hwCoords[i] = normHw(lgI, validObs[i].actualDoseG);
        const UnifiedIntentPoint itI =
            (config.mode == UnifiedControlMode::ProfileLocked) ? equippedIntent : intentFromObs(validObs[i]);
        obsRp[i] = {itI.targetRatio, itI.maxPressureBar};
        inCoords[i] = normIntent(itI.targetRatio, itI.maxPressureBar);

        double dummyY = 36.0;
        const BrewStylePrior spI = styleForIntent(itI, validObs[i].actualDoseG, dummyY);
        const StyleHydSummary sSum = computeStyleHydSummary(spI, validObs[i].actualDoseG, fv, config);
        const PriorEval pe = evalUnifiedPriorSingle(lgI, 0.0, validObs[i].actualDoseG, spI, sSum, fv, config);
        obsPriors[i] = pe.mUni;
    }

    // 5. Remap & Huber-downweight valid comparisons.
    std::vector<unified_detail::WeightedPair> wPairs;
    wPairs.reserve(comparisonCount);
    for (std::size_t c = 0u; c < comparisonCount; ++c) {
        const auto &cmp = comparisons[c];
        if (cmp.newIdx >= observationCount || cmp.anchorIdx >= observationCount) {
            continue;
        }
        const int ni = rawToValid[cmp.newIdx];
        const int ai = rawToValid[cmp.anchorIdx];
        if (ni < 0 || ai < 0 || ni == ai || !std::isfinite(cmp.weight) || cmp.weight <= 0.0) {
            continue;
        }
        const std::size_t un = static_cast<std::size_t>(ni);
        const std::size_t ua = static_cast<std::size_t>(ai);
        const double wn = hasDiag[un] ? diags[un].huberWeight : 1.0;
        const double wa = hasDiag[ua] ? diags[ua].huberWeight : 1.0;
        double effW = cmp.weight * std::min(wn, wa);
        if ((hasDiag[un] && diags[un].isPrepOutlier) || (hasDiag[ua] && diags[ua].isPrepOutlier)) {
            effW *= 0.25;
        }
        wPairs.push_back(unified_detail::WeightedPair{un, ua, cmp.label, effW});
    }

    AdditiveGpPosterior post{};
    post.obsRp = obsRp;
    if (!fitAdditiveLaplaceGp(hwCoords, inCoords, obsPriors, wPairs, config, post)) {
        return false;
    }
    post.obsRp = obsRp;

    // Resolve incumbent index inside `validObs`.
    std::size_t incIdx = 0u;
    if (hasIncumbentIdx && incumbentIdx < observationCount && rawToValid[incumbentIdx] >= 0) {
        incIdx = static_cast<std::size_t>(rawToValid[incumbentIdx]);
    } else {
        double bestF = -std::numeric_limits<double>::infinity();
        for (std::size_t i = 0u; i < n; ++i) {
            if (post.fMap[i] > bestF) {
                bestF = post.fMap[i];
                incIdx = i;
            }
        }
    }

    const UnifiedShotObservation &lastObs = validObs[n - 1u];
    const double curG = std::clamp(lastObs.actualGrindStep, config.grindMin, config.grindMax);
    const double curD = std::clamp(lastObs.actualDoseG, config.doseMinG, config.doseMaxG);
    const HydraulicsPrediction curPred = kf.predict(curG, curD, true, evalTs);
    const UnifiedIntentPoint incIntent =
        (config.mode == UnifiedControlMode::ProfileLocked) ? equippedIntent : intentFromObs(validObs[incIdx]);

    double effCHw = config.switchingCostHw;
    if (memory.lastHwMoveLost && !lastObs.timedOut) {
        effCHw *= config.nonImprovingHwCooldownMult;
    }

    // ------------------------------------------------------------------
    // Mode 1: PROFILE_LOCKED
    // ------------------------------------------------------------------
    if (config.mode == UnifiedControlMode::ProfileLocked) {
        const bool earlyCal = (n < 4u && !lastObs.timedOut);
        const HwEvalOption hwOpt =
            evaluateHwAxisOption(equippedIntent, curG, curD, evalTs, true, kf, post, effEquipped, fv, config, n,
                                 earlyCal, onYield, yieldCtx);
        if (hwOpt.cancelled) {
            outProposal.cancelled = true;
            return false;
        }
        if (!hwOpt.valid) {
            return false;
        }

        const bool flowCapPinnedCoarsen =
            (std::isfinite(lastObs.flowCapSaturatedFrac) && lastObs.flowCapSaturatedFrac >= 0.45 &&
             lastObs.realizedPeakPressureBar >= 7.0 && hwOpt.predLg > curPred.meanLogG0 + 0.05 &&
             hwOpt.evalGain > 0.02);
        const bool needMove = (hwOpt.evalGain > effCHw) || (lastObs.timedOut && hwOpt.toDrop > 0.05) ||
                              (lastObs.timedOut && hwOpt.predLg > curPred.meanLogG0 + 0.05 && hwOpt.evalGain > 0.02) ||
                              (hwOpt.curTo >= config.maxAllowedTimeoutProb && hwOpt.toDrop >= 0.12) ||
                              (!kf.slopeCalibrated() && hwOpt.evalGain > 0.08) || flowCapPinnedCoarsen;
        const bool movesHw = (std::fabs(hwOpt.grindStep - curG) >= 0.5 * config.grindResolution) ||
                             (std::fabs(hwOpt.doseG - curD) >= 0.5 * config.doseResolutionG);

        double nextG = curG;
        double nextD = curD;
        double predLg = curPred.meanLogG0;
        double predStd = curPred.epistemicStd;
        double predTo = hwOpt.curTo;
        const char *regime = "profile_locked_hold";
        const char *reason = "profile_locked_converged_hold";
        bool clamped = false;

        if (needMove && movesHw) {
            nextG = hwOpt.grindStep;
            nextD = hwOpt.doseG;
            predLg = hwOpt.predLg;
            predStd = hwOpt.predLgStd;
            predTo = hwOpt.predTo;
            regime = "profile_locked_hw_dial_in";
            reason = (lastObs.timedOut || hwOpt.curTo >= config.maxAllowedTimeoutProb)
                         ? "profile_locked_choke_rescue"
                         : ((flowCapPinnedCoarsen && hwOpt.evalGain <= effCHw)
                                ? "profile_locked_flow_cap_saturation_coarsen"
                                : "profile_locked_hw_gain_exceeds_switching_cost");
            clamped = hwOpt.safetyClamped;
        }

        double yHint = 36.0;
        const BrewStylePrior sp = styleForIntent(equippedIntent, nextD, yHint);
        outProposal.valid = true;
        outProposal.axis = UnifiedDecisionAxis::HardwareGrindDose;
        outProposal.mode = config.mode;
        outProposal.grindStep = nextG;
        outProposal.grindDeltaSteps = round4(nextG - curG);
        outProposal.doseG = nextD;
        outProposal.doseDeltaG = round4(nextD - curD);
        outProposal.intent = equippedIntent;
        outProposal.stylePrior = sp;
        outProposal.targetYieldHintG = yHint;
        outProposal.yieldCorridorMinMult = 0.85;
        outProposal.yieldCorridorMaxMult = 1.15;
        outProposal.predictedLogG0 = predLg;
        outProposal.predictedLogG0Std = predStd;
        outProposal.predictedTimeoutProb = predTo;
        outProposal.expectedHwGain = hwOpt.directGain;
        outProposal.switchingCost = effCHw;
        outProposal.triggeredCorridorUnlock = false;
        outProposal.acquisitionRegime = regime;
        outProposal.reason = reason;
        outProposal.safetyClamped = clamped;
        return true;
    }

    // ------------------------------------------------------------------
    // Mode 2: FULL_ADAPTIVE (Unified Switching-Cost Block-Coordinate BO)
    // ------------------------------------------------------------------
    const UnifiedIntentPoint hwAnchorIntent = wPairs.empty() ? equippedIntent : incIntent;

    const HwEvalOption hwDirect =
        evaluateHwAxisOption(hwAnchorIntent, curG, curD, evalTs, true, kf, post, effEquipped, fv, config, n, false,
                             onYield, yieldCtx);
    if (hwDirect.cancelled) {
        outProposal.cancelled = true;
        return false;
    }
    if (!hwDirect.valid) {
        return false;
    }

    // Precompute deterministic intent grid & V_max summaries ONCE for both corridor-unlock check and intent EUBO!
    IntentGridCache gridCache{};
    if (!buildIntentGridCache(config, effEquipped, curD, fv, gridCache, onYield, yieldCtx)) {
        outProposal.cancelled = true;
        return false;
    }
    std::vector<double> mGrid, rawHydGrid, toGrid;
    if (!evalIntentGridAtLogG0(gridCache, curPred.meanLogG0, curPred.epistemicStd, curD, fv, config, &mGrid, rawHydGrid,
                               toGrid, onYield, yieldCtx)) {
        outProposal.cancelled = true;
        return false;
    }

    const bool directMovesHw = (std::fabs(hwDirect.grindStep - curG) >= 0.5 * config.grindResolution) ||
                               (std::fabs(hwDirect.doseG - curD) >= 0.5 * config.doseResolutionG);
    const bool deferHwForPostUnlockTaste =
        memory.pendingPostUnlockIntentProbe && !lastObs.timedOut && hwDirect.curTo < config.maxAllowedTimeoutProb;

    bool chooseHw = false;
    HwEvalOption chosenHw = hwDirect;
    bool triggeredUnlock = false;
    const char *hwReason = "";
    double hwGainReported = hwDirect.directGain;

    if (!deferHwForPostUnlockTaste) {
        const bool inEarlyExplore = static_cast<int>(validObs.size()) < config.euboExploreShots;
        const bool flowCapPinnedCoarsen =
            (!inEarlyExplore && std::isfinite(lastObs.flowCapSaturatedFrac) && lastObs.flowCapSaturatedFrac >= 0.45 &&
             lastObs.realizedPeakPressureBar >= 7.0 && hwDirect.predLg > curPred.meanLogG0 + 0.05 &&
             hwDirect.directGain > 0.02);
        const bool directQualifies =
            directMovesHw &&
            (hwDirect.directGain > effCHw || (lastObs.timedOut && hwDirect.toDrop >= 0.08) ||
             (lastObs.timedOut && hwDirect.predLg > curPred.meanLogG0 + 0.05 && hwDirect.directGain > 0.02) ||
             (hwDirect.curTo >= config.maxAllowedTimeoutProb && hwDirect.toDrop >= 0.14) || flowCapPinnedCoarsen);

        // Detect novel coarsening G0-wall corridor unlock (`predLg > curLg + 0.05`).
        HwEvalOption unlockOpt{};
        bool hasUnlock = false;
        if (!wPairs.empty() && !lastObs.timedOut && hwDirect.curTo < config.maxAllowedTimeoutProb) {
            const std::size_t m = gridCache.phys.size();
            std::vector<double> rInGrid(m, 0.0);
            std::vector<double> hydDefGrid(m, 0.0);
            std::size_t dreamIdx = 0u;
            double bestDreamScore = -std::numeric_limits<double>::infinity();

            for (std::size_t j = 0u; j < m; ++j) {
                double rIn = 0.0;
                for (std::size_t k = 0u; k < n; ++k) {
                    rIn += rbf2(gridCache.norm[j], post.inCoords[k], config.intentLengthscaleRatio,
                                config.intentLengthscalePressure, config.intentSignalVar) *
                           post.alpha[k];
                }
                rInGrid[j] = rIn;
                const double vMaxJ = gridCache.hydSums[j].vMax;
                hydDefGrid[j] = vMaxJ - rawHydGrid[j];
                const double ds = rIn + config.populationStylePriorWeight * vMaxJ;
                if (ds > bestDreamScore) {
                    bestDreamScore = ds;
                    dreamIdx = j;
                }
            }

            const std::array<double, 2> incNorm = normIntent(incIntent.targetRatio, incIntent.maxPressureBar);
            double rInInc = 0.0;
            for (std::size_t k = 0u; k < n; ++k) {
                rInInc += rbf2(incNorm, post.inCoords[k], config.intentLengthscaleRatio,
                               config.intentLengthscalePressure, config.intentSignalVar) *
                          post.alpha[k];
            }
            double dummyY = 36.0;
            const BrewStylePrior spInc = styleForIntent(incIntent, curD, dummyY);
            const double vMaxInc = computeStyleHydSummary(spInc, curD, fv, config).vMax;
            const double incDreamScore = rInInc + config.populationStylePriorWeight * vMaxInc;

            // Ratio-banded safe pressure floor AND deficit-aware safe pressure ceiling around incIntent.targetRatio.
            // - pMinSafe keeps ratio-band priority so tiny 1.45x ratios never distort the floor for SOUP targets.
            // - pMaxSafe keeps hydDef <= 0.16 priority so coarse gushing pucks never report a fake 10.2 bar ceiling.
            double pMinSafe = std::numeric_limits<double>::infinity();
            double pMaxSafe = -std::numeric_limits<double>::infinity();
            for (std::size_t j = 0u; j < m; ++j) {
                if (std::fabs(gridCache.phys[j][0] - incIntent.targetRatio) <= 0.40 &&
                    toGrid[j] <= config.maxAllowedTimeoutProb && hydDefGrid[j] <= 0.16) {
                    pMinSafe = std::min(pMinSafe, gridCache.phys[j][1]);
                    pMaxSafe = std::max(pMaxSafe, gridCache.phys[j][1]);
                }
            }
            if (!std::isfinite(pMinSafe)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (std::fabs(gridCache.phys[j][0] - incIntent.targetRatio) <= 0.40 &&
                        toGrid[j] <= config.maxAllowedTimeoutProb) {
                        pMinSafe = std::min(pMinSafe, gridCache.phys[j][1]);
                    }
                }
            }
            if (!std::isfinite(pMinSafe)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (toGrid[j] <= config.maxAllowedTimeoutProb) {
                        pMinSafe = std::min(pMinSafe, gridCache.phys[j][1]);
                    }
                }
            }
            if (!std::isfinite(pMinSafe)) {
                pMinSafe = config.pressureMinBar;
            }
            if (!std::isfinite(pMaxSafe)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (toGrid[j] <= config.maxAllowedTimeoutProb && hydDefGrid[j] <= 0.16) {
                        pMaxSafe = std::max(pMaxSafe, gridCache.phys[j][1]);
                    }
                }
            }
            if (!std::isfinite(pMaxSafe)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (std::fabs(gridCache.phys[j][0] - incIntent.targetRatio) <= 0.40 &&
                        toGrid[j] <= config.maxAllowedTimeoutProb) {
                        pMaxSafe = std::max(pMaxSafe, gridCache.phys[j][1]);
                    }
                }
            }
            if (!std::isfinite(pMaxSafe)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (toGrid[j] <= config.maxAllowedTimeoutProb) {
                        pMaxSafe = std::max(pMaxSafe, gridCache.phys[j][1]);
                    }
                }
            }
            if (!std::isfinite(pMaxSafe)) {
                pMaxSafe = config.pressureMaxBar;
            }

            // Horizontal Darcy wall at low pressure: maximum safe ratio near incIntent.maxPressureBar.
            double rMaxSafeLowP = -std::numeric_limits<double>::infinity();
            for (std::size_t j = 0u; j < m; ++j) {
                if (gridCache.phys[j][1] <= incIntent.maxPressureBar + 0.60 &&
                    toGrid[j] <= config.maxAllowedTimeoutProb && hydDefGrid[j] <= 0.16) {
                    rMaxSafeLowP = std::max(rMaxSafeLowP, gridCache.phys[j][0]);
                }
            }
            if (!std::isfinite(rMaxSafeLowP)) {
                for (std::size_t j = 0u; j < m; ++j) {
                    if (gridCache.phys[j][1] <= incIntent.maxPressureBar + 0.60 &&
                        toGrid[j] <= config.maxAllowedTimeoutProb) {
                        rMaxSafeLowP = std::max(rMaxSafeLowP, gridCache.phys[j][0]);
                    }
                }
            }
            if (!std::isfinite(rMaxSafeLowP)) {
                rMaxSafeLowP = config.ratioMin;
            }

            const auto &dreamNorm = gridCache.norm[dreamIdx];
            const double distDreamInc = std::hypot(dreamNorm[0] - incNorm[0], dreamNorm[1] - incNorm[1]);
            double distDreamObs = std::numeric_limits<double>::infinity();
            for (std::size_t k = 0u; k < n; ++k) {
                distDreamObs = std::min(distDreamObs,
                                        std::hypot(dreamNorm[0] - post.inCoords[k][0], dreamNorm[1] - post.inCoords[k][1]));
            }
            const bool dreamNovel = (distDreamInc >= 0.08 && distDreamObs >= 0.08);
            bool hasIntentContrastPair = false;
            for (const auto &pr : wPairs) {
                if (std::fabs(post.obsRp[pr.newIdx][0] - post.obsRp[pr.anchorIdx][0]) > 0.30 ||
                    std::fabs(post.obsRp[pr.newIdx][1] - post.obsRp[pr.anchorIdx][1]) > 0.80) {
                    hasIntentContrastPair = true;
                    break;
                }
            }
            const double dreamToCur = toGrid[dreamIdx];
            const double dreamDefCur = hydDefGrid[dreamIdx];
            const bool dreamBlocked =
                hasIntentContrastPair && dreamNovel && (dreamToCur > config.maxAllowedTimeoutProb || dreamDefCur > 0.15) &&
                (rInGrid[dreamIdx] > rInInc + 0.01) &&
                (bestDreamScore >= incDreamScore + config.corridorUnlockMinRIntentGain);

            bool votedLowerP = false;
            bool votedHigherP = false;
            bool votedShorterR = false;
            for (const auto &pr : wPairs) {
                if ((pr.label == PreferenceLabel::NEW_BETTER &&
                     post.obsRp[pr.newIdx][1] < post.obsRp[pr.anchorIdx][1] - 0.8 &&
                     incIntent.maxPressureBar <= post.obsRp[pr.newIdx][1] + 0.8) ||
                    (pr.label == PreferenceLabel::ANCHOR_BETTER &&
                     post.obsRp[pr.anchorIdx][1] < post.obsRp[pr.newIdx][1] - 0.8 &&
                     incIntent.maxPressureBar <= post.obsRp[pr.anchorIdx][1] + 0.8)) {
                    votedLowerP = true;
                }
                if ((pr.label == PreferenceLabel::NEW_BETTER &&
                     post.obsRp[pr.newIdx][1] > post.obsRp[pr.anchorIdx][1] + 0.8 &&
                     incIntent.maxPressureBar >= post.obsRp[pr.newIdx][1] - 0.8) ||
                    (pr.label == PreferenceLabel::ANCHOR_BETTER &&
                     post.obsRp[pr.anchorIdx][1] > post.obsRp[pr.newIdx][1] + 0.8 &&
                     incIntent.maxPressureBar >= post.obsRp[pr.anchorIdx][1] - 0.8)) {
                    votedHigherP = true;
                }
                if ((pr.label == PreferenceLabel::NEW_BETTER &&
                     post.obsRp[pr.newIdx][0] <= 2.35 &&
                     post.obsRp[pr.newIdx][0] < post.obsRp[pr.anchorIdx][0] - 0.50 &&
                     std::fabs(post.obsRp[pr.newIdx][1] - post.obsRp[pr.anchorIdx][1]) <= 1.20 &&
                     incIntent.targetRatio <= post.obsRp[pr.newIdx][0] + 0.45) ||
                    (pr.label == PreferenceLabel::ANCHOR_BETTER &&
                     post.obsRp[pr.anchorIdx][0] <= 2.35 &&
                     post.obsRp[pr.anchorIdx][0] < post.obsRp[pr.newIdx][0] - 0.50 &&
                     std::fabs(post.obsRp[pr.newIdx][1] - post.obsRp[pr.anchorIdx][1]) <= 1.20 &&
                     incIntent.targetRatio <= post.obsRp[pr.anchorIdx][0] + 0.45)) {
                    votedShorterR = true;
                }
            }
            const UnifiedIntentPoint dreamObj = makeGridIntentPoint(gridCache.phys[dreamIdx], config);
            const bool pressedLowPWall = votedLowerP &&
                                         (dreamObj.maxPressureBar <= incIntent.maxPressureBar + 0.50) &&
                                         (pMinSafe > config.pressureMinBar + 0.55) &&
                                         (incIntent.maxPressureBar <= pMinSafe + 1.15) &&
                                         (incIntent.maxPressureBar < config.pressureMaxBar - 1.50);
            const bool pressedHighRLowPWall = votedLowerP && !votedShorterR &&
                                              (incIntent.maxPressureBar <= config.flowModePressureThresholdBar + 0.50) &&
                                              (dreamObj.maxPressureBar <= incIntent.maxPressureBar + 0.80) &&
                                              (rMaxSafeLowP < std::min(config.ratioMax - 0.50, 3.10));
            const bool pressedHighPWall = votedHigherP &&
                                          (dreamObj.maxPressureBar >= incIntent.maxPressureBar - 0.50) &&
                                          (pMaxSafe < config.pressureMaxBar - 1.20) &&
                                          (incIntent.maxPressureBar >= pMaxSafe - 1.15) &&
                                          (incIntent.maxPressureBar < config.pressureMaxBar - 1.50);

            if (dreamBlocked || pressedLowPWall || pressedHighRLowPWall || pressedHighPWall) {
                UnifiedIntentPoint targetUnlock = dreamObj;
                bool wantFineUp = false;
                std::size_t unlockRefIdx = dreamIdx;

                if (dreamBlocked) {
                    wantFineUp = (dreamToCur <= config.maxAllowedTimeoutProb) &&
                                 (targetUnlock.maxPressureBar > incIntent.maxPressureBar + 0.50) &&
                                 (pMaxSafe < config.pressureMaxBar - 1.00);
                } else if ((pressedLowPWall || pressedHighRLowPWall) &&
                           (!pressedHighPWall || dreamObj.maxPressureBar <= incIntent.maxPressureBar)) {
                    const double minTargetR = pressedHighRLowPWall ? 3.3 : 3.0;
                    const double targetPLo =
                        pressedHighRLowPWall ? std::min(incIntent.maxPressureBar, config.flowModePressureThresholdBar - 0.8)
                                             : std::min(config.flowModePressureThresholdBar - 0.5, pMinSafe - 2.0);
                    targetUnlock.targetRatio =
                        round3(std::clamp(std::max(incIntent.targetRatio, minTargetR), config.ratioMin, config.ratioMax));
                    targetUnlock.maxPressureBar =
                        round3(std::clamp(targetPLo, config.pressureMinBar, config.pressureMaxBar));
                    targetUnlock.flowModeBias = 0.80;
                    targetUnlock.temperatureC = config.soupTemperatureC;
                    wantFineUp = false;
                    const std::array<double, 2> tNorm = normIntent(targetUnlock.targetRatio, targetUnlock.maxPressureBar);
                    double bestDist = std::numeric_limits<double>::infinity();
                    for (std::size_t j = 0u; j < m; ++j) {
                        const double d = std::hypot(gridCache.norm[j][0] - tNorm[0], gridCache.norm[j][1] - tNorm[1]);
                        if (d < bestDist) {
                            bestDist = d;
                            unlockRefIdx = j;
                        }
                    }
                } else {
                    targetUnlock.targetRatio = round3(std::clamp(std::min(incIntent.targetRatio, 2.2), config.ratioMin, config.ratioMax));
                    targetUnlock.maxPressureBar =
                        round3(std::clamp(std::max(config.flowModePressureThresholdBar + 4.3, pMaxSafe + 3.0),
                                          config.pressureMinBar, config.pressureMaxBar));
                    targetUnlock.flowModeBias = 0.45;
                    targetUnlock.temperatureC = config.defaultTemperatureC;
                    wantFineUp = true;
                    const std::array<double, 2> tNorm = normIntent(targetUnlock.targetRatio, targetUnlock.maxPressureBar);
                    double bestDist = std::numeric_limits<double>::infinity();
                    for (std::size_t j = 0u; j < m; ++j) {
                        const double d = std::hypot(gridCache.norm[j][0] - tNorm[0], gridCache.norm[j][1] - tNorm[1]);
                        if (d < bestDist) {
                            bestDist = d;
                            unlockRefIdx = j;
                        }
                    }
                }

                HwEvalOption candHw =
                    evaluateHwAxisOption(targetUnlock, curG, curD, evalTs, true, kf, post, effEquipped, fv, config, n,
                                         false, onYield, yieldCtx);
                if (candHw.cancelled) {
                    outProposal.cancelled = true;
                    return false;
                }
                const bool dirOk = wantFineUp ? (candHw.predLg < curPred.meanLogG0 - 0.05)
                                              : (candHw.predLg > curPred.meanLogG0 + 0.05);
                if (candHw.valid && std::fabs(candHw.grindStep - curG) >= 0.5 * config.grindResolution && dirOk) {
                    std::vector<double> rhNew, toNew;
                    if (!evalIntentGridAtLogG0(gridCache, candHw.predLg, candHw.predLgStd, candHw.doseG, fv, config,
                                               nullptr, rhNew, toNew, onYield, yieldCtx)) {
                        outProposal.cancelled = true;
                        return false;
                    }
                    const double refDefCur = hydDefGrid[unlockRefIdx];
                    const double defNewRef = gridCache.hydSums[unlockRefIdx].vMax - rhNew[unlockRefIdx];
                    const double hydDefDrop = refDefCur - defNewRef;

                    double pMinNew = std::numeric_limits<double>::infinity();
                    double pMaxNew = -std::numeric_limits<double>::infinity();
                    for (std::size_t j = 0u; j < m; ++j) {
                        if (std::fabs(gridCache.phys[j][0] - incIntent.targetRatio) <= 0.40 &&
                            toNew[j] <= config.maxAllowedTimeoutProb && (gridCache.hydSums[j].vMax - rhNew[j]) <= 0.16) {
                            pMinNew = std::min(pMinNew, gridCache.phys[j][1]);
                            pMaxNew = std::max(pMaxNew, gridCache.phys[j][1]);
                        }
                    }
                    if (!std::isfinite(pMinNew)) {
                        for (std::size_t j = 0u; j < m; ++j) {
                            if (toNew[j] <= config.maxAllowedTimeoutProb && (gridCache.hydSums[j].vMax - rhNew[j]) <= 0.16) {
                                pMinNew = std::min(pMinNew, gridCache.phys[j][1]);
                                pMaxNew = std::max(pMaxNew, gridCache.phys[j][1]);
                            }
                        }
                    }
                    if (!std::isfinite(pMinNew)) {
                        pMinNew = pMinSafe;
                        pMaxNew = pMaxSafe;
                    }
                    const double pFloorDrop = pMinSafe - pMinNew;
                    const double pCeilRise = pMaxNew - pMaxSafe;
                    double rMaxNew = -std::numeric_limits<double>::infinity();
                    for (std::size_t j = 0u; j < m; ++j) {
                        if (gridCache.phys[j][1] <= incIntent.maxPressureBar + 0.60 &&
                            toNew[j] <= config.maxAllowedTimeoutProb && (gridCache.hydSums[j].vMax - rhNew[j]) <= 0.16) {
                            rMaxNew = std::max(rMaxNew, gridCache.phys[j][0]);
                        }
                    }
                    if (!std::isfinite(rMaxNew)) {
                        for (std::size_t j = 0u; j < m; ++j) {
                            if (gridCache.phys[j][1] <= incIntent.maxPressureBar + 0.60 &&
                                toNew[j] <= config.maxAllowedTimeoutProb) {
                                rMaxNew = std::max(rMaxNew, gridCache.phys[j][0]);
                            }
                        }
                    }
                    if (!std::isfinite(rMaxNew)) {
                        rMaxNew = rMaxSafeLowP;
                    }
                    const double rCeilRise = rMaxNew - rMaxSafeLowP;
                    const double corridorWidened =
                        wantFineUp ? pCeilRise : std::max(pFloorDrop, 1.25 * std::max(0.0, rCeilRise));
                    const bool materialUnlock = (candHw.toDrop >= config.corridorUnlockMinToDrop) ||
                                                (hydDefDrop >= 0.12) || (candHw.directGain >= config.switchingCostHw);
                    const bool targetUnlocked = (toNew[unlockRefIdx] <= config.maxAllowedTimeoutProb) &&
                                                (defNewRef <= std::max(0.16, refDefCur - 0.10));

                    if (materialUnlock &&
                        (targetUnlocked || corridorWidened >= config.corridorUnlockMinPDropBar || hydDefDrop >= 0.12)) {
                        candHw.unlockGain = std::max(0.0, candHw.directGain) + std::max(0.0, bestDreamScore - incDreamScore);
                        candHw.wantFineUp = wantFineUp;
                        unlockOpt = candHw;
                        hasUnlock = true;
                    }
                }
            }
        }

        const bool unlockQualifies = hasUnlock && (unlockOpt.unlockGain > effCHw);
        if (unlockQualifies && (!directQualifies || unlockOpt.unlockGain > hwDirect.directGain + 0.02)) {
            chooseHw = true;
            chosenHw = unlockOpt;
            triggeredUnlock = true;
            hwGainReported = unlockOpt.unlockGain;
            hwReason = "hardware_g0_wall_corridor_unlock";
        } else if (directQualifies) {
            chooseHw = true;
            chosenHw = hwDirect;
            triggeredUnlock = false;
            hwGainReported = hwDirect.directGain;
            hwReason = (lastObs.timedOut || hwDirect.curTo >= config.maxAllowedTimeoutProb)
                           ? "hardware_timeout_or_choke_rescue"
                           : ((flowCapPinnedCoarsen && hwDirect.directGain <= effCHw)
                                  ? "hardware_flow_cap_saturation_coarsen"
                                  : "hardware_direct_gain_exceeds_switching_cost");
        }
    }

    const double minYMult = round3(1.0 - config.yieldCorridorHalfWidth);
    const double maxYMult = round3(1.0 + config.yieldCorridorHalfWidth);

    if (chooseHw) {
        const UnifiedIntentPoint heldIntent = triggeredUnlock ? incIntent : hwAnchorIntent;
        double yHint = 36.0;
        const BrewStylePrior sp = styleForIntent(heldIntent, chosenHw.doseG, yHint);
        const StyleHydSummary sSum = computeStyleHydSummary(sp, chosenHw.doseG, fv, config);
        const PriorEval heldPe =
            evalUnifiedPriorSingle(chosenHw.predLg, chosenHw.predLgStd, chosenHw.doseG, sp, sSum, fv, config);

        outProposal.valid = true;
        outProposal.axis = UnifiedDecisionAxis::HardwareGrindDose;
        outProposal.mode = config.mode;
        outProposal.grindStep = chosenHw.grindStep;
        outProposal.grindDeltaSteps = round4(chosenHw.grindStep - curG);
        outProposal.doseG = chosenHw.doseG;
        outProposal.doseDeltaG = round4(chosenHw.doseG - curD);
        outProposal.intent = heldIntent;
        outProposal.stylePrior = sp;
        outProposal.targetYieldHintG = yHint;
        outProposal.yieldCorridorMinMult = minYMult;
        outProposal.yieldCorridorMaxMult = maxYMult;
        outProposal.predictedLogG0 = chosenHw.predLg;
        outProposal.predictedLogG0Std = chosenHw.predLgStd;
        outProposal.predictedTimeoutProb = heldPe.timeoutProb;
        outProposal.expectedHwGain = hwGainReported;
        outProposal.switchingCost = effCHw;
        outProposal.triggeredCorridorUnlock = triggeredUnlock;
        outProposal.unlockWantFineUp = triggeredUnlock ? chosenHw.wantFineUp : false;
        outProposal.acquisitionRegime = triggeredUnlock ? "hw_corridor_unlock" : "hw_switching_cost_move";
        outProposal.reason = hwReason;
        outProposal.safetyClamped = chosenHw.safetyClamped;
        return true;
    }

    // ------------------------------------------------------------------
    // Strict Single-Axis PROFILE_INTENT: hold (grind, dose) strictly FIXED!
    // ------------------------------------------------------------------
    const std::size_t m = gridCache.phys.size();
    const UnifiedFeasibilityBounds box = computeG0FeasibleIntentBounds(curPred.meanLogG0, curD);
    std::vector<std::size_t> candIndices;
    candIndices.reserve(m);
    for (std::size_t j = 0u; j < m; ++j) {
        const double r = gridCache.phys[j][0];
        const double p = gridCache.phys[j][1];
        if (r >= box.ratioMin - 1e-6 && r <= box.ratioMax + 1e-6 && p >= box.maxPressureMinBar - 1e-6 &&
            p <= box.maxPressureMaxBar + 1e-6 && toGrid[j] <= config.maxAllowedTimeoutProb) {
            candIndices.push_back(j);
        }
    }
    if (candIndices.empty()) {
        for (std::size_t j = 0u; j < m; ++j) {
            if (toGrid[j] <= config.maxAllowedTimeoutProb) {
                candIndices.push_back(j);
            }
        }
    }
    if (candIndices.empty()) {
        std::vector<double> sortedTo = toGrid;
        std::sort(sortedTo.begin(), sortedTo.end());
        const double q25 = sortedTo[sortedTo.size() / 4u] + 1e-6;
        for (std::size_t j = 0u; j < m; ++j) {
            if (toGrid[j] <= q25) {
                candIndices.push_back(j);
            }
        }
    }
    if (candIndices.empty()) {
        return false;
    }

    UnifiedIntentPoint nextIntent = incIntent;
    double nextTo = 0.0;
    const char *regime = "early_eubo";
    const char *intentReason = "early_eubo_explores_feasible_intent_space";

    if (wPairs.empty()) {
        // Shot 2 (0 comparisons yet): balanced 2-axis diagonal contrasting safe probe.
        const auto &u0 = post.inCoords[0];
        std::vector<std::size_t> band;
        for (std::size_t li = 0u; li < candIndices.size(); ++li) {
            const auto &cn = gridCache.norm[candIndices[li]];
            const double dist = std::hypot(cn[0] - u0[0], cn[1] - u0[1]);
            if (dist >= config.minShot2NormDist && dist <= config.maxShot2NormDist) {
                band.push_back(li);
            }
        }
        if (band.empty()) {
            for (std::size_t li = 0u; li < candIndices.size(); ++li) {
                const auto &cn = gridCache.norm[candIndices[li]];
                const double dist = std::hypot(cn[0] - u0[0], cn[1] - u0[1]);
                if (dist >= config.minShot2NormDist) {
                    band.push_back(li);
                }
            }
        }
        std::size_t pickGIdx = candIndices[0];
        if (!band.empty()) {
            // Prefer genuine 2-axis contrast (both ratio AND pressure separated >= 0.24) when timeout-safe
            // candidates exist, so starting in Coarse SOUP probes above the 4.2 bar Flow-Mode boundary.
            std::vector<std::size_t> diagBand;
            for (std::size_t li : band) {
                const auto &cn = gridCache.norm[candIndices[li]];
                if (std::min(std::fabs(cn[0] - u0[0]), std::fabs(cn[1] - u0[1])) >= 0.24) {
                    diagBand.push_back(li);
                }
            }
            const std::vector<std::size_t> &activeBand = diagBand.empty() ? band : diagBand;
            double bestSc = -std::numeric_limits<double>::infinity();
            for (std::size_t li : activeBand) {
                const std::size_t gi = candIndices[li];
                const auto &cn = gridCache.norm[gi];
                const double dr = std::fabs(cn[0] - u0[0]);
                const double dp = std::fabs(cn[1] - u0[1]);
                const double dist = std::hypot(dr, dp);
                const double mSoft = std::max(mGrid[gi], -0.45);
                const double sc = 0.45 * mSoft + 0.45 * std::min(dist, 0.65) + 0.50 * std::min(dr, dp);
                if (sc > bestSc) {
                    bestSc = sc;
                    pickGIdx = gi;
                }
            }
        } else {
            double bestDist = -1.0;
            for (std::size_t gi : candIndices) {
                const auto &cn = gridCache.norm[gi];
                const double dist = std::hypot(cn[0] - u0[0], cn[1] - u0[1]);
                if (dist > bestDist) {
                    bestDist = dist;
                    pickGIdx = gi;
                }
            }
        }
        nextIntent = makeGridIntentPoint(gridCache.phys[pickGIdx], config);
        nextTo = toGrid[pickGIdx];
        regime = "initial_contrast_probe";
        intentReason = "shot2_high_contrast_safe_intent_probe";
    } else {
        // >= 1 comparison: exact additive GP posterior over safe intent candidates at fixed cur_hw.
        const std::array<double, 2> curHwC = normHw(curPred.meanLogG0, curD);
        std::vector<double> kHwConst(n, 0.0);
        for (std::size_t k = 0u; k < n; ++k) {
            kHwConst[k] =
                rbf2(curHwC, post.hwCoords[k], config.hwLengthscaleLogG, config.hwLengthscaleDose, config.hwSignalVar);
        }

        const std::size_t cN = candIndices.size();
        std::vector<double> muC(cN, 0.0);
        std::vector<double> varC(cN, 1e-6);
        std::vector<double> covCInc(cN, 0.0);
        std::vector<double> kStar(n, 0.0);
        std::vector<double> kCross(n, 0.0);
        const double totalVar = config.hwSignalVar + config.intentSignalVar;

        for (std::size_t li = 0u; li < cN; ++li) {
            const std::size_t gi = candIndices[li];
            double dotA = 0.0;
            for (std::size_t k = 0u; k < n; ++k) {
                const double ks = kHwConst[k] + rbf2(gridCache.norm[gi], post.inCoords[k], config.intentLengthscaleRatio,
                                                     config.intentLengthscalePressure, config.intentSignalVar);
                kStar[k] = ks;
                dotA += ks * post.alpha[k];
            }
            muC[li] = mGrid[gi] + dotA;

            for (std::size_t j = 0u; j < n; ++j) {
                double s = 0.0;
                for (std::size_t k = 0u; k < n; ++k) {
                    s += kStar[k] * post.kInv[k * n + j];
                }
                kCross[j] = s;
            }
            double t1 = 0.0;
            double t2 = 0.0;
            double cInc = 0.0;
            for (std::size_t j = 0u; j < n; ++j) {
                t1 += kCross[j] * kStar[j];
                cInc += kCross[j] * post.postCov[j * n + incIdx];
                double pc = 0.0;
                for (std::size_t k = 0u; k < n; ++k) {
                    pc += post.postCov[j * n + k] * kCross[k];
                }
                t2 += kCross[j] * pc;
            }
            varC[li] = std::max(1e-6, totalVar - t1 + t2);
            covCInc[li] = cInc;
        }

        const auto &uIncNorm = post.inCoords[incIdx];
        const double muInc = post.fMap[incIdx];
        const double varInc = std::max(post.postCov[incIdx * n + incIdx], 1e-6);

        const bool inPostUnlock = memory.pendingPostUnlockIntentProbe || (memory.postUnlockEuboRemaining > 0);
        const bool inEarlyExplore = static_cast<int>(n) < config.euboExploreShots;

        if (inPostUnlock || inEarlyExplore) {
            regime = inPostUnlock ? "post_unlock_eubo" : "early_eubo";
            intentReason = inPostUnlock ? "post_unlock_eubo_samples_newly_feasible_corridor"
                                        : "early_eubo_explores_feasible_intent_space";

            // Build combined seen coordinates (realized + requested at current hardware setting).
            std::vector<std::array<double, 2>> seenCoords = post.inCoords;
            for (const auto &reqRp : memory.requestedIntentsAtCurHw) {
                seenCoords.push_back(normIntent(reqRp[0], reqRp[1]));
            }

            std::vector<std::size_t> activeLocal;
            activeLocal.reserve(cN);
            for (std::size_t li = 0u; li < cN; ++li) {
                const auto &cn = gridCache.norm[candIndices[li]];
                double minD = std::numeric_limits<double>::infinity();
                for (const auto &sc : seenCoords) {
                    minD = std::min(minD, std::hypot(cn[0] - sc[0], cn[1] - sc[1]));
                }
                if (minD >= 0.08) {
                    activeLocal.push_back(li);
                }
            }
            if (activeLocal.empty()) {
                for (std::size_t li = 0u; li < cN; ++li) {
                    activeLocal.push_back(li);
                }
            }

            // On the immediate shot after a G0-wall corridor unlock, focus EUBO on the newly unlocked
            // pressure side of `incIntent` so we actually taste the corridor we moved the grinder to unlock.
            if (memory.pendingPostUnlockIntentProbe && memory.pendingUnlockDirection != 0) {
                std::vector<std::size_t> dirLocal;
                std::vector<std::size_t> dirRatioLocal;
                dirLocal.reserve(activeLocal.size());
                dirRatioLocal.reserve(activeLocal.size());
                const bool wantFineUp = (memory.pendingUnlockDirection > 0);
                const double minKeepR = std::min(incIntent.targetRatio, 2.50) - 0.45;
                for (std::size_t li : activeLocal) {
                    const double candR = gridCache.phys[candIndices[li]][0];
                    const double candP = gridCache.phys[candIndices[li]][1];
                    const bool ok = wantFineUp ? (candP >= incIntent.maxPressureBar - 0.40)
                                               : (candP <= incIntent.maxPressureBar + 0.40);
                    if (ok) {
                        dirLocal.push_back(li);
                        if (!wantFineUp && candR >= minKeepR) {
                            dirRatioLocal.push_back(li);
                        }
                    }
                }
                if (!wantFineUp && !dirRatioLocal.empty()) {
                    activeLocal.swap(dirRatioLocal);
                } else if (!dirLocal.empty()) {
                    activeLocal.swap(dirLocal);
                }
            }

            double bestEubo = -std::numeric_limits<double>::infinity();
            std::size_t pickLi = activeLocal[0];
            for (std::size_t li : activeLocal) {
                const double varDiff = std::max(varC[li] + varInc - 2.0 * covCInc[li], 1e-6);
                const double sDiff = std::sqrt(varDiff);
                const double delta = muC[li] - muInc;
                const double z = delta / sDiff;
                const double eubo = muInc + delta * unified_detail::normCdf(z) + sDiff * unified_detail::normPdf(z);
                if (eubo > bestEubo) {
                    bestEubo = eubo;
                    pickLi = li;
                }
            }
            const std::size_t gi = candIndices[pickLi];
            nextIntent = makeGridIntentPoint(gridCache.phys[gi], config);
            nextTo = toGrid[gi];
        } else {
            // Late regime: Shrinking Trust-Region + Low-Beta UCB -> Incumbent Lock-In (ZERO novelty ban!).
            const int lateStep = std::max(0, static_cast<int>(n) - config.euboExploreShots);
            const double trRad = std::max(config.trMinRadius, config.trInitRadius * std::pow(config.trDecay, lateStep));
            std::vector<std::size_t> activeLocal;
            activeLocal.reserve(cN);
            for (std::size_t li = 0u; li < cN; ++li) {
                const auto &cn = gridCache.norm[candIndices[li]];
                if (std::hypot(cn[0] - uIncNorm[0], cn[1] - uIncNorm[1]) <= trRad) {
                    activeLocal.push_back(li);
                }
            }
            if (activeLocal.empty()) {
                for (std::size_t li = 0u; li < cN; ++li) {
                    activeLocal.push_back(li);
                }
            }

            const double beta = std::max(0.05, 0.35 * std::pow(0.65, lateStep));
            double bestUcb = -std::numeric_limits<double>::infinity();
            std::size_t pickLi = activeLocal[0];
            for (std::size_t li : activeLocal) {
                const double ucb = muC[li] + beta * std::sqrt(varC[li]);
                if (ucb > bestUcb) {
                    bestUcb = ucb;
                    pickLi = li;
                }
            }

            const std::size_t gi = candIndices[pickLi];
            const auto &pickNorm = gridCache.norm[gi];
            const double distPickInc = std::hypot(pickNorm[0] - uIncNorm[0], pickNorm[1] - uIncNorm[1]);

            double dummyY = 36.0;
            const BrewStylePrior spInc = styleForIntent(incIntent, curD, dummyY);
            const StyleHydSummary incSum = computeStyleHydSummary(spInc, curD, fv, config);
            const PriorEval incPe =
                evalUnifiedPriorSingle(curPred.meanLogG0, curPred.epistemicStd, curD, spInc, incSum, fv, config);
            const double lockMargin =
                0.06 + 0.02 * static_cast<double>(std::max(0, memory.shotsSinceIncumbentChange - config.exploitLockAfterNonImprove));
            const bool shouldLock =
                (incPe.timeoutProb <= config.maxAllowedTimeoutProb) &&
                (memory.shotsSinceIncumbentChange >= config.exploitLockAfterNonImprove || lateStep >= 3) &&
                (muC[pickLi] <= muInc + lockMargin || distPickInc <= 0.10);

            if (shouldLock) {
                nextIntent = incIntent;
                nextTo = incPe.timeoutProb;
                regime = "incumbent_lock_in";
                intentReason = "trust_region_converged_hold_winning_intent";
            } else {
                nextIntent = makeGridIntentPoint(gridCache.phys[gi], config);
                nextTo = toGrid[gi];
                regime = "trust_region_refine";
                intentReason = "trust_region_micro_refinement_around_incumbent";
            }
        }
    }

    double yHint = 36.0;
    const BrewStylePrior sp = styleForIntent(nextIntent, curD, yHint);
    outProposal.valid = true;
    outProposal.axis = UnifiedDecisionAxis::ProfileIntent;
    outProposal.mode = config.mode;
    outProposal.grindStep = curG;
    outProposal.grindDeltaSteps = 0.0;
    outProposal.doseG = curD;
    outProposal.doseDeltaG = 0.0;
    outProposal.intent = nextIntent;
    outProposal.stylePrior = sp;
    outProposal.targetYieldHintG = yHint;
    outProposal.yieldCorridorMinMult = minYMult;
    outProposal.yieldCorridorMaxMult = maxYMult;
    outProposal.predictedLogG0 = curPred.meanLogG0;
    outProposal.predictedLogG0Std = curPred.epistemicStd;
    outProposal.predictedTimeoutProb = nextTo;
    outProposal.expectedHwGain = hwGainReported;
    outProposal.switchingCost = effCHw;
    outProposal.triggeredCorridorUnlock = false;
    outProposal.acquisitionRegime = regime;
    outProposal.reason = intentReason;
    outProposal.safetyClamped = false;
    return true;
}

} // namespace EspressoRL
