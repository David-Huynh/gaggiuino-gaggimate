#include "StackelbergOuterOptimizer.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace EspressoRL {

namespace stack_detail {

constexpr double kStackSqrt2 = 1.4142135623730950488016887242097;
constexpr double kStackInvSqrt2Pi = 0.39894228040143267793994605993438;

inline double normCdf(double x) { return 0.5 * std::erfc(-x / kStackSqrt2); }

inline double normPdf(double x) { return std::exp(-0.5 * x * x) * kStackInvSqrt2Pi; }

inline double quantizeToGrid(double val, double lo, double hi, double res) {
    const double clipped = std::clamp(val, lo, hi);
    if (!std::isfinite(res) || res <= 0.0) {
        return clipped;
    }
    const double steps = std::floor(((clipped - lo) / res) + 0.5 + 1e-12);
    return std::clamp(lo + steps * res, lo, hi);
}

struct WeightedPair {
    std::size_t newIdx = 0u;
    std::size_t anchorIdx = 0u;
    PreferenceLabel label = PreferenceLabel::TIE;
    double weight = 1.0;
};

/// Cholesky decomposition `A = L * L^T` for an `n x n` SPD matrix stored row-major.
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

/// Solve `L * L^T * x = b` given lower-triangular Cholesky factor `L`.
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

/// Exact inverse of an SPD `n x n` matrix via Cholesky factor `L` (with progressive diagonal jitter fallback).
bool invertSpdMatrix(const std::vector<double> &A, std::size_t n, std::vector<double> &Ainv) {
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

/// Solve SPD linear system `A * x = b` via Cholesky with progressive jitter fallback.
bool solveSpdSystem(const std::vector<double> &A, std::size_t n, const std::vector<double> &b, std::vector<double> &x) {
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

double fallbackDarcyPriorUtility(double meanLogG0, double stdLogG0, double doseG, const BrewStylePrior &stylePrior) {
    const auto target = deriveProfileHydraulicTarget(stylePrior, doseG);
    const double tLg = target.isInformative ? target.logConductanceTarget : -0.30;
    const double sig = target.isInformative ? std::max(0.25, target.logConductanceSigma) : 0.65;
    const double err = meanLogG0 - tLg;
    const double err2 = err * err + stdLogG0 * stdLogG0;
    // Heavy-tailed Student-t fallback prior: strong monotonic gradient on choked/gushing Shot 1,
    // yet sublinearly bounded so local human preferences ALWAYS override a mismatched prior.
    return -0.55 * std::log1p(0.5 * err2 / (sig * sig));
}

bool fitLaplaceResidualPreferenceGP(const std::vector<std::array<double, 2>> &obsCoords,
                                    const std::vector<double> &priorMeans,
                                    const std::vector<WeightedPair> &weightedPairs, double lsLogG, double lsDose,
                                    double signalVar, double noiseSigma, double jndGamma, int maxIters,
                                    std::vector<double> &outAlpha, std::vector<double> &outMCov,
                                    bool &outCancelled, YieldCallback onYield, void *yieldCtx) {
    outCancelled = false;
    const std::size_t n = obsCoords.size();
    outAlpha.assign(n, 0.0);
    outMCov.assign(n * n, 0.0);
    if (n == 0u) {
        return false;
    }

    const double invLs0 = 1.0 / std::max(1e-6, lsLogG);
    const double invLs1 = 1.0 / std::max(1e-6, lsDose);
    std::vector<double> K(n * n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = 0u; j < n; ++j) {
            const double d0 = (obsCoords[i][0] - obsCoords[j][0]) * invLs0;
            const double d1 = (obsCoords[i][1] - obsCoords[j][1]) * invLs1;
            K[i * n + j] = signalVar * std::exp(-0.5 * (d0 * d0 + d1 * d1)) + ((i == j) ? 1e-5 : 0.0);
        }
    }

    std::vector<double> Kinv;
    if (!invertSpdMatrix(K, n, Kinv)) {
        return false;
    }

    if (weightedPairs.empty()) {
        return true;
    }

    std::vector<double> delta(n, 0.0);
    const double invSig = 1.0 / std::max(0.05, kStackSqrt2 * noiseSigma);
    const int iters = std::max(1, maxIters);

    std::vector<double> grad(n, 0.0);
    std::vector<double> H(n * n, 0.0);
    std::vector<double> Hreg(n * n, 0.0);
    std::vector<double> step(n, 0.0);

    for (int iter = 0; iter < iters; ++iter) {
        if (onYield != nullptr && !onYield(yieldCtx)) {
            outCancelled = true;
            return false;
        }

        // grad = -Kinv * delta; H = Kinv
        for (std::size_t i = 0u; i < n; ++i) {
            double acc = 0.0;
            for (std::size_t j = 0u; j < n; ++j) {
                const double kij = Kinv[i * n + j];
                acc += kij * delta[j];
                H[i * n + j] = kij;
            }
            grad[i] = -acc;
        }

        for (const auto &wp : weightedPairs) {
            if (wp.weight <= 1e-4 || wp.newIdx == wp.anchorIdx || wp.newIdx >= n || wp.anchorIdx >= n) {
                continue;
            }
            const double d = (priorMeans[wp.newIdx] + delta[wp.newIdx]) - (priorMeans[wp.anchorIdx] + delta[wp.anchorIdx]);
            double gD = 0.0;
            double hD = 0.0;
            if (wp.label == PreferenceLabel::NEW_BETTER) {
                const double z = (d - jndGamma) * invSig;
                const double cdf = std::clamp(normCdf(z), 1e-9, 1.0);
                const double pdf = normPdf(z);
                const double ratio = pdf / cdf;
                gD = wp.weight * invSig * ratio;
                hD = wp.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
            } else if (wp.label == PreferenceLabel::ANCHOR_BETTER) {
                const double z = (-d - jndGamma) * invSig;
                const double cdf = std::clamp(normCdf(z), 1e-9, 1.0);
                const double pdf = normPdf(z);
                const double ratio = pdf / cdf;
                gD = -wp.weight * invSig * ratio;
                hD = wp.weight * (invSig * invSig) * std::max(0.0, ratio * (ratio + z));
            } else {
                const double z1 = (jndGamma - d) * invSig;
                const double z2 = (-jndGamma - d) * invSig;
                const double p1 = normPdf(z1);
                const double p2 = normPdf(z2);
                const double prob = std::max(1e-9, normCdf(z1) - normCdf(z2));
                const double r = (p2 - p1) / prob;
                gD = wp.weight * invSig * r;
                const double num2 = (z1 * p1 - z2 * p2) / prob;
                hD = wp.weight * (invSig * invSig) * std::max(0.0, num2 + r * r);
            }

            grad[wp.newIdx] += gD;
            grad[wp.anchorIdx] -= gD;
            H[wp.newIdx * n + wp.newIdx] += hD;
            H[wp.anchorIdx * n + wp.anchorIdx] += hD;
            H[wp.newIdx * n + wp.anchorIdx] -= hD;
            H[wp.anchorIdx * n + wp.newIdx] -= hD;
        }

        Hreg = H;
        for (std::size_t i = 0u; i < n; ++i) {
            Hreg[i * n + i] += 1e-5;
        }
        if (!solveSpdSystem(Hreg, n, grad, step)) {
            return false;
        }

        double stepNorm2 = 0.0;
        for (std::size_t i = 0u; i < n; ++i) {
            stepNorm2 += step[i] * step[i];
        }
        const double stepNorm = std::sqrt(stepNorm2);
        if (!std::isfinite(stepNorm)) {
            return false;
        }
        const double scale = (stepNorm > 1.5) ? (1.5 / stepNorm) : 1.0;
        for (std::size_t i = 0u; i < n; ++i) {
            delta[i] += step[i] * scale;
        }
        if (stepNorm < 1e-5) {
            break;
        }
    }

    Hreg = H;
    for (std::size_t i = 0u; i < n; ++i) {
        Hreg[i * n + i] += 1e-5;
    }
    std::vector<double> Hinv;
    if (!invertSpdMatrix(Hreg, n, Hinv)) {
        return false;
    }

    // tmp = Kinv * Hinv
    std::vector<double> tmp(n * n, 0.0);
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = 0u; j < n; ++j) {
            double acc = 0.0;
            for (std::size_t k = 0u; k < n; ++k) {
                acc += Kinv[i * n + k] * Hinv[k * n + j];
            }
            tmp[i * n + j] = acc;
        }
    }

    // M_cov = Kinv - tmp * Kinv, then symmetrize
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = 0u; j < n; ++j) {
            double acc = 0.0;
            for (std::size_t k = 0u; k < n; ++k) {
                acc += tmp[i * n + k] * Kinv[k * n + j];
            }
            outMCov[i * n + j] = Kinv[i * n + j] - acc;
        }
    }
    for (std::size_t i = 0u; i < n; ++i) {
        for (std::size_t j = i + 1u; j < n; ++j) {
            const double sym = 0.5 * (outMCov[i * n + j] + outMCov[j * n + i]);
            outMCov[i * n + j] = sym;
            outMCov[j * n + i] = sym;
        }
    }

    // alpha = Kinv * delta
    for (std::size_t i = 0u; i < n; ++i) {
        double acc = 0.0;
        for (std::size_t j = 0u; j < n; ++j) {
            acc += Kinv[i * n + j] * delta[j];
        }
        outAlpha[i] = acc;
    }
    return true;
}

} // namespace stack_detail

using namespace stack_detail;

bool runStackelberg2dBoStep(const StackelbergShotPoint *points, std::size_t pointCount,
                            const ComparisonPair *comparisons, std::size_t comparisonCount, std::size_t anchorIndex,
                            const StackelbergStepConfig &config, const BrewStylePrior *stylePrior,
                            const FollowerValueSurface *followerValue, const GrinderHydraulicsPrior &grinderPrior,
                            const KalmanHydraulicsConfig &kalmanConfig, bool hasQueryTimestamp, double queryTimestampS,
                            StackelbergStepResult &outResult, YieldCallback onYield, void *yieldCtx) {
    outResult = StackelbergStepResult{};
    if (points == nullptr || pointCount < 1u || pointCount > STACKELBERG_MAX_POINTS || anchorIndex >= pointCount) {
        return false;
    }
    if (comparisonCount > 0u && comparisons == nullptr) {
        return false;
    }
    if (!std::isfinite(config.grindMin) || !std::isfinite(config.grindMax) || config.grindMax <= config.grindMin ||
        !std::isfinite(config.doseMinG) || !std::isfinite(config.doseMaxG) || config.doseMaxG <= config.doseMinG ||
        !std::isfinite(config.grindResolution) || config.grindResolution < 0.0 ||
        !std::isfinite(config.doseResolutionG) || config.doseResolutionG < 0.0 ||
        !std::isfinite(config.maxGrindStepUncalibrated) || config.maxGrindStepUncalibrated <= 0.0 ||
        !std::isfinite(config.maxGrindStepCalibrated) || config.maxGrindStepCalibrated <= 0.0 ||
        !std::isfinite(config.maxDoseStepG) || config.maxDoseStepG <= 0.0) {
        return false;
    }
    for (std::size_t i = 0u; i < pointCount; ++i) {
        if (!std::isfinite(points[i].grindStep) || !std::isfinite(points[i].doseG) || points[i].doseG <= 0.0 ||
            !std::isfinite(points[i].targetYieldG) || points[i].targetYieldG <= 0.0 ||
            !std::isfinite(points[i].timestampS)) {
            return false;
        }
    }

    if (onYield != nullptr && !onYield(yieldCtx)) {
        outResult.cancelled = true;
        return false;
    }

    const BrewStylePrior effStyle = (stylePrior != nullptr) ? *stylePrior : BrewStylePrior::openAdaptive();
    const bool usedFv = (followerValue != nullptr && followerValue->isLoaded());

    PuckHydraulicsKalmanFilter kf(config.higherIsCoarser, grinderPrior, kalmanConfig, true, points[0].grindStep);

    // 1. Assimilate chronological permeability observations into the Time-Aware Robust Kalman Filter.
    std::vector<bool> hasDiag(pointCount, false);
    std::vector<HydraulicsUpdateDiagnostics> diags(pointCount);
    std::size_t prepOutliers = 0u;
    double lastTs = points[0].timestampS;

    for (std::size_t i = 0u; i < pointCount; ++i) {
        lastTs = std::max(lastTs, points[i].timestampS);
        if (points[i].hasObservedLogG0 && std::isfinite(points[i].observedLogG0)) {
            HydraulicsObservation obs;
            obs.grindStep = points[i].grindStep;
            obs.doseG = points[i].doseG;
            obs.observedLogG0 = points[i].observedLogG0;
            obs.timestampS = points[i].timestampS;
            HydraulicsUpdateDiagnostics d;
            if (kf.update(obs, d)) {
                hasDiag[i] = true;
                diags[i] = d;
                if (d.isPrepOutlier) {
                    prepOutliers++;
                }
            }
        }
    }

    const double evalTs = (hasQueryTimestamp && std::isfinite(queryTimestampS)) ? queryTimestampS : lastTs;
    const auto &anchor = points[anchorIndex];
    const auto &lastPt = points[pointCount - 1u];

    // 2. Build physical coordinates & prior means for every observed shot.
    std::vector<std::array<double, 2>> obsCoords(pointCount);
    std::vector<double> obsPriors(pointCount, 0.0);
    for (std::size_t i = 0u; i < pointCount; ++i) {
        const double lgI =
            (points[i].hasObservedLogG0 && std::isfinite(points[i].observedLogG0))
                ? points[i].observedLogG0
                : kf.predict(points[i].grindStep, points[i].doseG, true, points[i].timestampS).meanLogG0;
        obsCoords[i] = {lgI / 0.45, (points[i].doseG - 18.0) / 2.0};
        if (usedFv) {
            FollowerValuePrediction pv;
            if (!followerValue->predict(lgI, points[i].doseG, effStyle, pv)) {
                return false;
            }
            obsPriors[i] = pv.expectedReward - config.timeoutPenalty * pv.timeoutProb;
        } else {
            obsPriors[i] = fallbackDarcyPriorUtility(lgI, 0.0, points[i].doseG, effStyle);
        }
    }

    // 3. Huber-downweight comparisons involving flagged puck-prep outliers.
    std::vector<WeightedPair> weightedPairs;
    weightedPairs.reserve(comparisonCount);
    for (std::size_t i = 0u; i < comparisonCount; ++i) {
        const auto &c = comparisons[i];
        if (c.newIdx >= pointCount || c.anchorIdx >= pointCount || c.newIdx == c.anchorIdx) {
            continue;
        }
        const double wN = hasDiag[c.newIdx] ? diags[c.newIdx].huberWeight : 1.0;
        const double wA = hasDiag[c.anchorIdx] ? diags[c.anchorIdx].huberWeight : 1.0;
        double pairW = std::min(wN, wA);
        if ((hasDiag[c.newIdx] && diags[c.newIdx].isPrepOutlier) ||
            (hasDiag[c.anchorIdx] && diags[c.anchorIdx].isPrepOutlier)) {
            pairW *= 0.25;
        }
        weightedPairs.push_back(WeightedPair{c.newIdx, c.anchorIdx, c.label, pairW});
    }

    std::vector<double> alpha;
    std::vector<double> MCov;
    bool cancelled = false;
    if (!fitLaplaceResidualPreferenceGP(obsCoords, obsPriors, weightedPairs, config.gpLengthscaleLogG,
                                        config.gpLengthscaleDose, config.gpSignalVar, config.gpNoiseSigma,
                                        config.gpJndGamma, config.laplaceMaxIters, alpha, MCov, cancelled, onYield,
                                        yieldCtx)) {
        outResult.cancelled = cancelled;
        return false;
    }

    // 4. Build safe 2D [grind, dose] candidate grid around anchor strictly within basket & step bounds.
    const double gStepCap = kf.slopeCalibrated() ? config.maxGrindStepCalibrated : config.maxGrindStepUncalibrated;
    double gLo = std::max(config.grindMin, anchor.grindStep - gStepCap);
    double gHi = std::min(config.grindMax, anchor.grindStep + gStepCap);
    if (gHi < gLo) {
        gLo = gHi = std::clamp(anchor.grindStep, config.grindMin, config.grindMax);
    }
    double dLo = std::max(config.doseMinG, anchor.doseG - config.maxDoseStepG);
    double dHi = std::min(config.doseMaxG, anchor.doseG + config.maxDoseStepG);
    if (dHi < dLo) {
        dLo = dHi = std::clamp(anchor.doseG, config.doseMinG, config.doseMaxG);
    }

    const std::size_t gCnt = std::max<std::size_t>(3u, config.gridGrindCount);
    const std::size_t dCnt = std::max<std::size_t>(3u, config.gridDoseCount);
    const double invLs0 = 1.0 / std::max(1e-6, config.gpLengthscaleLogG);
    const double invLs1 = 1.0 / std::max(1e-6, config.gpLengthscaleDose);
    const double beta =
        config.exploreBeta * std::max(0.25, 1.0 - 0.11 * static_cast<double>(pointCount > 1u ? (pointCount - 1u) : 0u));
    const double minProbe = std::max(0.5, config.grindResolution);
    const double sameGTol = std::max(0.5 * config.grindResolution, 1e-6);
    const double sameDTol = std::max(0.5 * config.doseResolutionG, 1e-6);

    bool haveBest = false;
    double bestAcq = -1e300;
    double bestG = anchor.grindStep;
    double bestD = anchor.doseG;
    double bestLg = PUCK_LOG_G0_DEFAULT;
    double bestLgStd = 0.0;
    double bestPriorM = 0.0;
    double bestResMean = 0.0;
    double bestResVar = config.gpSignalVar;
    double bestResStd = std::sqrt(config.gpSignalVar);
    double bestPostMean = 0.0;

    std::vector<double> kStar(pointCount, 0.0);
    std::size_t evalCount = 0u;

    for (std::size_t ig = 0u; ig < gCnt; ++ig) {
        const double gVal = gLo + (gHi - gLo) * (static_cast<double>(ig) / static_cast<double>(gCnt - 1u));
        for (std::size_t id = 0u; id < dCnt; ++id) {
            if (onYield != nullptr && ((evalCount & 63u) == 0u) && !onYield(yieldCtx)) {
                outResult.cancelled = true;
                return false;
            }
            evalCount++;

            const double dVal = dLo + (dHi - dLo) * (static_cast<double>(id) / static_cast<double>(dCnt - 1u));
            const auto pred = kf.predict(gVal, dVal, true, evalTs);

            double priorM = 0.0;
            if (usedFv) {
                FollowerValuePrediction pv;
                if (!followerValue->expectedValueUnderGaussianLogG0(pred.meanLogG0, pred.epistemicStd, dVal, effStyle,
                                                                    pv)) {
                    return false;
                }
                priorM = pv.expectedReward - config.timeoutPenalty * pv.timeoutProb;
            } else {
                priorM = fallbackDarcyPriorUtility(pred.meanLogG0, pred.epistemicStd, dVal, effStyle);
            }

            const double c0 = pred.meanLogG0 / 0.45;
            const double c1 = (dVal - 18.0) / 2.0;
            double resMean = 0.0;
            for (std::size_t j = 0u; j < pointCount; ++j) {
                const double d0 = (c0 - obsCoords[j][0]) * invLs0;
                const double d1 = (c1 - obsCoords[j][1]) * invLs1;
                const double k = config.gpSignalVar * std::exp(-0.5 * (d0 * d0 + d1 * d1));
                kStar[j] = k;
                resMean += k * alpha[j];
            }

            double quad = 0.0;
            for (std::size_t j = 0u; j < pointCount; ++j) {
                double mRow = 0.0;
                for (std::size_t k = 0u; k < pointCount; ++k) {
                    mRow += MCov[j * pointCount + k] * kStar[k];
                }
                quad += kStar[j] * mRow;
            }
            const double resVar = std::max(1e-6, config.gpSignalVar - quad);
            const double resStd = std::sqrt(resVar);
            const double postMean = priorM + resMean;
            double acq = postMean + beta * resStd;

            // Ensure Shot 1->2 moves enough to calibrate grinder slope beta_g cleanly.
            if (!kf.slopeCalibrated() && std::fabs(gVal - lastPt.grindStep) < minProbe) {
                acq -= 0.50;
            }
            // Mild anti-repeat nudge while still exploring (Shots 2..6).
            if (pointCount < 6u && std::fabs(gVal - anchor.grindStep) < sameGTol &&
                std::fabs(dVal - anchor.doseG) < sameDTol) {
                acq -= 0.18;
            }

            if (!haveBest || acq > bestAcq) {
                haveBest = true;
                bestAcq = acq;
                bestG = gVal;
                bestD = dVal;
                bestLg = pred.meanLogG0;
                bestLgStd = pred.epistemicStd;
                bestPriorM = priorM;
                bestResMean = resMean;
                bestResVar = resVar;
                bestResStd = resStd;
                bestPostMean = postMean;
            }
        }
    }

    if (!haveBest || !std::isfinite(bestG) || !std::isfinite(bestD)) {
        return false;
    }

    const double qGrind = quantizeToGrid(bestG, config.grindMin, config.grindMax, config.grindResolution);
    const double qDose = quantizeToGrid(bestD, config.doseMinG, config.doseMaxG, config.doseResolutionG);
    // 2D [grind, dose] strictly preserves anchor target yield!
    const double lockedYield = anchor.targetYieldG;

    // 3-outcome win/tie/loss probabilities for selected candidate vs. anchor.
    double ancResMean = 0.0;
    for (std::size_t j = 0u; j < pointCount; ++j) {
        const double d0 = (obsCoords[anchorIndex][0] - obsCoords[j][0]) * invLs0;
        const double d1 = (obsCoords[anchorIndex][1] - obsCoords[j][1]) * invLs1;
        ancResMean += (config.gpSignalVar * std::exp(-0.5 * (d0 * d0 + d1 * d1))) * alpha[j];
    }
    const double ancPostMean = obsPriors[anchorIndex] + ancResMean;
    const double diffMean = bestPostMean - ancPostMean;
    const double diffStd = std::sqrt(std::max(1e-6, bestResVar + 2.0 * config.gpNoiseSigma * config.gpNoiseSigma));
    const double pNew = normCdf((diffMean - config.gpJndGamma) / diffStd);
    const double pAnc = normCdf((-diffMean - config.gpJndGamma) / diffStd);
    const double pTie = std::max(0.0, 1.0 - pNew - pAnc);
    const double normS = std::max(1e-9, pNew + pTie + pAnc);

    outResult.valid = true;
    outResult.cancelled = false;
    outResult.nextGrindStep = qGrind;
    outResult.nextDoseG = qDose;
    outResult.nextTargetYieldG = lockedYield;
    outResult.grindDeltaFromAnchor = qGrind - anchor.grindStep;
    outResult.acquisitionValue = std::max(0.0, bestResStd);
    outResult.predictedLogG0 = bestLg;
    outResult.predictedLogG0Std = bestLgStd;
    outResult.priorMean = bestPriorM;
    outResult.residualMean = bestResMean;
    outResult.residualStd = bestResStd;
    outResult.usedFollowerValue = usedFv;
    outResult.slopeCalibrated = kf.slopeCalibrated();
    outResult.kalmanTheta0 = kf.theta0();
    outResult.kalmanBetaG = kf.betaG();
    outResult.kalmanBetaD = kf.betaD();
    outResult.prepOutlierCount = prepOutliers;
    outResult.outcomeProbabilities = {pNew / normS, pTie / normS, pAnc / normS};
    return true;
}

} // namespace EspressoRL
