#include "PuckHydraulicsKalman.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace EspressoRL {

namespace {

double computeMedian(std::vector<double> &vals) {
    if (vals.empty()) {
        return 0.0;
    }
    const std::size_t n = vals.size();
    const std::size_t mid = n / 2u;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    double hi = vals[mid];
    if ((n & 1u) != 0u) {
        return hi;
    }
    const double lo = *std::max_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5 * (lo + hi);
}

} // namespace

bool computeDarcyForchheimerLogG0(const RewardTrajectorySample *samples, std::size_t count, double &outLogG0) {
    outLogG0 = PUCK_LOG_G0_DEFAULT;
    if (samples == nullptr || count < 2u) {
        return false;
    }

    std::vector<double> scaleG;
    std::vector<double> pumpG;
    scaleG.reserve(count);
    pumpG.reserve(count);

    double waterPumpedEst = 0.0;
    double prevElapsed = 0.0;
    bool havePrev = false;

    for (std::size_t i = 0; i < count; ++i) {
        const auto &s = samples[i];
        const double p = static_cast<double>(s.pressureBar);
        const double qb = static_cast<double>(s.beverageFlowGS);
        const double w = static_cast<double>(s.weightG);
        const double qp = static_cast<double>(s.pumpFlowMlS);
        const double el = static_cast<double>(s.elapsedS);

        if (havePrev && std::isfinite(el) && el > prevElapsed && std::isfinite(qp) && qp > 0.0 && s.valveOpen) {
            waterPumpedEst += qp * std::min(2.0, el - prevElapsed);
        }
        if (std::isfinite(el)) {
            prevElapsed = el;
            havePrev = true;
        }

        if (!s.valveOpen || !std::isfinite(p) || p <= 0.0) {
            continue;
        }
        const double phi = p / std::sqrt(p + 1.0);
        if (!std::isfinite(phi) || phi <= 1e-6) {
            continue;
        }
        if (std::isfinite(qb) && qb >= 0.15 && p >= 0.20 && std::isfinite(w) && w >= 1.0) {
            const double g = qb / phi;
            if (std::isfinite(g) && g > 1e-6) {
                scaleG.push_back(g);
            }
        }
        if (std::isfinite(qp) && qp >= 0.15 && p >= 0.30 && waterPumpedEst >= 20.0) {
            const double g = qp / phi;
            if (std::isfinite(g) && g > 1e-6) {
                pumpG.push_back(g);
            }
        }
    }

    if (scaleG.size() >= 2u) {
        const double gMed = computeMedian(scaleG);
        if (std::isfinite(gMed) && gMed > 1e-6) {
            outLogG0 = std::clamp(std::log(gMed), PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
            return true;
        }
    }
    if (pumpG.size() >= 2u) {
        const double gMed = computeMedian(pumpG);
        if (std::isfinite(gMed) && gMed > 1e-6) {
            outLogG0 = std::clamp(std::log(gMed) - PUMP_TO_BEV_LOG_OFFSET, PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
            return true;
        }
    }
    return false;
}

GrinderHydraulicsPrior GrinderHydraulicsPrior::fromMicronsPerStep(double micronsPerStep) {
    GrinderHydraulicsPrior prior{};
    if (!std::isfinite(micronsPerStep) || micronsPerStep <= 0.0) {
        return prior;
    }
    prior.betaGMean = std::clamp(KALMAN_DEFAULT_SLOPE_PER_UM * micronsPerStep, prior.betaGMin, prior.betaGMax);
    prior.betaGStd = std::clamp(std::max(0.04, 0.50 * prior.betaGMean), 0.02, 1.0);
    return prior;
}

PuckHydraulicsKalmanFilter::PuckHydraulicsKalmanFilter(bool higherIsCoarser,
                                                       const GrinderHydraulicsPrior &grinderPrior,
                                                       const KalmanHydraulicsConfig &config, bool hasRefGrind,
                                                       double referenceGrindStep)
    : higherIsCoarser_(higherIsCoarser), grinderPrior_(grinderPrior), config_(config) {
    grinderPrior_.betaGMean = std::clamp(grinderPrior_.betaGMean, grinderPrior_.betaGMin, grinderPrior_.betaGMax);
    grinderPrior_.betaGStd = std::max(1e-3, grinderPrior_.betaGStd);
    grinderPrior_.betaDMean = std::clamp(grinderPrior_.betaDMean, grinderPrior_.betaDMin, grinderPrior_.betaDMax);
    grinderPrior_.betaDStd = std::max(1e-3, grinderPrior_.betaDStd);

    if (hasRefGrind && std::isfinite(referenceGrindStep)) {
        hasRefCoarseness_ = true;
        refCoarseness_ = coarseness(referenceGrindStep);
    }

    x_ = {config_.theta0PriorMean, grinderPrior_.betaGMean, grinderPrior_.betaDMean};
    P_ = {{{config_.theta0PriorStd * config_.theta0PriorStd, 0.0, 0.0},
           {0.0, grinderPrior_.betaGStd * grinderPrior_.betaGStd, 0.0},
           {0.0, 0.0, grinderPrior_.betaDStd * grinderPrior_.betaDStd}}};
}

std::array<double, 3> PuckHydraulicsKalmanFilter::designVector(double grindStep, double doseG) const {
    const double c = coarseness(grindStep);
    const double cRef = hasRefCoarseness_ ? refCoarseness_ : c;
    const double dRel = doseG - config_.referenceDoseG;
    return {1.0, c - cRef, -dRel};
}

void PuckHydraulicsKalmanFilter::propagateCov(bool hasTimestamp, double timestampS,
                                              std::array<std::array<double, 3>, 3> &outP, double &outDtDays) const {
    outP = P_;
    outDtDays = 0.0;
    if (hasTimestamp && hasLastTimestamp_ && std::isfinite(timestampS)) {
        const double dtS = timestampS - lastTimestampS_;
        if (std::isfinite(dtS) && dtS > 0.0) {
            outDtDays = std::min(config_.maxDtDays, dtS / 86400.0);
            outP[0][0] += config_.driftVarPerDay * outDtDays;
        }
    }
}

HydraulicsPrediction PuckHydraulicsKalmanFilter::predict(double grindStep, double doseG, bool hasTimestamp,
                                                         double timestampS) const {
    HydraulicsPrediction out{};
    if (!std::isfinite(grindStep) || !std::isfinite(doseG)) {
        return out;
    }
    const auto h = designVector(grindStep, doseG);
    std::array<std::array<double, 3>, 3> Ppred{};
    double dtDays = 0.0;
    propagateCov(hasTimestamp, timestampS, Ppred, dtDays);

    double mean = 0.0;
    for (std::size_t i = 0; i < 3u; ++i) {
        mean += h[i] * x_[i];
    }
    double epiVar = 0.0;
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = 0; j < 3u; ++j) {
            epiVar += h[i] * Ppred[i][j] * h[j];
        }
    }
    epiVar = std::max(1e-9, epiVar);
    const double obsVar = config_.obsNoiseStd * config_.obsNoiseStd;
    out.meanLogG0 = std::clamp(mean, PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
    out.epistemicStd = std::sqrt(epiVar);
    out.totalStd = std::sqrt(epiVar + obsVar);
    return out;
}

bool PuckHydraulicsKalmanFilter::update(const HydraulicsObservation &obs, HydraulicsUpdateDiagnostics &outDiag) {
    outDiag = HydraulicsUpdateDiagnostics{};
    if (!std::isfinite(obs.grindStep) || !std::isfinite(obs.doseG) || obs.doseG <= 0.0 || obs.doseG > 40.0 ||
        !std::isfinite(obs.observedLogG0) || obs.observedLogG0 < PUCK_LOG_G0_MIN - 0.5 ||
        obs.observedLogG0 > PUCK_LOG_G0_MAX + 0.5 || !std::isfinite(obs.timestampS)) {
        return false;
    }

    if (!hasRefCoarseness_) {
        hasRefCoarseness_ = true;
        refCoarseness_ = coarseness(obs.grindStep);
    }

    std::array<std::array<double, 3>, 3> Ppred{};
    double dtDays = 0.0;
    propagateCov(true, obs.timestampS, Ppred, dtDays);
    const auto h = designVector(obs.grindStep, obs.doseG);

    double yPred = 0.0;
    for (std::size_t i = 0; i < 3u; ++i) {
        yPred += h[i] * x_[i];
    }
    const double innovation = obs.observedLogG0 - yPred;
    const double rStd = (std::isfinite(obs.obsNoiseStd) && obs.obsNoiseStd > 0.0) ? obs.obsNoiseStd : config_.obsNoiseStd;
    const double rVar = rStd * rStd;

    auto quadForm = [](const std::array<double, 3> &v, const std::array<std::array<double, 3>, 3> &M) {
        double acc = 0.0;
        for (std::size_t i = 0; i < 3u; ++i) {
            for (std::size_t j = 0; j < 3u; ++j) {
                acc += v[i] * M[i][j] * v[j];
            }
        }
        return acc;
    };

    double sVar = std::max(1e-9, quadForm(h, Ppred) + rVar);
    double sStd = std::sqrt(sVar);
    double zScore = innovation / sStd;
    const double absZ = std::fabs(zScore);

    bool isOutlier = false;
    double huberWeight = 1.0;
    if (observationCount_ > 0u && absZ > config_.huberZThreshold) {
        const int sign = (innovation > 0.0) ? 1 : -1;
        if (lastOutlierSign_ == sign && absZ >= config_.consecutiveShiftConfirmZ) {
            Ppred[0][0] += std::max(0.35, innovation * innovation);
            sVar = std::max(1e-9, quadForm(h, Ppred) + rVar);
            sStd = std::sqrt(sVar);
            zScore = innovation / sStd;
            huberWeight = 1.0;
            isOutlier = false;
            lastOutlierSign_ = 0;
        } else {
            isOutlier = true;
            huberWeight = config_.huberZThreshold / absZ;
            lastOutlierSign_ = sign;
        }
    } else {
        lastOutlierSign_ = 0;
    }

    const double rEff = rVar / std::max(1e-4, huberWeight * huberWeight);
    const double sEff = std::max(1e-9, quadForm(h, Ppred) + rEff);

    std::array<double, 3> kGain{};
    for (std::size_t i = 0; i < 3u; ++i) {
        double ph = 0.0;
        for (std::size_t j = 0; j < 3u; ++j) {
            ph += Ppred[i][j] * h[j];
        }
        kGain[i] = ph / sEff;
    }

    std::array<double, 3> xPost{};
    for (std::size_t i = 0; i < 3u; ++i) {
        xPost[i] = x_[i] + kGain[i] * innovation;
    }

    // Joseph-form covariance update: P_post = (I - K h^T) P_pred (I - K h^T)^T + r_eff * K K^T.
    std::array<std::array<double, 3>, 3> ikh{};
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = 0; j < 3u; ++j) {
            ikh[i][j] = ((i == j) ? 1.0 : 0.0) - kGain[i] * h[j];
        }
    }
    std::array<std::array<double, 3>, 3> tmp{};
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = 0; j < 3u; ++j) {
            double s = 0.0;
            for (std::size_t m = 0; m < 3u; ++m) {
                s += ikh[i][m] * Ppred[m][j];
            }
            tmp[i][j] = s;
        }
    }
    std::array<std::array<double, 3>, 3> Ppost{};
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = 0; j < 3u; ++j) {
            double s = rEff * kGain[i] * kGain[j];
            for (std::size_t m = 0; m < 3u; ++m) {
                s += tmp[i][m] * ikh[j][m];
            }
            Ppost[i][j] = s;
        }
    }
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = i + 1u; j < 3u; ++j) {
            const double sym = 0.5 * (Ppost[i][j] + Ppost[j][i]);
            Ppost[i][j] = sym;
            Ppost[j][i] = sym;
        }
    }

    xPost[0] = std::clamp(xPost[0], PUCK_LOG_G0_MIN - 1.0, PUCK_LOG_G0_MAX + 1.0);
    xPost[1] = std::clamp(xPost[1], grinderPrior_.betaGMin, grinderPrior_.betaGMax);
    xPost[2] = std::clamp(xPost[2], grinderPrior_.betaDMin, grinderPrior_.betaDMax);
    Ppost[0][0] = std::max(Ppost[0][0], 1e-4);
    Ppost[1][1] = std::max(Ppost[1][1], 1e-6);
    Ppost[2][2] = std::max(Ppost[2][2], 1e-6);

    x_ = xPost;
    P_ = Ppost;
    if (!hasLastTimestamp_ || obs.timestampS > lastTimestampS_) {
        hasLastTimestamp_ = true;
        lastTimestampS_ = obs.timestampS;
    }
    observationCount_++;
    distinctGrinds_.insert(static_cast<long long>(std::llround(obs.grindStep * 1000.0)));

    outDiag.predictedLogG0 = yPred;
    outDiag.observedLogG0 = obs.observedLogG0;
    outDiag.innovation = innovation;
    outDiag.innovationStd = sStd;
    outDiag.zScore = zScore;
    outDiag.huberWeight = huberWeight;
    outDiag.isPrepOutlier = isOutlier;
    outDiag.dtDays = dtDays;
    outDiag.posteriorTheta0 = x_[0];
    outDiag.posteriorBetaG = x_[1];
    outDiag.posteriorBetaD = x_[2];
    return true;
}

double PuckHydraulicsKalmanFilter::solveGrindForTargetLogG0(double targetLogG0, double doseG, double anchorGrindStep,
                                                            double minGrindStep, double maxGrindStep,
                                                            double maxStepChange) const {
    if (!std::isfinite(targetLogG0) || !std::isfinite(doseG) || !std::isfinite(anchorGrindStep) ||
        !std::isfinite(minGrindStep) || !std::isfinite(maxGrindStep) || maxGrindStep < minGrindStep) {
        return anchorGrindStep;
    }
    const double dRel = doseG - config_.referenceDoseG;
    const double cRef = hasRefCoarseness_ ? refCoarseness_ : coarseness(anchorGrindStep);
    const double slope = std::max(grinderPrior_.betaGMin, x_[1]);
    const double cTarget = cRef + (targetLogG0 - x_[0] + x_[2] * dRel) / slope;
    double gTarget = grindFromCoarseness(cTarget);
    if (std::isfinite(maxStepChange) && maxStepChange >= 0.0) {
        gTarget = std::clamp(gTarget, anchorGrindStep - maxStepChange, anchorGrindStep + maxStepChange);
    }
    return std::clamp(gTarget, minGrindStep, maxGrindStep);
}

GrinderHydraulicsPrior PuckHydraulicsKalmanFilter::exportGrinderPrior(double minStdFloor) const {
    GrinderHydraulicsPrior out = grinderPrior_;
    out.betaGMean = x_[1];
    out.betaGStd = std::max(minStdFloor, std::sqrt(std::max(1e-9, P_[1][1])));
    out.betaDMean = x_[2];
    out.betaDStd = std::max(0.01, std::sqrt(std::max(1e-9, P_[2][2])));
    return out;
}

} // namespace EspressoRL
