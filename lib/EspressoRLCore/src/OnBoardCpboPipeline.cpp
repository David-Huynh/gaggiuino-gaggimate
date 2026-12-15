#include "OnBoardCpboPipeline.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <vector>

namespace EspressoRL {

namespace {

bool isValidDomain(const CpboRecipeDomain &d) {
    return std::isfinite(d.grindRadiusSteps) && d.grindRadiusSteps > 0.0 && std::isfinite(d.doseMinG) &&
           std::isfinite(d.doseMaxG) && d.doseMinG > 0.0 && d.doseMaxG > d.doseMinG &&
           std::isfinite(d.targetOutputMinG) && std::isfinite(d.targetOutputMaxG) && d.targetOutputMinG > 0.0 &&
           d.targetOutputMaxG > d.targetOutputMinG && std::isfinite(d.grindResolutionSteps) &&
           d.grindResolutionSteps >= 0.0 && std::isfinite(d.doseResolutionG) && d.doseResolutionG >= 0.0 &&
           std::isfinite(d.yieldResolutionG) && d.yieldResolutionG >= 0.0;
}

double normFinenessToRelGrind(double finenessNorm, double grindRadiusSteps, bool higherIsCoarser) {
    const double u = std::clamp(finenessNorm, 0.0, 1.0);
    const double physNorm = higherIsCoarser ? (1.0 - u) : u;
    return -grindRadiusSteps + physNorm * (2.0 * grindRadiusSteps);
}

double relGrindToNormFineness(double relativeGrindSteps, double grindRadiusSteps, bool higherIsCoarser) {
    const double physNorm = std::clamp((relativeGrindSteps + grindRadiusSteps) / (2.0 * grindRadiusSteps), 0.0, 1.0);
    return higherIsCoarser ? (1.0 - physNorm) : physNorm;
}

bool extractPointLogG0(const CpboObservedPoint &pt, double &outLogG0) {
    if (pt.hasObservedLogG0 && std::isfinite(pt.observedLogG0) && pt.observedLogG0 >= PUCK_LOG_G0_MIN - 0.5 &&
        pt.observedLogG0 <= PUCK_LOG_G0_MAX + 0.5) {
        outLogG0 = std::clamp(pt.observedLogG0, PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
        return true;
    }
    if (pt.hasObservedConductance && std::isfinite(pt.observedConductance) && pt.observedConductance > 0.02 &&
        pt.observedConductance <= 14.0) {
        outLogG0 = std::clamp(std::log(pt.observedConductance), PUCK_LOG_G0_MIN, PUCK_LOG_G0_MAX);
        return true;
    }
    outLogG0 = PUCK_LOG_G0_DEFAULT;
    return false;
}

GrinderHydraulicsPrior buildGrinderPrior(const HydraulicPriorConfig &hp) {
    GrinderHydraulicsPrior prior{};
    if (std::isfinite(hp.minGrinderSlope) && hp.minGrinderSlope > 0.0) {
        prior.betaGMin = hp.minGrinderSlope;
    }
    if (std::isfinite(hp.maxGrinderSlope) && hp.maxGrinderSlope > prior.betaGMin) {
        prior.betaGMax = hp.maxGrinderSlope;
    }
    if (std::isfinite(hp.defaultGrinderSlope) && hp.defaultGrinderSlope > 0.0) {
        prior.betaGMean = std::clamp(hp.defaultGrinderSlope, prior.betaGMin, prior.betaGMax);
    }
    if (std::isfinite(hp.priorSlopeStd) && hp.priorSlopeStd > 1e-4) {
        prior.betaGStd = hp.priorSlopeStd;
    }
    if (std::isfinite(hp.doseConductanceSlope) && hp.doseConductanceSlope > 0.0) {
        prior.betaDMean = std::clamp(hp.doseConductanceSlope, prior.betaDMin, prior.betaDMax);
    }
    return prior;
}

KalmanHydraulicsConfig buildKalmanConfig(const HydraulicPriorConfig &hp) {
    KalmanHydraulicsConfig cfg{};
    if (std::isfinite(hp.observationNoiseStd) && hp.observationNoiseStd > 0.02 && hp.observationNoiseStd <= 1.0) {
        cfg.obsNoiseStd = hp.observationNoiseStd;
    }
    cfg.referenceDoseG = 18.0;
    return cfg;
}

} // namespace

CpboRecipeDomain CpboRecipeDomain::forBasket(double basketSizeG, double doseMarginG, double grindRadius) {
    const double basket = std::clamp(std::isfinite(basketSizeG) ? basketSizeG : 18.0, 6.0, 30.0);
    const double margin = std::clamp(std::isfinite(doseMarginG) ? doseMarginG : 2.0, 0.2, 5.0);
    CpboRecipeDomain d;
    d.grindRadiusSteps = std::clamp(std::isfinite(grindRadius) ? grindRadius : 25.0, 2.0, 50.0);
    d.doseMinG = std::max(6.0, std::round((basket - margin) * 100.0) / 100.0);
    d.doseMaxG = std::min(30.0, std::round((basket + margin) * 100.0) / 100.0);
    d.targetOutputMinG = 15.0;
    d.targetOutputMaxG = 95.0;
    return d;
}

float selectBeverageFlowGS(float measuredFlowGS, float rawFlowGS, float minMeasuredFlow) {
    if (std::isfinite(measuredFlowGS) && measuredFlowGS > minMeasuredFlow) {
        return measuredFlowGS;
    }
    return std::isfinite(rawFlowGS) ? rawFlowGS : 0.0f;
}

float canonicalFinerGrindSteps(float relativeSteps, bool higherIsCoarser) {
    if (!std::isfinite(relativeSteps)) {
        return 0.0f;
    }
    return higherIsCoarser ? -relativeSteps : relativeSteps;
}

double quantizeStep(double val, double minVal, double maxVal, double resolution) {
    if (!std::isfinite(val) || !std::isfinite(minVal) || !std::isfinite(maxVal) || maxVal < minVal) {
        return std::isfinite(minVal) ? minVal : 0.0;
    }
    const double clipped = std::clamp(val, minVal, maxVal);
    if (!std::isfinite(resolution) || resolution <= 0.0) {
        return clipped;
    }
    const double steps = std::floor(((clipped - minVal) / resolution) + 0.5 + 1e-12);
    return std::clamp(minVal + steps * resolution, minVal, maxVal);
}

std::string makeDeterministicRunId(const std::string &contextKey) {
    if (contextKey.empty()) {
        return "";
    }
    std::uint64_t hash = 14695981039346656037ULL;
    for (unsigned char ch : contextKey) {
        hash ^= static_cast<std::uint64_t>(ch);
        hash *= 1099511628211ULL;
    }
    char buf[36];
    std::snprintf(buf, sizeof(buf), "obrun_%016llx", static_cast<unsigned long long>(hash));
    return std::string(buf);
}

bool buildCpboObservedPoint(OnBoardOpt::ControlMode, const CpboRecipeDomain &domain, double relativeGrindSteps,
                            bool higherIsCoarser, double doseG, double targetYieldG, double beverageOutG,
                            CpboObservedPoint &outPoint) {
    if (!isValidDomain(domain) || !std::isfinite(relativeGrindSteps) || !std::isfinite(doseG) || doseG <= 0.0 ||
        !std::isfinite(targetYieldG) || targetYieldG <= 0.0 || !std::isfinite(beverageOutG) || beverageOutG < 0.0) {
        return false;
    }

    const double fineness = relGrindToNormFineness(relativeGrindSteps, domain.grindRadiusSteps, higherIsCoarser);
    const double doseNorm = std::clamp((doseG - domain.doseMinG) / (domain.doseMaxG - domain.doseMinG), 0.0, 1.0);
    const double yieldNorm =
        std::clamp((targetYieldG - domain.targetOutputMinG) / (domain.targetOutputMaxG - domain.targetOutputMinG), 0.0,
                   1.0);

    outPoint = CpboObservedPoint{};
    outPoint.grindSteps = relativeGrindSteps;
    outPoint.doseG = doseG;
    outPoint.targetYieldG = targetYieldG;
    outPoint.beverageOutG = beverageOutG;
    outPoint.normX = {fineness, doseNorm, yieldNorm};
    return true;
}

bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield, void *yieldCtx) {
    out = CpboStepResult{};
    if (!isValidDomain(in.domain) || in.points == nullptr || in.pointCount < 2u ||
        in.pointCount > STACKELBERG_MAX_POINTS || in.comparisons == nullptr || in.comparisonCount == 0u ||
        in.anchorIndex >= in.pointCount) {
        return false;
    }

    constexpr std::size_t rawDim = 3u;
    std::set<long long> distinctGrinds;
    std::vector<StackelbergShotPoint> stackPoints;
    stackPoints.reserve(in.pointCount);
    bool anyObsLogG0 = false;

    for (std::size_t i = 0u; i < in.pointCount; ++i) {
        const auto &pt = in.points[i];
        if (!std::isfinite(pt.grindSteps) || !std::isfinite(pt.doseG) || pt.doseG <= 0.0 ||
            !std::isfinite(pt.targetYieldG) || pt.targetYieldG <= 0.0) {
            return false;
        }
        for (std::size_t d = 0u; d < rawDim; ++d) {
            if (!std::isfinite(pt.normX[d])) {
                return false;
            }
        }
        distinctGrinds.insert(static_cast<long long>(std::llround(pt.grindSteps * 1000.0)));

        StackelbergShotPoint sp;
        sp.grindStep = pt.grindSteps;
        sp.doseG = pt.doseG;
        sp.targetYieldG = pt.targetYieldG;
        sp.timestampS = std::isfinite(pt.timestampS) ? pt.timestampS : 0.0;
        sp.hasObservedLogG0 = extractPointLogG0(pt, sp.observedLogG0);
        if (sp.hasObservedLogG0) {
            anyObsLogG0 = true;
        }
        stackPoints.push_back(sp);
    }

    for (std::size_t i = 0u; i < in.comparisonCount; ++i) {
        if (in.comparisons[i].newIdx >= in.pointCount || in.comparisons[i].anchorIdx >= in.pointCount ||
            in.comparisons[i].newIdx == in.comparisons[i].anchorIdx) {
            return false;
        }
    }

    // 1. Intersect Level-1 trust-region bounds with safe per-shot physical step caps (strictly 2D [grind, dose]).
    const auto &anchorPt = in.points[in.anchorIndex];
    const double grindSpan = 2.0 * in.domain.grindRadiusSteps;
    const double doseSpan = in.domain.doseMaxG - in.domain.doseMinG;

    std::vector<double> lo(rawDim, 0.0), hi(rawDim, 1.0);
    if (!in.trustRegion.locallyConverged && in.trustRegion.center.size() == rawDim) {
        const std::vector<double> unitLs{1.0, 1.0, 1.0};
        computeLevel1TrustRegionBounds(in.trustRegion, unitLs, in.trustRegionConfig, lo, hi);
    }
    std::vector<double> anchorNorm{
        relGrindToNormFineness(anchorPt.grindSteps, in.domain.grindRadiusSteps, in.higherIsCoarser),
        std::clamp((anchorPt.doseG - in.domain.doseMinG) / doseSpan, 0.0, 1.0),
        std::clamp(anchorPt.normX[2], 0.0, 1.0),
    };
    applyPerShotStepCap(lo, hi, anchorNorm, grindSpan, doseSpan, in.stepCapConfig, distinctGrinds.size() >= 2u);

    const double gA = normFinenessToRelGrind(lo[0], in.domain.grindRadiusSteps, in.higherIsCoarser);
    const double gB = normFinenessToRelGrind(hi[0], in.domain.grindRadiusSteps, in.higherIsCoarser);
    double trGLo = std::max(-in.domain.grindRadiusSteps, std::min(gA, gB));
    double trGHi = std::min(in.domain.grindRadiusSteps, std::max(gA, gB));
    if (trGHi - trGLo < 1e-6) {
        trGLo = -in.domain.grindRadiusSteps;
        trGHi = in.domain.grindRadiusSteps;
    }
    double trDLo = std::max(in.domain.doseMinG, in.domain.doseMinG + lo[1] * doseSpan);
    double trDHi = std::min(in.domain.doseMaxG, in.domain.doseMinG + hi[1] * doseSpan);
    if (trDHi - trDLo < 1e-6) {
        trDLo = in.domain.doseMinG;
        trDHi = in.domain.doseMaxG;
    }

    const double maxBlindStep = in.stepCapConfig.enabled
                                    ? std::clamp(in.stepCapConfig.maxGrindStepPerShot, 0.5, grindSpan)
                                    : grindSpan;
    const double maxCalStep =
        in.stepCapConfig.enabled
            ? std::clamp(maxBlindStep * std::max(1.0, in.stepCapConfig.calibratedStepExpansionMult), maxBlindStep,
                         grindSpan)
            : grindSpan;
    const double maxDoseStep = in.stepCapConfig.enabled
                                   ? std::clamp(in.stepCapConfig.maxDoseStepPerShotG, 0.1, doseSpan)
                                   : doseSpan;

    StackelbergStepConfig cfg;
    cfg.grindMin = trGLo;
    cfg.grindMax = trGHi;
    cfg.grindResolution = in.domain.grindResolutionSteps;
    cfg.doseMinG = trDLo;
    cfg.doseMaxG = trDHi;
    cfg.doseResolutionG = in.domain.doseResolutionG;
    cfg.higherIsCoarser = in.higherIsCoarser;
    cfg.maxGrindStepUncalibrated = maxBlindStep;
    cfg.maxGrindStepCalibrated = maxCalStep;
    cfg.maxDoseStepG = maxDoseStep;
    cfg.gpNoiseSigma = std::max(0.08, in.gpNoiseSigma);
    cfg.gpJndGamma = std::clamp(in.gpJndGamma, 0.02, 0.25);

    const BrewStylePrior *effStyle = (in.hydraulicPriorConfig.enabled) ? in.stylePrior : nullptr;
    const GrinderHydraulicsPrior gPrior = buildGrinderPrior(in.hydraulicPriorConfig);
    const KalmanHydraulicsConfig kCfg = buildKalmanConfig(in.hydraulicPriorConfig);

    StackelbergStepResult res;
    if (!runStackelberg2dBoStep(stackPoints.data(), stackPoints.size(), in.comparisons, in.comparisonCount,
                                in.anchorIndex, cfg, effStyle, in.followerValue, gPrior, kCfg, in.hasQueryTimestamp,
                                in.queryTimestampS, res, onYield, yieldCtx) ||
        res.cancelled || !res.valid) {
        out.cancelled = res.cancelled;
        return false;
    }

    out.valid = true;
    out.cancelled = false;
    out.usedFollowerValue = res.usedFollowerValue;
    out.usedHydraulicPrior =
        res.usedFollowerValue || (effStyle != nullptr && anyObsLogG0 &&
                                  deriveProfileHydraulicTarget(*effStyle, anchorPt.doseG).isInformative);
    out.prepOutlierCount = res.prepOutlierCount;
    out.kalmanTheta0 = res.kalmanTheta0;
    out.kalmanBetaG = res.kalmanBetaG;
    out.nextGrindRel = quantizeStep(res.nextGrindStep, -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps,
                                    in.domain.grindResolutionSteps);
    out.nextDoseG = quantizeStep(res.nextDoseG, in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
    // 2D [grind, dose] strictly locks yield to anchor!
    out.nextYieldG = anchorPt.targetYieldG;
    out.nextGrindDeltaFromAnchor = out.nextGrindRel - anchorPt.grindSteps;
    out.confidence = std::clamp(res.outcomeProbabilities[0], 0.0, 1.0);
    out.acquisitionValue = res.acquisitionValue;
    return true;
}

bool proposeInitialCpboExploration(const InitialCpboExplorationInput &in, InitialCpboExplorationResult &out) {
    out = InitialCpboExplorationResult{};
    if (!isValidDomain(in.domain) || !std::isfinite(in.baselinePoint.grindSteps) ||
        !std::isfinite(in.baselinePoint.doseG) || in.baselinePoint.doseG <= 0.0 ||
        !std::isfinite(in.baselinePoint.targetYieldG) || in.baselinePoint.targetYieldG <= 0.0) {
        return false;
    }

    const double baseGrind = quantizeStep(in.baselinePoint.grindSteps, -in.domain.grindRadiusSteps,
                                          in.domain.grindRadiusSteps, in.domain.grindResolutionSteps);
    const double baseDose =
        quantizeStep(in.baselinePoint.doseG, in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
    // 2D [grind, dose] strictly locks target yield to baseline!
    const double baseYield = in.baselinePoint.targetYieldG;

    const double maxBlindStep = in.stepCapConfig.enabled
                                    ? std::clamp(in.stepCapConfig.maxGrindStepPerShot, 0.5, in.domain.grindRadiusSteps)
                                    : std::min(4.0, in.domain.grindRadiusSteps);
    const double maxBlindDose = in.stepCapConfig.enabled ? std::clamp(in.stepCapConfig.maxDoseStepPerShotG, 0.1, 2.0) : 1.0;

    // Zero-trust envelope guard: never emit an out-of-envelope blind jump to pull a far-drifted grinder back into domain.
    if (std::fabs(in.baselinePoint.grindSteps) > in.domain.grindRadiusSteps + maxBlindStep + 1e-9) {
        return false;
    }

    double obsLogG0 = PUCK_LOG_G0_DEFAULT;
    const bool hasObsLogG0 = extractPointLogG0(in.baselinePoint, obsLogG0);
    const bool hasFv = (in.followerValue != nullptr && in.followerValue->isLoaded());
    const bool hasInformativeDarcy =
        (in.stylePrior != nullptr && in.hydraulicPriorConfig.enabled && in.hydraulicPriorConfig.priorWeight > 0.0 &&
         deriveProfileHydraulicTarget(*in.stylePrior, baseDose).isInformative);

    // Candidate A Shot 1->2 jump: use Kalman + Gauss-Hermite V^{pi*} (or Darcy target fallback) whenever
    // Shot 1 permeability telemetry is present AND either `fv.bin` or an informative style prior is active.
    if (hasObsLogG0 && (hasFv || hasInformativeDarcy)) {
        StackelbergShotPoint sp;
        sp.grindStep = baseGrind;
        sp.doseG = baseDose;
        sp.targetYieldG = baseYield;
        sp.timestampS = std::isfinite(in.baselinePoint.timestampS) ? in.baselinePoint.timestampS : 0.0;
        sp.hasObservedLogG0 = true;
        sp.observedLogG0 = obsLogG0;

        StackelbergStepConfig cfg;
        cfg.grindMin = -in.domain.grindRadiusSteps;
        cfg.grindMax = in.domain.grindRadiusSteps;
        cfg.grindResolution = in.domain.grindResolutionSteps;
        cfg.doseMinG = in.domain.doseMinG;
        cfg.doseMaxG = in.domain.doseMaxG;
        cfg.doseResolutionG = in.domain.doseResolutionG;
        cfg.higherIsCoarser = in.higherIsCoarser;
        cfg.maxGrindStepUncalibrated = maxBlindStep;
        cfg.maxGrindStepCalibrated = maxBlindStep;
        cfg.maxDoseStepG = maxBlindDose;

        StackelbergStepResult res;
        if (runStackelberg2dBoStep(&sp, 1u, nullptr, 0u, 0u, cfg, in.stylePrior, hasFv ? in.followerValue : nullptr,
                                   buildGrinderPrior(in.hydraulicPriorConfig), buildKalmanConfig(in.hydraulicPriorConfig),
                                   in.hasQueryTimestamp, in.queryTimestampS, res) &&
            res.valid) {
            const double candGrind = quantizeStep(res.nextGrindStep, -in.domain.grindRadiusSteps,
                                                  in.domain.grindRadiusSteps, in.domain.grindResolutionSteps);
            const double candDose =
                quantizeStep(res.nextDoseG, in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
            if ((std::fabs(candGrind - baseGrind) > 1e-6 || std::fabs(candDose - baseDose) > 1e-6) &&
                std::fabs(candGrind - in.baselinePoint.grindSteps) <= maxBlindStep + 1e-6 &&
                std::fabs(candDose - in.baselinePoint.doseG) <= maxBlindDose + 1e-6) {
                out.valid = true;
                out.usedHydraulicPrior = true;
                out.usedFollowerValue = res.usedFollowerValue;
                out.kalmanTheta0 = res.kalmanTheta0;
                out.kalmanBetaG = res.kalmanBetaG;
                out.nextGrindRel = candGrind;
                out.nextDoseG = candDose;
                out.nextYieldG = baseYield;
                out.nextGrindDeltaFromBaseline = candGrind - in.baselinePoint.grindSteps;
                out.confidence = res.usedFollowerValue ? 0.65 : 0.60;
                return true;
            }
        }
    }

    // Fallback when permeability telemetry or prior is unavailable: deterministic gentle +/- 1 step 2D probe.
    const double finerSign = in.higherIsCoarser ? -1.0 : 1.0;
    const double gStep = std::min(std::max(1.0, in.domain.grindResolutionSteps), maxBlindStep);
    const double dStep = std::min(std::max(0.5, in.domain.doseResolutionG), maxBlindDose);

    struct Probe {
        double g;
        double d;
    };
    const Probe probes[4] = {
        {baseGrind + finerSign * gStep, baseDose},
        {baseGrind - finerSign * gStep, baseDose},
        {baseGrind, baseDose + dStep},
        {baseGrind, baseDose - dStep},
    };

    for (const auto &p : probes) {
        const double g = quantizeStep(p.g, -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps,
                                      in.domain.grindResolutionSteps);
        const double d = quantizeStep(p.d, in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
        if ((std::fabs(g - baseGrind) > 1e-6 || std::fabs(d - baseDose) > 1e-6) &&
            std::fabs(g - in.baselinePoint.grindSteps) <= maxBlindStep + 1e-6) {
            out.valid = true;
            out.usedHydraulicPrior = false;
            out.usedFollowerValue = false;
            out.nextGrindRel = g;
            out.nextDoseG = d;
            out.nextYieldG = baseYield;
            out.nextGrindDeltaFromBaseline = g - in.baselinePoint.grindSteps;
            out.confidence = 0.50;
            return true;
        }
    }
    return false;
}

} // namespace EspressoRL
