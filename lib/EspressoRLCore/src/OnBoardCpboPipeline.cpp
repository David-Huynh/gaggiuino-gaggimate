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
    outPoint.phi0 = computePhi0(fineness, doseG, targetYieldG);
    return true;
}

bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield, void *yieldCtx) {
    out = CpboStepResult{};
    if (!isValidDomain(in.domain) || in.points == nullptr || in.pointCount < 2u || in.comparisons == nullptr ||
        in.comparisonCount == 0u || in.anchorIndex >= in.pointCount) {
        return false;
    }

    constexpr std::size_t rawDim = 3u;
    constexpr std::size_t physDim = PHYSICS_PROXY_DIM;
    constexpr std::size_t stride = rawDim + physDim;

    std::set<long long> distinctGrinds;
    for (std::size_t i = 0; i < in.pointCount; ++i) {
        for (std::size_t d = 0; d < rawDim; ++d) {
            if (!std::isfinite(in.points[i].normX[d])) {
                return false;
            }
        }
        distinctGrinds.insert(static_cast<long long>(std::llround(in.points[i].grindSteps * 1000.0)));
    }
    for (std::size_t i = 0; i < in.comparisonCount; ++i) {
        if (in.comparisons[i].newIdx >= in.pointCount || in.comparisons[i].anchorIdx >= in.pointCount ||
            in.comparisons[i].newIdx == in.comparisons[i].anchorIdx) {
            return false;
        }
    }

    // 1. Fit robust physics scaler over evaluated points + deterministic 3x3x3 domain scaffold.
    std::vector<double> physGrid;
    physGrid.reserve((in.pointCount + 27u) * physDim);
    for (std::size_t i = 0; i < in.pointCount; ++i) {
        physGrid.insert(physGrid.end(), in.points[i].phi0.begin(), in.points[i].phi0.end());
    }
    for (double f : {0.0, 0.5, 1.0}) {
        for (double d : {0.0, 0.5, 1.0}) {
            for (double o : {0.0, 0.5, 1.0}) {
                const double dose = in.domain.doseMinG + d * (in.domain.doseMaxG - in.domain.doseMinG);
                const double yield =
                    in.domain.targetOutputMinG + o * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG);
                const auto p0 = computePhi0(f, dose, yield);
                physGrid.insert(physGrid.end(), p0.begin(), p0.end());
            }
        }
    }

    EmbeddedRobustScaler scaler;
    if (!scaler.fit(physGrid.data(), physGrid.size() / physDim, physDim)) {
        return false;
    }

    std::vector<double> trainInputs(in.pointCount * stride, 0.0);
    for (std::size_t i = 0; i < in.pointCount; ++i) {
        double *row = trainInputs.data() + i * stride;
        for (std::size_t d = 0; d < rawDim; ++d) {
            row[d] = in.points[i].normX[d];
        }
        scaler.transformRow(in.points[i].phi0.data(), row + rawDim);
    }

    // 2. Fit 20-pt Gauss-Hermite VI Preference GP.
    const bool fitOk = fitEmbeddedPreferenceGP(trainInputs.data(), in.pointCount, rawDim, physDim, 0u, in.comparisons,
                                               in.comparisonCount, in.gpConfig, out.model, onYield, yieldCtx, nullptr);
    if (!fitOk || out.model.cancelled) {
        out.cancelled = out.model.cancelled;
        return false;
    }

    // 3. Compute lengthscale-shaped trust-region bounds + safe per-shot physical step caps.
    std::vector<double> lo(rawDim, 0.0), hi(rawDim, 1.0);
    if (!in.trustRegion.locallyConverged && in.trustRegion.center.size() == rawDim) {
        computeLevel1TrustRegionBounds(in.trustRegion, out.model.hyperparams.rawLengthscales(), in.trustRegionConfig, lo,
                                       hi);
    }
    std::vector<double> anchorNorm(in.points[in.anchorIndex].normX.begin(), in.points[in.anchorIndex].normX.end());
    const double grindSpan = 2.0 * in.domain.grindRadiusSteps;
    const double doseSpan = in.domain.doseMaxG - in.domain.doseMinG;
    applyPerShotStepCap(lo, hi, anchorNorm, grindSpan, doseSpan, in.stepCapConfig, distinctGrinds.size() >= 2u);

    if (OnBoardOpt::modeLocksYieldToActor(in.mode)) {
        const double lockedY = std::clamp(anchorNorm[2], 0.0, 1.0);
        lo[2] = lockedY;
        hi[2] = lockedY;
    }

    // 4. Generate deterministic 64-candidate discretization (+ anchor at index 0).
    std::vector<std::array<double, 3>> cands;
    if (!OnBoardOpt::generateTrustRegionCandidates(in.mode, anchorNorm, lo, hi, cands) || cands.size() < 2u) {
        return false;
    }

    std::vector<double> queryInputs(cands.size() * stride, 0.0);
    for (std::size_t i = 0; i < cands.size(); ++i) {
        double *row = queryInputs.data() + i * stride;
        for (std::size_t d = 0; d < rawDim; ++d) {
            row[d] = cands[i][d];
        }
        const double dose = quantizeStep(in.domain.doseMinG + cands[i][1] * doseSpan, in.domain.doseMinG,
                                         in.domain.doseMaxG, in.domain.doseResolutionG);
        const double yield = quantizeStep(
            in.domain.targetOutputMinG + cands[i][2] * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG),
            in.domain.targetOutputMinG, in.domain.targetOutputMaxG, in.domain.yieldResolutionG);
        const auto p0 = computePhi0(cands[i][0], dose, yield);
        scaler.transformRow(p0.data(), row + rawDim);
    }

    // 5. Exact GP posterior prediction + optional decaying PiBO monotonic hydraulic prior weights.
    std::vector<double> postMean, postCov;
    if (!out.model.predict(queryInputs.data(), cands.size(), postMean, postCov, nullptr)) {
        return false;
    }

    std::vector<std::size_t> candIndices;
    candIndices.reserve(cands.size() - 1u);
    for (std::size_t i = 1; i < cands.size(); ++i) {
        candIndices.push_back(i);
    }

    std::vector<double> priorLogWeights;
    bool useHydraulicPrior = false;
    if (in.stylePrior != nullptr && in.hydraulicPriorConfig.enabled && in.hydraulicPriorConfig.priorWeight > 0.0) {
        const auto target = deriveProfileHydraulicTarget(*in.stylePrior, in.points[in.anchorIndex].doseG);
        if (target.isInformative) {
            std::vector<ConductanceObservation> obsList;
            obsList.reserve(in.pointCount);
            for (std::size_t i = 0; i < in.pointCount; ++i) {
                if (in.points[i].hasObservedConductance && in.points[i].observedConductance > 0.02 &&
                    in.points[i].observedConductance <= 10.0) {
                    const double coarserSteps = (1.0 - in.points[i].normX[0]) * grindSpan;
                    obsList.push_back(ConductanceObservation{coarserSteps, in.points[i].doseG,
                                                             in.points[i].observedConductance});
                }
            }
            MonotonicConductanceModel condModel;
            if (!obsList.empty() &&
                MonotonicConductanceModel::fit(obsList.data(), obsList.size(), in.hydraulicPriorConfig, condModel)) {
                priorLogWeights.resize(candIndices.size(), 0.0);
                for (std::size_t k = 0; k < candIndices.size(); ++k) {
                    const auto &c = cands[candIndices[k]];
                    const double candCoarser = (1.0 - c[0]) * grindSpan;
                    const double candDose = in.domain.doseMinG + c[1] * doseSpan;
                    priorLogWeights[k] = condModel.priorLogWeight(candCoarser, candDose, target, in.comparisonCount,
                                                                  in.hydraulicPriorConfig);
                }
                useHydraulicPrior = true;
            }
        }
    }

    EmbeddedMESResult mes;
    if (!evaluateEmbeddedCpboMes(postMean.data(), postCov.data(), cands.size(), candIndices.data(), candIndices.size(),
                                 nullptr, 0u, 0u, out.model.gamma, out.model.sigmaPref, in.mesConfig, in.mesSeed, mes,
                                 onYield, yieldCtx, useHydraulicPrior ? priorLogWeights.data() : nullptr) ||
        mes.cancelled || mes.candidateIndex >= cands.size()) {
        out.cancelled = mes.cancelled;
        return false;
    }

    // 6. Quantize & validate winning physical recipe.
    const auto &chosen = cands[mes.candidateIndex];
    const auto &anchorPt = in.points[in.anchorIndex];

    out.nextGrindRel =
        quantizeStep(normFinenessToRelGrind(chosen[0], in.domain.grindRadiusSteps, in.higherIsCoarser),
                     -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps, in.domain.grindResolutionSteps);
    out.nextDoseG = quantizeStep(in.domain.doseMinG + chosen[1] * doseSpan, in.domain.doseMinG, in.domain.doseMaxG,
                                 in.domain.doseResolutionG);
    if (OnBoardOpt::modeLocksYieldToActor(in.mode)) {
        out.nextYieldG = anchorPt.targetYieldG;
    } else {
        out.nextYieldG = quantizeStep(
            in.domain.targetOutputMinG + chosen[2] * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG),
            in.domain.targetOutputMinG, in.domain.targetOutputMaxG, in.domain.yieldResolutionG);
    }

    out.nextGrindDeltaFromAnchor = out.nextGrindRel - anchorPt.grindSteps;
    out.usedHydraulicPrior = useHydraulicPrior;
    out.confidence = std::clamp(mes.outcomeProbabilities[0], 0.0, 1.0);
    out.acquisitionValue = mes.acquisitionValue;
    out.valid = true;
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
    const double baseYield =
        OnBoardOpt::modeLocksYieldToActor(in.mode)
            ? in.baselinePoint.targetYieldG
            : quantizeStep(in.baselinePoint.targetYieldG, in.domain.targetOutputMinG, in.domain.targetOutputMaxG,
                           in.domain.yieldResolutionG);

    const double maxBlindStep = in.stepCapConfig.enabled
                                    ? std::clamp(in.stepCapConfig.maxGrindStepPerShot, 0.5, in.domain.grindRadiusSteps)
                                    : std::min(4.0, in.domain.grindRadiusSteps);
    const double maxBlindDose = in.stepCapConfig.enabled ? std::clamp(in.stepCapConfig.maxDoseStepPerShotG, 0.1, 2.0) : 1.0;

    // Zero-trust envelope guard: never emit an out-of-envelope blind jump to pull a far-drifted grinder back into domain.
    if (std::fabs(in.baselinePoint.grindSteps) > in.domain.grindRadiusSteps + maxBlindStep + 1e-9) {
        return false;
    }

    // If an informative BrewStylePrior AND Shot 1's Darcy conductance are available, use MonotonicConductanceModel
    // to step safely toward the target grind island within +/- maxBlindStep on Shot 1 -> Shot 2!
    if (in.stylePrior != nullptr && in.hydraulicPriorConfig.enabled && in.hydraulicPriorConfig.priorWeight > 0.0 &&
        in.baselinePoint.hasObservedConductance && in.baselinePoint.observedConductance > 0.02 &&
        in.baselinePoint.observedConductance <= 10.0) {
        const auto target = deriveProfileHydraulicTarget(*in.stylePrior, baseDose);
        if (target.isInformative) {
            const double grindSpan = 2.0 * in.domain.grindRadiusSteps;
            const double baseCoarser = (1.0 - in.baselinePoint.normX[0]) * grindSpan;
            const ConductanceObservation obs{baseCoarser, baseDose, in.baselinePoint.observedConductance};
            MonotonicConductanceModel model;
            if (MonotonicConductanceModel::fit(&obs, 1u, in.hydraulicPriorConfig, model)) {
                // Desired coarser step delta = (log G_target - log G_1) / slope_a, safely capped to +/- maxBlindStep!
                const double logErr = target.logConductanceTarget - std::log(in.baselinePoint.observedConductance);
                const double rawCoarserDelta = logErr / std::max(model.slopeA, 0.015);
                const double cappedCoarserDelta = std::clamp(rawCoarserDelta, -maxBlindStep, maxBlindStep);
                const double coarserSign = in.higherIsCoarser ? 1.0 : -1.0;
                double candGrind = quantizeStep(baseGrind + coarserSign * cappedCoarserDelta,
                                                -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps,
                                                in.domain.grindResolutionSteps);
                // If already close to target conductance (zero quantized delta), take a gentle 1-step probe.
                if (std::fabs(candGrind - baseGrind) < 1e-6) {
                    const double dir = (logErr >= 0.0) ? coarserSign : -coarserSign;
                    const double gStep = std::min(std::max(1.0, in.domain.grindResolutionSteps), maxBlindStep);
                    candGrind = quantizeStep(baseGrind + dir * gStep, -in.domain.grindRadiusSteps,
                                             in.domain.grindRadiusSteps, in.domain.grindResolutionSteps);
                }
                if (std::fabs(candGrind - baseGrind) > 1e-6 &&
                    std::fabs(candGrind - in.baselinePoint.grindSteps) <= maxBlindStep + 1e-6) {
                    out.valid = true;
                    out.usedHydraulicPrior = true;
                    out.nextGrindRel = candGrind;
                    out.nextDoseG = std::clamp(baseDose, in.domain.doseMinG, in.domain.doseMaxG);
                    out.nextYieldG = baseYield;
                    out.nextGrindDeltaFromBaseline = candGrind - in.baselinePoint.grindSteps;
                    out.confidence = 0.60;
                    return true;
                }
            }
        }
    }

    // Fallback when Open Adaptive or conductance telemetry is unavailable: deterministic gentle +/- 1 step probe.
    const double finerSign = in.higherIsCoarser ? -1.0 : 1.0;
    const double gStep = std::min(std::max(1.0, in.domain.grindResolutionSteps), maxBlindStep);
    const double dStep = std::min(std::max(0.5, in.domain.doseResolutionG), maxBlindDose);
    const double ySpan = in.domain.targetOutputMaxG - in.domain.targetOutputMinG;
    const double yStep = std::min(std::max(2.0, in.domain.yieldResolutionG), 0.5 * ySpan);

    struct Probe {
        double g;
        double d;
        double y;
    };
    std::vector<Probe> probes = {
        {baseGrind + finerSign * gStep, baseDose, baseYield},
        {baseGrind - finerSign * gStep, baseDose, baseYield},
        {baseGrind, baseDose + dStep, baseYield},
        {baseGrind, baseDose - dStep, baseYield},
    };
    if (!OnBoardOpt::modeLocksYieldToActor(in.mode)) {
        probes.push_back({baseGrind, baseDose, baseYield + yStep});
        probes.push_back({baseGrind, baseDose, baseYield - yStep});
    }

    for (const auto &p : probes) {
        const double g = quantizeStep(p.g, -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps,
                                      in.domain.grindResolutionSteps);
        const double d = quantizeStep(p.d, in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
        const double y = OnBoardOpt::modeLocksYieldToActor(in.mode)
                             ? baseYield
                             : quantizeStep(p.y, in.domain.targetOutputMinG, in.domain.targetOutputMaxG,
                                            in.domain.yieldResolutionG);
        if ((std::fabs(g - baseGrind) > 1e-6 || std::fabs(d - baseDose) > 1e-6 || std::fabs(y - baseYield) > 1e-6) &&
            std::fabs(g - in.baselinePoint.grindSteps) <= maxBlindStep + 1e-6) {
            out.valid = true;
            out.usedHydraulicPrior = false;
            out.nextGrindRel = g;
            out.nextDoseG = d;
            out.nextYieldG = y;
            out.nextGrindDeltaFromBaseline = g - in.baselinePoint.grindSteps;
            out.confidence = 0.50;
            return true;
        }
    }
    return false;
}

} // namespace EspressoRL
