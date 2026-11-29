#include "OnBoardCpboPipeline.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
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

} // namespace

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

std::size_t extractHydraulicShotResiduals(const HydraulicShotSample *samples, std::size_t count,
                                          float hydraulicGrindSteps, float doseG,
                                          const HydraulicPhysicsConfig &physCfg, float *outQPump, float *outQBev,
                                          std::uint8_t *outActiveMask, FeatureVec4 *outFeatures, float *outResiduals) {
    if (samples == nullptr || count == 0 || !std::isfinite(hydraulicGrindSteps) || !std::isfinite(doseG) ||
        doseG <= 0.0f) {
        return 0;
    }
    const float mPhys = physicsPriorLogConductance(hydraulicGrindSteps, doseG, physCfg);
    if (!std::isfinite(mPhys)) {
        return 0;
    }
    float maxWeightSeen = 0.0f;
    std::size_t residualCount = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto &s = samples[i];
        const float bevFlow = selectBeverageFlowGS(s.measuredFlowGS, s.rawFlowGS);
        if (outQPump != nullptr) {
            outQPump[i] = std::isfinite(s.pumpFlowMlS) ? s.pumpFlowMlS : 0.0f;
        }
        if (outQBev != nullptr) {
            outQBev[i] = bevFlow;
        }
        const bool isExtendedRec = (s.systemInfo & HYDRAULIC_EXTENDED_RECORDING_BIT) != 0;
        const bool weightFinite = std::isfinite(s.weightG);
        const bool cupRemoved = weightFinite && (s.weightG + 1.0f < maxWeightSeen);
        if (weightFinite && s.weightG > maxWeightSeen) {
            maxWeightSeen = s.weightG;
        }
        const bool pumpActive = (std::isfinite(s.targetPressureBar) && s.targetPressureBar > 0.1f) ||
                                (std::isfinite(s.targetFlowMlS) && s.targetFlowMlS > 0.1f) ||
                                (std::isfinite(s.pumpFlowMlS) && s.pumpFlowMlS > 0.15f);
        const bool active = !isExtendedRec && !cupRemoved && s.valveOpen && pumpActive &&
                            std::isfinite(s.pressureBar) && s.pressureBar >= 1.5f && bevFlow >= 0.20f &&
                            weightFinite && s.weightG >= 0.5f;
        if (outActiveMask != nullptr) {
            outActiveMask[i] = active ? 1u : 0u;
        }
        if (active) {
            const float obsEll = std::log(std::max(bevFlow, 0.05f) / std::sqrt(std::max(s.pressureBar, 0.1f)));
            const float resid = std::clamp(obsEll - mPhys, -2.0f, 2.0f);
            const float waterMl = std::isfinite(s.waterPumpedMl) ? std::max(0.0f, s.waterPumpedMl) : 0.0f;
            if (outFeatures != nullptr) {
                outFeatures[residualCount] = buildHydraulicFeature(waterMl, s.pressureBar, hydraulicGrindSteps, doseG);
            }
            if (outResiduals != nullptr) {
                outResiduals[residualCount] = resid;
            }
            ++residualCount;
        }
    }
    return residualCount;
}

bool buildCpboObservedPoint(OnBoardOpt::ControlMode mode, const CpboRecipeDomain &domain, double relativeGrindSteps,
                            double doseG, double targetYieldG, double beverageOutG,
                            const std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> &realizedSplineDelta,
                            CpboObservedPoint &outPoint) {
    if (!isValidDomain(domain) || !std::isfinite(relativeGrindSteps) || !std::isfinite(doseG) || doseG <= 0.0 ||
        !std::isfinite(targetYieldG) || targetYieldG <= 0.0 || !std::isfinite(beverageOutG) || beverageOutG < 0.0) {
        return false;
    }

    const double fineness = std::clamp((relativeGrindSteps + domain.grindRadiusSteps) / (2.0 * domain.grindRadiusSteps),
                                       0.0, 1.0);
    const double doseNorm = std::clamp((doseG - domain.doseMinG) / (domain.doseMaxG - domain.doseMinG), 0.0, 1.0);
    const double yieldNorm =
        std::clamp((targetYieldG - domain.targetOutputMinG) / (domain.targetOutputMaxG - domain.targetOutputMinG), 0.0,
                   1.0);

    const std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT> realizedSpline =
        OnBoardOpt::modeTunesSpline(mode) ? OnBoardOpt::quantizeSplineDelta(realizedSplineDelta)
                                          : std::array<float, OnBoardOpt::SPLINE_KNOT_COUNT>{0.0f, 0.0f, 0.0f};
    const double s0 = OnBoardOpt::splineKnotToNorm(realizedSpline[0]);
    const double s1 = OnBoardOpt::splineKnotToNorm(realizedSpline[1]);
    const double s2 = OnBoardOpt::splineKnotToNorm(realizedSpline[2]);

    outPoint = CpboObservedPoint{};
    outPoint.grindSteps = relativeGrindSteps;
    outPoint.doseG = doseG;
    outPoint.targetYieldG = targetYieldG;
    outPoint.beverageOutG = beverageOutG;
    outPoint.splineDelta = realizedSpline;
    outPoint.normDim = static_cast<std::uint8_t>(OnBoardOpt::rawDimForMode(mode));
    if (mode == OnBoardOpt::ControlMode::SplineOnly) {
        outPoint.normX = {s0, s1, s2, 0.5, 0.5, 0.5};
    } else if (mode == OnBoardOpt::ControlMode::Joint6D) {
        outPoint.normX = {fineness, doseNorm, yieldNorm, s0, s1, s2};
    } else {
        outPoint.normX = {fineness, doseNorm, yieldNorm, 0.5, 0.5, 0.5};
    }
    outPoint.phi0 = computePhi0(fineness, doseG, targetYieldG);
    return true;
}

bool runOnBoardCpboStep(const CpboStepInput &in, CpboStepResult &out, YieldCallback onYield, void *yieldCtx) {
    out = CpboStepResult{};
    if (!isValidDomain(in.domain) || in.points == nullptr || in.pointCount < 2 || in.comparisons == nullptr ||
        in.comparisonCount == 0 || in.anchorIndex >= in.pointCount) {
        return false;
    }

    const std::size_t rawDim = OnBoardOpt::rawDimForMode(in.mode);
    const std::size_t physDim = (in.mode == OnBoardOpt::ControlMode::SplineOnly) ? 3u : PHYSICS_PROXY_DIM;
    const std::size_t stride = rawDim + physDim;

    for (std::size_t i = 0; i < in.pointCount; ++i) {
        for (std::size_t d = 0; d < rawDim; ++d) {
            if (!std::isfinite(in.points[i].normX[d])) {
                return false;
            }
        }
    }
    for (std::size_t i = 0; i < in.comparisonCount; ++i) {
        if (in.comparisons[i].newIdx >= in.pointCount || in.comparisons[i].anchorIdx >= in.pointCount ||
            in.comparisons[i].newIdx == in.comparisons[i].anchorIdx) {
            return false;
        }
    }

    // 1. Fit robust physics/spline scaler over evaluated points + deterministic 3x3x3 domain scaffold.
    std::vector<double> physGrid;
    physGrid.reserve((in.pointCount + 27u) * physDim);
    if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
        for (std::size_t i = 0; i < in.pointCount; ++i) {
            const auto sf = OnBoardOpt::computeSplineShapeFeatures(in.points[i].splineDelta);
            physGrid.insert(physGrid.end(), sf.begin(), sf.end());
        }
        for (float d0 : {-1.0f, 0.0f, 1.0f}) {
            for (float d1 : {-1.0f, 0.0f, 1.0f}) {
                for (float d2 : {-1.0f, 0.0f, 1.0f}) {
                    const auto sf = OnBoardOpt::computeSplineShapeFeatures({d0, d1, d2});
                    physGrid.insert(physGrid.end(), sf.begin(), sf.end());
                }
            }
        }
    } else {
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
        if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
            const auto sf = OnBoardOpt::computeSplineShapeFeatures(in.points[i].splineDelta);
            scaler.transformRow(sf.data(), row + rawDim);
        } else {
            scaler.transformRow(in.points[i].phi0.data(), row + rawDim);
        }
    }

    // 2. Optional approved community trajectory prior mean on training points.
    const bool usePrior = (in.communityPrior != nullptr && in.communityPrior->valid && in.communityPrior->approved);
    std::vector<double> trainPriorMean;
    if (usePrior) {
        trainPriorMean.assign(in.pointCount, 0.0);
        for (std::size_t i = 0; i < in.pointCount; ++i) {
            if (in.points[i].hasTrajectoryFeatures) {
                trainPriorMean[i] = static_cast<double>(
                    in.communityPrior->evaluate(in.points[i].trajFeatures, in.tasteGoalHash, in.comparisonCount));
            }
        }
    }

    // 3. Fit 20-pt Gauss-Hermite VI Preference GP.
    PreferenceGPConfig gpCfg = in.gpConfig;
    if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
        gpCfg.initialRawKernelWeight = 0.75;
        gpCfg.initialPhysicsKernelWeight = 0.25;
    }
    const bool fitOk = fitEmbeddedPreferenceGP(trainInputs.data(), in.pointCount, rawDim, physDim, 0, in.comparisons,
                                               in.comparisonCount, gpCfg, out.model, onYield, yieldCtx,
                                               usePrior ? trainPriorMean.data() : nullptr);
    if (!fitOk || out.model.cancelled) {
        out.cancelled = out.model.cancelled;
        return false;
    }

    // 4. Compute lengthscale-shaped trust-region bounds & deterministic 64-candidate discretization (+ anchor at 0).
    std::vector<double> lo(rawDim, 0.0), hi(rawDim, 1.0);
    if (!in.trustRegion.locallyConverged && in.trustRegion.center.size() == rawDim) {
        computeLevel1TrustRegionBounds(in.trustRegion, out.model.hyperparams.rawLengthscales(), in.trustRegionConfig, lo,
                                       hi);
    }

    std::vector<double> anchorNorm(in.points[in.anchorIndex].normX.begin(),
                                   in.points[in.anchorIndex].normX.begin() + rawDim);
    std::vector<std::array<double, 6>> cands;
    if (!OnBoardOpt::generateTrustRegionCandidates(in.mode, anchorNorm, lo, hi, cands) || cands.size() < 2) {
        return false;
    }

    std::vector<double> queryInputs(cands.size() * stride, 0.0);
    for (std::size_t i = 0; i < cands.size(); ++i) {
        double *row = queryInputs.data() + i * stride;
        for (std::size_t d = 0; d < rawDim; ++d) {
            row[d] = cands[i][d];
        }
        if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
            const std::array<float, 3> candSpline = {
                OnBoardOpt::normToSplineKnot(cands[i][0]),
                OnBoardOpt::normToSplineKnot(cands[i][1]),
                OnBoardOpt::normToSplineKnot(cands[i][2]),
            };
            const auto sf = OnBoardOpt::computeSplineShapeFeatures(candSpline);
            scaler.transformRow(sf.data(), row + rawDim);
        } else {
            const double dose =
                quantizeStep(in.domain.doseMinG + cands[i][1] * (in.domain.doseMaxG - in.domain.doseMinG),
                             in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
            const double yield = quantizeStep(
                in.domain.targetOutputMinG + cands[i][2] * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG),
                in.domain.targetOutputMinG, in.domain.targetOutputMaxG, in.domain.yieldResolutionG);
            const auto p0 = computePhi0(cands[i][0], dose, yield);
            scaler.transformRow(p0.data(), row + rawDim);
        }
    }

    // 5. Optional candidate prior means via lightweight forward hydraulic rollout.
    std::vector<double> queryPriorMean;
    if (usePrior) {
        queryPriorMean.assign(cands.size(), 0.0);
        if (in.hydraulicPredictor != nullptr) {
            const auto &anchorRef = in.points[in.anchorIndex];
            for (std::size_t i = 0; i < cands.size(); ++i) {
                if ((i & 3u) == 0u && onYield != nullptr && !onYield(yieldCtx)) {
                    out.cancelled = true;
                    return false;
                }
                double cGrind = anchorRef.grindSteps;
                double cDose = anchorRef.doseG;
                double cYield = anchorRef.targetYieldG;
                std::array<float, 3> cSpline{0.0f, 0.0f, 0.0f};
                if (OnBoardOpt::modeTunesRecipe(in.mode)) {
                    cGrind = -in.domain.grindRadiusSteps + cands[i][0] * (2.0 * in.domain.grindRadiusSteps);
                    cDose = in.domain.doseMinG + cands[i][1] * (in.domain.doseMaxG - in.domain.doseMinG);
                    cYield = in.domain.targetOutputMinG +
                             cands[i][2] * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG);
                }
                if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
                    cSpline = {
                        OnBoardOpt::normToSplineKnot(cands[i][0]),
                        OnBoardOpt::normToSplineKnot(cands[i][1]),
                        OnBoardOpt::normToSplineKnot(cands[i][2]),
                    };
                } else if (in.mode == OnBoardOpt::ControlMode::Joint6D) {
                    cSpline = {
                        OnBoardOpt::normToSplineKnot(cands[i][3]),
                        OnBoardOpt::normToSplineKnot(cands[i][4]),
                        OnBoardOpt::normToSplineKnot(cands[i][5]),
                    };
                }
                TrajectoryFeatureVec candFeat{};
                if (predictCandidateTrajectoryFeatures(*in.hydraulicPredictor, static_cast<float>(cGrind),
                                                       static_cast<float>(cDose), static_cast<float>(cYield), cSpline,
                                                       in.basePeakPressureBar, in.baseTailPressureBar,
                                                       in.baseTemperatureC, candFeat)) {
                    queryPriorMean[i] =
                        static_cast<double>(in.communityPrior->evaluate(candFeat, in.tasteGoalHash, in.comparisonCount));
                }
            }
        }
    }

    // 6. Posterior prediction & CPBO-MES candidate selection.
    std::vector<double> postMean, postCov;
    if (!out.model.predict(queryInputs.data(), cands.size(), postMean, postCov,
                           usePrior ? queryPriorMean.data() : nullptr)) {
        return false;
    }

    std::vector<std::size_t> candIndices;
    candIndices.reserve(cands.size() - 1u);
    for (std::size_t i = 1; i < cands.size(); ++i) {
        candIndices.push_back(i);
    }

    EmbeddedMESResult mes;
    if (!evaluateEmbeddedCpboMes(postMean.data(), postCov.data(), cands.size(), candIndices.data(), candIndices.size(),
                                 nullptr, 0, 0, out.model.gamma, out.model.sigmaPref, in.mesConfig, in.mesSeed, mes,
                                 onYield, yieldCtx) ||
        mes.cancelled || mes.candidateIndex >= cands.size()) {
        out.cancelled = mes.cancelled;
        return false;
    }

    // 7. Quantize & validate winning physical recipe / spline warp.
    const auto &chosen = cands[mes.candidateIndex];
    const auto &anchorPt = in.points[in.anchorIndex];

    out.nextGrindRel = anchorPt.grindSteps;
    out.nextDoseG = anchorPt.doseG;
    out.nextYieldG = anchorPt.targetYieldG;
    out.nextSplineDelta = {0.0f, 0.0f, 0.0f};
    out.hasSplineDelta = false;

    if (OnBoardOpt::modeTunesRecipe(in.mode)) {
        out.nextGrindRel =
            quantizeStep(-in.domain.grindRadiusSteps + chosen[0] * (2.0 * in.domain.grindRadiusSteps),
                         -in.domain.grindRadiusSteps, in.domain.grindRadiusSteps, in.domain.grindResolutionSteps);
        out.nextDoseG = quantizeStep(in.domain.doseMinG + chosen[1] * (in.domain.doseMaxG - in.domain.doseMinG),
                                     in.domain.doseMinG, in.domain.doseMaxG, in.domain.doseResolutionG);
        out.nextYieldG =
            quantizeStep(in.domain.targetOutputMinG + chosen[2] * (in.domain.targetOutputMaxG - in.domain.targetOutputMinG),
                         in.domain.targetOutputMinG, in.domain.targetOutputMaxG, in.domain.yieldResolutionG);
    }
    if (in.mode == OnBoardOpt::ControlMode::SplineOnly) {
        out.nextSplineDelta = {
            OnBoardOpt::normToSplineKnot(chosen[0]),
            OnBoardOpt::normToSplineKnot(chosen[1]),
            OnBoardOpt::normToSplineKnot(chosen[2]),
        };
        out.hasSplineDelta = true;
    } else if (in.mode == OnBoardOpt::ControlMode::Joint6D) {
        out.nextSplineDelta = {
            OnBoardOpt::normToSplineKnot(chosen[3]),
            OnBoardOpt::normToSplineKnot(chosen[4]),
            OnBoardOpt::normToSplineKnot(chosen[5]),
        };
        out.hasSplineDelta = true;
    }

    if (out.hasSplineDelta && !OnBoardOpt::isValidSplineDelta(out.nextSplineDelta)) {
        return false;
    }

    out.nextGrindDeltaFromAnchor =
        OnBoardOpt::modeTunesRecipe(in.mode) ? (out.nextGrindRel - anchorPt.grindSteps) : 0.0;
    out.confidence = std::clamp(mes.outcomeProbabilities[0], 0.0, 1.0);
    out.acquisitionValue = mes.acquisitionValue;
    out.valid = true;
    return true;
}

} // namespace EspressoRL
