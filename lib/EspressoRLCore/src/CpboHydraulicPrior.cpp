#include "CpboHydraulicPrior.h"

#include <algorithm>
#include <cmath>

namespace EspressoRL {

double priorSlopeFromMicrons(double micronsPerStep, double defaultSlope, double minSlope, double maxSlope) {
    const double lo = std::max(1e-4, minSlope);
    const double hi = std::max(lo, maxSlope);
    const double fallback =
        std::clamp(std::isfinite(defaultSlope) ? defaultSlope : DEFAULT_MONOTONIC_GRINDER_SLOPE, lo, hi);
    if (!std::isfinite(micronsPerStep) || micronsPerStep <= 0.0) {
        return fallback;
    }
    return std::clamp(UNIVERSAL_HYDRAULIC_SLOPE_PER_UM * micronsPerStep, lo, hi);
}

double computeShotConductance(double meanBeverageFlowGS, double meanPressureBar) {
    if (!std::isfinite(meanBeverageFlowGS) || !std::isfinite(meanPressureBar)) {
        return -1.0;
    }
    if (meanBeverageFlowGS <= 0.05 || meanPressureBar < 0.05) {
        return -1.0;
    }
    const double g = meanBeverageFlowGS / std::sqrt(std::max(meanPressureBar, 0.25));
    if (!std::isfinite(g) || g <= 0.02 || g > 10.0) {
        return -1.0;
    }
    return g;
}

ProfileHydraulicTarget deriveProfileHydraulicTarget(const BrewStylePrior &stylePrior, double doseG) {
    ProfileHydraulicTarget out;
    if (!stylePrior.isValid() || !std::isfinite(doseG) || doseG <= 0.1) {
        return out;
    }
    const double dose = std::clamp(doseG, 6.0, 30.0);
    const double maxP = static_cast<double>(stylePrior.maxPressureBar);
    const double minP = static_cast<double>(stylePrior.minPressureBar);
    const double maxQ = static_cast<double>(stylePrior.maxFlowMlS);
    const double ratio = static_cast<double>(stylePrior.defaultBrewRatio);
    const double expectedYield = dose * ratio;

    // Open Adaptive (wide pressure + adaptive mode) -> intentionally uninformative.
    if (stylePrior.primaryPumpMode == StylePumpMode::Adaptive && maxP >= 9.0 && minP <= 1.5 && maxQ >= 6.5) {
        out.targetConductance = 0.70;
        out.logConductanceTarget = std::log(0.70);
        out.logConductanceSigma = 1.00;
        out.isInformative = false;
        out.reason = "open_adaptive_unconstrained";
        return out;
    }

    // Case 1: Low-pressure SOUP / sprover (max_p <= 3.8 bar).
    if (maxP <= 3.8) {
        const double pRef = std::max(0.8, std::min(1.6, 0.45 * maxP));
        const double qRef = std::max(1.8, std::min(3.5, std::min(expectedYield / 20.0, 0.50 * maxQ)));
        const double gTarget = std::clamp(qRef / std::sqrt(pRef), 1.30, 2.60);
        out.targetConductance = gTarget;
        out.logConductanceTarget = std::log(gTarget);
        out.logConductanceSigma = 0.35;
        out.isInformative = true;
        out.reason = "soup_low_pressure";
        return out;
    }

    // Case 2: Flow-mode profile with unconstrained high pressure ceiling.
    if (stylePrior.primaryPumpMode == StylePumpMode::Flow && maxP >= 7.5) {
        if (maxQ >= 4.8) {
            const double pRef = 2.0;
            const double qRef = std::min(3.0, 0.50 * maxQ);
            const double gTarget = std::clamp(qRef / std::sqrt(pRef), 1.25, 2.40);
            out.targetConductance = gTarget;
            out.logConductanceTarget = std::log(gTarget);
            out.logConductanceSigma = 0.45;
            out.isInformative = true;
            out.reason = "high_flow_unconstrained_pressure";
            return out;
        }
        out.targetConductance = 0.80;
        out.logConductanceTarget = std::log(0.80);
        out.logConductanceSigma = 0.95;
        out.isInformative = false;
        out.reason = "moderate_flow_unconstrained_pressure_ambiguous";
        return out;
    }

    // Case 3: Modern Turbo / mid-pressure (3.8 < max_p <= 7.0 bar).
    if (maxP <= 7.0) {
        const double pRef = std::max(3.5, 0.85 * maxP);
        const double qRef = std::max(1.6, std::min(3.0, expectedYield / 20.0));
        const double gTarget = std::clamp(qRef / std::sqrt(pRef), 0.70, 1.40);
        out.targetConductance = gTarget;
        out.logConductanceTarget = std::log(gTarget);
        out.logConductanceSigma = 0.32;
        out.isInformative = true;
        out.reason = "modern_turbo_mid_pressure";
        return out;
    }

    // Case 4: Ristretto (high pressure, short ratio <= 1.65x).
    if (ratio <= 1.65) {
        const double pRef = std::min(9.0, 0.88 * maxP);
        const double qRef = std::max(0.55, std::min(1.2, expectedYield / 30.0));
        const double gTarget = std::clamp(qRef / std::sqrt(pRef), 0.22, 0.45);
        out.targetConductance = gTarget;
        out.logConductanceTarget = std::log(gTarget);
        out.logConductanceSigma = 0.30;
        out.isInformative = true;
        out.reason = "ristretto_high_pressure_short_ratio";
        return out;
    }

    // Case 5: Classic high-pressure espresso (7.0 < max_p <= 12.0 bar).
    const double pRef = std::min(9.0, 0.90 * maxP);
    const double targetTimeS = (ratio <= 2.4) ? 28.0 : 25.0;
    const double qRef = std::max(0.95, std::min(2.2, expectedYield / targetTimeS));
    const double gTarget = std::clamp(qRef / std::sqrt(pRef), 0.35, 0.75);
    out.targetConductance = gTarget;
    out.logConductanceTarget = std::log(gTarget);
    out.logConductanceSigma = 0.32;
    out.isInformative = true;
    out.reason = "classic_high_pressure";
    return out;
}

void applyPerShotStepCap(std::vector<double> &lo, std::vector<double> &hi, const std::vector<double> &anchorNorm,
                         double grindSpanSteps, double doseSpanG, const PerShotStepCapConfig &cfg,
                         bool grinderSlopeCalibrated) {
    if (!cfg.enabled || lo.size() < 2u || hi.size() < 2u || anchorNorm.size() < 2u) {
        return;
    }
    const double mult = grinderSlopeCalibrated ? std::max(1.0, cfg.calibratedStepExpansionMult) : 1.0;

    if (std::isfinite(cfg.maxGrindStepPerShot) && cfg.maxGrindStepPerShot > 0.0 && std::isfinite(grindSpanSteps) &&
        grindSpanSteps > 1e-6) {
        const double halfG = std::min(1.0, (cfg.maxGrindStepPerShot * mult) / grindSpanSteps);
        lo[0] = std::max(lo[0], std::clamp(anchorNorm[0] - halfG, 0.0, 1.0));
        hi[0] = std::min(hi[0], std::clamp(anchorNorm[0] + halfG, 0.0, 1.0));
        if (hi[0] < lo[0]) {
            lo[0] = hi[0] = std::clamp(anchorNorm[0], 0.0, 1.0);
        }
    }

    if (std::isfinite(cfg.maxDoseStepPerShotG) && cfg.maxDoseStepPerShotG > 0.0 && std::isfinite(doseSpanG) &&
        doseSpanG > 1e-6) {
        const double halfD = std::min(1.0, (cfg.maxDoseStepPerShotG * mult) / doseSpanG);
        lo[1] = std::max(lo[1], std::clamp(anchorNorm[1] - halfD, 0.0, 1.0));
        hi[1] = std::min(hi[1], std::clamp(anchorNorm[1] + halfD, 0.0, 1.0));
        if (hi[1] < lo[1]) {
            lo[1] = hi[1] = std::clamp(anchorNorm[1], 0.0, 1.0);
        }
    }
}

} // namespace EspressoRL
