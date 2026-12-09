#include "AutoTuning.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <utility>

namespace AutoTuning {

bool validateRecipeDomain(RecipeDomain const &domain, std::string &reason) {
    const float values[] = {domain.grindRadiusSteps, domain.doseMinG, domain.doseMaxG, domain.targetOutputMinG,
                            domain.targetOutputMaxG};
    for (float value : values) {
        if (!std::isfinite(value) || value <= 0.0f) {
            reason = "recipe domain values must be positive and finite";
            return false;
        }
    }
    if (domain.grindRadiusSteps < RECIPE_DOMAIN_GRIND_RADIUS_MIN_STEPS ||
        domain.grindRadiusSteps > RECIPE_DOMAIN_GRIND_RADIUS_MAX_STEPS || domain.doseMinG < RECIPE_DOMAIN_DOSE_MIN_G ||
        domain.doseMinG > RECIPE_DOMAIN_DOSE_MAX_G || domain.doseMaxG < RECIPE_DOMAIN_DOSE_MIN_G ||
        domain.doseMaxG > RECIPE_DOMAIN_DOSE_MAX_G || domain.targetOutputMinG < RECIPE_DOMAIN_OUTPUT_MIN_G ||
        domain.targetOutputMinG > RECIPE_DOMAIN_OUTPUT_MAX_G || domain.targetOutputMaxG < RECIPE_DOMAIN_OUTPUT_MIN_G ||
        domain.targetOutputMaxG > RECIPE_DOMAIN_OUTPUT_MAX_G) {
        reason = "recipe domain is outside the integrity envelope";
        return false;
    }
    if (domain.doseMaxG <= domain.doseMinG) {
        reason = "maximum dose must exceed minimum dose";
        return false;
    }
    if (domain.targetOutputMaxG <= domain.targetOutputMinG) {
        reason = "maximum target output must exceed minimum target output";
        return false;
    }
    reason = "";
    return true;
}

bool validateRecommendationTargets(RecommendationTargets const &targets, RecipeDomain const &domain, std::string &reason) {
    if (!validateRecipeDomain(domain, reason)) {
        return false;
    }
    const float values[] = {targets.nextDoseG, targets.targetYieldG, targets.targetRatio};
    for (float value : values) {
        if (!std::isfinite(value) || value <= 0.0f) {
            reason = "recommendation targets must be positive and finite";
            return false;
        }
    }
    if (targets.nextDoseG < domain.doseMinG || targets.nextDoseG > domain.doseMaxG) {
        reason = "recommended dose is outside the configured recipe domain";
        return false;
    }
    if (targets.targetYieldG < domain.targetOutputMinG || targets.targetYieldG > domain.targetOutputMaxG) {
        reason = "recommended yield is outside the configured recipe domain";
        return false;
    }
    if (!std::isfinite(targets.grindDeltaStepsFromCurrent) ||
        std::fabs(targets.grindDeltaStepsFromCurrent) > RECIPE_DOMAIN_GRIND_RADIUS_MAX_STEPS) {
        reason = "recommended grind change is outside the integrity envelope";
        return false;
    }
    const float derivedRatio = targets.targetYieldG / targets.nextDoseG;
    const float ratioTolerance = 0.001f * std::max(1.0f, std::fabs(derivedRatio));
    if (std::fabs(derivedRatio - targets.targetRatio) > ratioTolerance) {
        reason = "recommended ratio does not match dose and yield";
        return false;
    }
    reason = "";
    return true;
}

bool rebaseRecommendationGrind(Recommendation &recommendation, GrinderSnapshot const &activeGrinder,
                               RecipeDomain const &domain, std::string &reason) {
    if (!validateRecipeDomain(domain, reason)) {
        return false;
    }
    const float projectedRelativeStep = recommendation.projectedRelativeStepFromReference;
    if (!std::isfinite(projectedRelativeStep) || std::fabs(projectedRelativeStep) > domain.grindRadiusSteps ||
        std::fabs(projectedRelativeStep) > 10000.0f) {
        reason = "recommended grind setting is outside the configured recipe domain";
        return false;
    }

    std::optional<float> activeRelative = activeGrinder.relativeStepsFromReference;
    if (activeGrinder.currentAbsoluteStep.has_value() && std::isfinite(*activeGrinder.currentAbsoluteStep) &&
        activeGrinder.absoluteReferenceStep.has_value() && std::isfinite(*activeGrinder.absoluteReferenceStep)) {
        activeRelative = *activeGrinder.currentAbsoluteStep - *activeGrinder.absoluteReferenceStep;
    }
    if (!activeRelative.has_value() || !std::isfinite(*activeRelative)) {
        reason = "active grinder position is unavailable";
        return false;
    }

    const std::string stepDirection =
        (activeGrinder.stepDirection == "higher_is_coarser") ? "higher_is_coarser" : "higher_is_finer";
    const float directionSign = (stepDirection == "higher_is_coarser") ? -1.0f : 1.0f;

    recommendation.grindDeltaStepsFromCurrent = projectedRelativeStep - *activeRelative;
    if (!activeGrinder.calibrationMode.empty()) {
        recommendation.grinderCalibrationMode = activeGrinder.calibrationMode;
    }
    if (!activeGrinder.adjustmentMode.empty()) {
        recommendation.grinderAdjustmentMode = activeGrinder.adjustmentMode;
    }
    recommendation.stepDirection = stepDirection;
    if (!activeGrinder.referenceLabel.empty()) {
        recommendation.referenceLabel = activeGrinder.referenceLabel;
    }

    if (activeGrinder.micronsPerStep.has_value() && std::isfinite(*activeGrinder.micronsPerStep) &&
        *activeGrinder.micronsPerStep > 0.0f) {
        recommendation.micronsPerStep = *activeGrinder.micronsPerStep;
        const float micronScale = *activeGrinder.micronsPerStep * directionSign;
        recommendation.grindDeltaMicronsFromCurrent = recommendation.grindDeltaStepsFromCurrent * micronScale;
        recommendation.projectedRelativeMicronsFromReference = projectedRelativeStep * micronScale;
    } else {
        recommendation.micronsPerStep.reset();
        recommendation.grindDeltaMicronsFromCurrent = 0.0f;
        recommendation.projectedRelativeMicronsFromReference = 0.0f;
    }

    if (activeGrinder.currentAbsoluteStep.has_value() && std::isfinite(*activeGrinder.currentAbsoluteStep)) {
        const float absoluteReferenceStep =
            (activeGrinder.absoluteReferenceStep.has_value() && std::isfinite(*activeGrinder.absoluteReferenceStep))
                ? *activeGrinder.absoluteReferenceStep
                : (*activeGrinder.currentAbsoluteStep - *activeRelative);
        recommendation.currentAbsoluteStep = *activeGrinder.currentAbsoluteStep;
        recommendation.absoluteReferenceStep = absoluteReferenceStep;
        recommendation.projectedAbsoluteStep = absoluteReferenceStep + projectedRelativeStep;
    } else {
        recommendation.currentAbsoluteStep.reset();
        recommendation.absoluteReferenceStep.reset();
        recommendation.projectedAbsoluteStep.reset();
    }
    reason = "";
    return true;
}

bool computeIntendedGrinderPosition(Recommendation const &recommendation, GrinderSnapshot const &activeGrinder,
                                    GrinderSnapshot &outStaged) {
    outStaged = activeGrinder;
    // Zero-trust invariant: staging the intended manual grinder position for the UI
    // and prefill must never claim physical grinder movement was observed.
    outStaged.observed = false;

    const float rawProjectedRel = recommendation.projectedRelativeStepFromReference;
    if (!std::isfinite(rawProjectedRel) || std::fabs(rawProjectedRel) > 10000.0f) {
        return false;
    }

    std::optional<float> activeRelative = activeGrinder.relativeStepsFromReference;
    if (activeGrinder.currentAbsoluteStep.has_value() && std::isfinite(*activeGrinder.currentAbsoluteStep) &&
        activeGrinder.absoluteReferenceStep.has_value() && std::isfinite(*activeGrinder.absoluteReferenceStep)) {
        activeRelative = *activeGrinder.currentAbsoluteStep - *activeGrinder.absoluteReferenceStep;
    }
    const bool deltaNonZero =
        std::isfinite(recommendation.grindDeltaStepsFromCurrent) &&
        std::fabs(recommendation.grindDeltaStepsFromCurrent) >= 0.001f;
    const bool positionChanged =
        !activeRelative.has_value() || std::fabs(rawProjectedRel - *activeRelative) >= 0.001f;
    if (!deltaNonZero && !positionChanged) {
        return false;
    }

    const float projectedRelative = std::clamp(rawProjectedRel, -10000.0f, 10000.0f);
    outStaged.relativeStepsFromReference = projectedRelative;

    std::optional<float> projectedAbsolute;
    if (recommendation.projectedAbsoluteStep.has_value() && std::isfinite(*recommendation.projectedAbsoluteStep)) {
        projectedAbsolute = std::clamp(*recommendation.projectedAbsoluteStep, -10000.0f, 10000.0f);
    } else if (activeGrinder.absoluteReferenceStep.has_value() && std::isfinite(*activeGrinder.absoluteReferenceStep)) {
        projectedAbsolute = std::clamp(*activeGrinder.absoluteReferenceStep + projectedRelative, -10000.0f, 10000.0f);
    } else if (activeGrinder.currentAbsoluteStep.has_value() && std::isfinite(*activeGrinder.currentAbsoluteStep) &&
               activeRelative.has_value() && std::isfinite(*activeRelative)) {
        const float absRef = *activeGrinder.currentAbsoluteStep - *activeRelative;
        projectedAbsolute = std::clamp(absRef + projectedRelative, -10000.0f, 10000.0f);
    }

    if (projectedAbsolute.has_value()) {
        outStaged.currentAbsoluteStep = *projectedAbsolute;
        if (!outStaged.absoluteReferenceStep.has_value() || !std::isfinite(*outStaged.absoluteReferenceStep)) {
            outStaged.absoluteReferenceStep = *projectedAbsolute - projectedRelative;
        }
        outStaged.calibrationMode = "absolute_display_calibrated";
    } else if (outStaged.micronsPerStep.has_value() && std::isfinite(*outStaged.micronsPerStep) &&
               *outStaged.micronsPerStep > 0.0f) {
        outStaged.calibrationMode = "relative_calibrated";
    }
    return true;
}

namespace {

class DisabledProvider final : public OptimizerProvider {
  public:
    bool available(OptimizerTransportPort const *) const override { return false; }
    bool usesOffBoardTransport(OptimizerTransportPort const *) const override { return false; }
    const char *status(OptimizerTransportPort const *) const override { return "disabled"; }
    const char *summary(OptimizerTransportPort const *) const override { return "Auto Tuning disabled"; }
};

class OnBoardProvider final : public OptimizerProvider {
  public:
    bool available(OptimizerTransportPort const *) const override {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        return true;
#else
        return false;
#endif
    }
    bool usesOffBoardTransport(OptimizerTransportPort const *) const override { return false; }
    const char *status(OptimizerTransportPort const *) const override {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        return "ready";
#else
        return "unavailable";
#endif
    }
    const char *summary(OptimizerTransportPort const *) const override {
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
        return "Using on-board EspressoRL (ESP32-S3)";
#else
        return "On-board optimizer is not implemented yet";
#endif
    }
};

class OffBoardProvider final : public OptimizerProvider {
  public:
    bool available(OptimizerTransportPort const *transport) const override {
        return transport != nullptr && transport->configured();
    }
    bool usesOffBoardTransport(OptimizerTransportPort const *transport) const override { return available(transport); }
    const char *status(OptimizerTransportPort const *transport) const override {
        if (!available(transport)) {
            return "waiting_for_transport";
        }
        return transport->connected() ? "ready" : "transport_offline";
    }
    const char *summary(OptimizerTransportPort const *transport) const override {
        if (!available(transport)) {
            return "Off-board provider needs an optimizer transport";
        }
        return transport->connected() ? "Using off-board EspressoRL" : "Off-board EspressoRL is waiting for its transport";
    }
};

DisabledProvider disabledProvider;
OnBoardProvider onBoardProvider;
OffBoardProvider offBoardProvider;

} // namespace

std::string normalizeProviderMode(std::string_view mode) {
    while (!mode.empty() && std::isspace(static_cast<unsigned char>(mode.front()))) {
        mode.remove_prefix(1);
    }
    while (!mode.empty() && std::isspace(static_cast<unsigned char>(mode.back()))) {
        mode.remove_suffix(1);
    }
    return providerModeKey(providerModeFromKey(mode).value_or(ProviderMode::Disabled));
}

std::optional<ProviderMode> providerModeFromKey(std::string_view mode) {
    if (mode == PROVIDER_DISABLED) {
        return ProviderMode::Disabled;
    }
    if (mode == PROVIDER_ON_BOARD) {
        return ProviderMode::OnBoard;
    }
    if (mode == PROVIDER_OFF_BOARD) {
        return ProviderMode::OffBoard;
    }
    return std::nullopt;
}

const char *providerModeKey(ProviderMode mode) {
    switch (mode) {
    case ProviderMode::OnBoard:
        return PROVIDER_ON_BOARD;
    case ProviderMode::OffBoard:
        return PROVIDER_OFF_BOARD;
    case ProviderMode::Disabled:
    default:
        return PROVIDER_DISABLED;
    }
}

OptimizerProvider const &selectedProvider(ProviderMode mode) {
    if (mode == ProviderMode::OnBoard) {
        return onBoardProvider;
    }
    if (mode == ProviderMode::OffBoard) {
        return offBoardProvider;
    }
    return disabledProvider;
}

Router::Router(OptimizerConfiguration configuration, OptimizerTransportPort const *transport)
    : configuration(std::move(configuration)), transport(transport) {}

OptimizerProvider const &Router::provider() const { return selectedProvider(configuration.providerMode); }

bool Router::enabled() const { return configuration.autoTuningEnabled && configuration.providerMode != ProviderMode::Disabled; }

bool Router::providerAvailable() const { return enabled() && provider().available(transport); }

bool Router::optimizationActive() const {
    return providerAvailable() && configuration.localOptimizationEnabled && !configuration.optimizationPaused &&
           configuration.beanContextSelected;
}

bool Router::liveAssistOnlyActive() const {
    return (useOnBoardOptimizer() || routeOffBoardTransport()) && configuration.liveAssistEnabled &&
           !optimizationActive();
}

bool Router::tasteLearningActive() const {
    return optimizationActive() ||
           (liveAssistOnlyActive() && configuration.beanContextSelected && configuration.tasteLearningEnabled);
}

bool Router::routeOffBoardTransport() const { return enabled() && provider().usesOffBoardTransport(transport); }

bool Router::useOnBoardOptimizer() const {
    return enabled() && configuration.providerMode == ProviderMode::OnBoard && providerAvailable();
}

bool Router::acceptOffBoardStatus() const { return routeOffBoardTransport(); }

bool Router::acceptOptimizerStatus() const { return routeOffBoardTransport() || useOnBoardOptimizer(); }

bool Router::acceptActionableRecommendations() const { return optimizationActive(); }

bool Router::acceptPreferenceFeedback() const { return tasteLearningActive(); }

bool Router::acceptUserCommands() const { return enabled(); }

const char *Router::providerStatus() const { return enabled() ? provider().status(transport) : "disabled"; }

const char *Router::providerSummary() const {
    return enabled() ? provider().summary(transport) : disabledProvider.summary(transport);
}

} // namespace AutoTuning
