#include "AutoTuningPayloadMetadata.h"

#include "AutoTuningJsonCodec.h"
#include "AutoTuningTasteGoalJson.h"

#include <cmath>
#include <display/core/AutoTuning.h>
#include <display/core/Controller.h>
#include <display/core/ProfileManager.h>
#include <display/core/Settings.h>
#include <display/core/process/BrewProcess.h>
#include <display/models/profile.h>
#include <display/util/PsramAllocator.h>
#include <mutex>

namespace {

bool jsonNumber(JsonVariantConst value) {
    return !value.is<bool>() &&
           (value.is<int>() || value.is<long>() || value.is<long long>() || value.is<float>() || value.is<double>());
}

bool finiteNumber(JsonVariantConst value) { return jsonNumber(value) && std::isfinite(value.as<double>()); }

bool positiveFiniteNumber(JsonVariantConst value) { return finiteNumber(value) && value.as<double>() > 0.0; }

String normalizedStepDirection(JsonVariantConst value) {
    String direction = value.as<String>();
    direction.trim();
    return direction == "higher_is_coarser" ? direction : "higher_is_finer";
}

String normalizedGrinderAdjustmentMode(JsonVariantConst value) {
    String mode = value.as<String>();
    mode.trim();
    return mode == "stepless" ? mode : "stepped";
}

JsonObjectConst findContext(JsonArrayConst contexts, const String &contextId) {
    for (JsonObjectConst context : contexts) {
        if (context["id"].as<String>() == contextId) {
            return context;
        }
    }
    return JsonObjectConst();
}

String grinderCalibrationMode(JsonObjectConst context) {
    String mode = context["grinder_calibration_mode"].as<String>();
    if (mode == "absolute_display_calibrated" || mode == "relative_calibrated" || mode == "uncalibrated") {
        return mode;
    }
    if (positiveFiniteNumber(context["microns_per_step"])) {
        return finiteNumber(context["current_absolute_step"]) && finiteNumber(context["absolute_reference_step"])
                   ? "absolute_display_calibrated"
                   : "relative_calibrated";
    }
    return "uncalibrated";
}

void optionalFloat(JsonDocument &document, const char *key, std::optional<float> value) {
    if (value.has_value()) {
        document[key] = *value;
    }
}

} // namespace

namespace AutoTuningPayloadMetadata {

void captureRecipe(Controller *controller, AutoTuning::RecipeSnapshot &recipe) {
    recipe = AutoTuning::RecipeSnapshot{};
    if (!controller) {
        return;
    }

    Settings const &settings = controller->getSettings();
    const float dose = static_cast<float>(settings.getTargetGrindVolume());
    const float targetYield =
        controller->getProfileManager() ? controller->getProfileManager()->getSelectedProfile().getTotalVolume() : 0.0f;
    const String grinderId = settings.getRLGrinderContextId();
    const String grinderName = settings.getRLGrinderContextName();

    recipe.beanContextId = settings.getRLBeanContextId().c_str();
    recipe.beanContextName = settings.getRLBeanContextName().c_str();
    AutoTuning::activeTasteGoal(settings, recipe.tasteGoal);
    recipe.grinder.contextId = grinderId.c_str();
    recipe.grinder.contextName = grinderName.c_str();
    if (std::isfinite(dose) && dose > 0.0f) {
        recipe.doseTargetG = dose;
    }
    if (std::isfinite(targetYield) && targetYield > 0.0f) {
        recipe.targetYieldG = targetYield;
    }
    if (recipe.doseTargetG.has_value() && recipe.targetYieldG.has_value()) {
        recipe.targetRatio = targetYield / dose;
    }
    if (grinderId.isEmpty()) {
        return;
    }

    JsonDocument contextsDoc(&psramAllocator);
    if (deserializeJson(contextsDoc, settings.getRLGrinderContextsJson()) || !contextsDoc.is<JsonArray>()) {
        return;
    }
    JsonObjectConst context = findContext(contextsDoc.as<JsonArrayConst>(), grinderId);
    if (context.isNull()) {
        return;
    }

    AutoTuning::GrinderSnapshot &grinder = recipe.grinder;
    grinder.calibrationMode = grinderCalibrationMode(context).c_str();
    grinder.stepDirection = normalizedStepDirection(context["step_direction"]).c_str();
    grinder.adjustmentMode = normalizedGrinderAdjustmentMode(context["grinder_adjustment_mode"]).c_str();
    grinder.referenceLabel = context["reference_label"].as<String>().c_str();
    if (!positiveFiniteNumber(context["microns_per_step"])) {
        return;
    }

    const float micronsPerStep = context["microns_per_step"].as<float>();
    const float directionSign = grinder.stepDirection == "higher_is_finer" ? 1.0f : -1.0f;
    std::optional<float> relativeSteps;
    if (finiteNumber(context["current_relative_step"])) {
        relativeSteps = context["current_relative_step"].as<float>();
    }
    if (finiteNumber(context["current_absolute_step"]) && finiteNumber(context["absolute_reference_step"])) {
        grinder.currentAbsoluteStep = context["current_absolute_step"].as<float>();
        grinder.absoluteReferenceStep = context["absolute_reference_step"].as<float>();
        relativeSteps = *grinder.currentAbsoluteStep - *grinder.absoluteReferenceStep;
    }
    grinder.micronsPerStep = micronsPerStep;
    if (relativeSteps.has_value()) {
        grinder.relativeStepsFromReference = *relativeSteps;
        grinder.relativeMicronsFromReference = *relativeSteps * micronsPerStep * directionSign;
    }
    grinder.observed = grinder.relativeStepsFromReference.has_value() ||
                       (grinder.currentAbsoluteStep.has_value() && grinder.absoluteReferenceStep.has_value());
}

void captureProfile(Controller *controller, AutoTuning::ProfileSnapshot &snapshot) {
    snapshot = AutoTuning::ProfileSnapshot{};
    if (!controller) {
        return;
    }

    std::lock_guard<std::recursive_mutex> guard(controller->getProcessLock());
    const Profile *profile = nullptr;
    Process *lastProcess = controller->getLastProcess();
    if (lastProcess && lastProcess->getType() == MODE_BREW) {
        profile = &static_cast<BrewProcess *>(lastProcess)->profile;
    } else if (controller->getProfileManager()) {
        profile = &controller->getProfileManager()->getSelectedProfile();
    }
    if (!profile) {
        return;
    }
    snapshot.id = profile->id.c_str();
    snapshot.label = profile->label.c_str();
    snapshot.type = profile->type.c_str();
    snapshot.phaseCount = profile->phases.size();
    snapshot.temperatureC = profile->temperature;
    snapshot.available = true;
}

void addRecipe(Controller *controller, JsonDocument &document) {
    AutoTuning::RecipeSnapshot recipe;
    captureRecipe(controller, recipe);
    document["bean_context_id"] = recipe.beanContextId.c_str();
    document["bean_context_name"] = recipe.beanContextName.c_str();
    AutoTuning::writeTasteGoal(recipe.tasteGoal, document["taste_goal"].to<JsonObject>());
    if (!recipe.grinder.contextId.empty()) {
        document["grinder_context_id"] = recipe.grinder.contextId.c_str();
    }
    if (!recipe.grinder.contextName.empty()) {
        document["grinder_context_name"] = recipe.grinder.contextName.c_str();
    }
    optionalFloat(document, "dose_in_g", recipe.doseTargetG);
    optionalFloat(document, "target_yield_g", recipe.targetYieldG);
    optionalFloat(document, "target_ratio", recipe.targetRatio);

    AutoTuning::GrinderSnapshot const &grinder = recipe.grinder;
    if (grinder.contextId.empty()) {
        return;
    }
    document["grinder_calibration_mode"] = grinder.calibrationMode.c_str();
    document["step_direction"] = grinder.stepDirection.c_str();
    document["grinder_adjustment_mode"] = grinder.adjustmentMode.c_str();
    document["reference_label"] = grinder.referenceLabel.c_str();
    optionalFloat(document, "microns_per_step", grinder.micronsPerStep);
    optionalFloat(document, "current_absolute_step", grinder.currentAbsoluteStep);
    optionalFloat(document, "absolute_reference_step", grinder.absoluteReferenceStep);
    optionalFloat(document, "relative_grind_steps_from_reference", grinder.relativeStepsFromReference);
    optionalFloat(document, "relative_grind_um_from_reference", grinder.relativeMicronsFromReference);
}

void addProfile(Controller *controller, JsonDocument &document) {
    AutoTuning::ProfileSnapshot profile;
    captureProfile(controller, profile);
    if (!profile.available) {
        return;
    }
    document["profile_id"] = profile.id.c_str();
    document["profile_label"] = profile.label.c_str();
    document["profile_type"] = profile.type.c_str();
    document["profile_phase_count"] = profile.phaseCount;
    document["profile_temperature_c"] = profile.temperatureC;
}

bool loadActiveGrinder(Settings const &settings, AutoTuning::GrinderSnapshot &outGrinder) {
    outGrinder = AutoTuning::GrinderSnapshot{};
    const String grinderId = settings.getRLGrinderContextId();
    if (grinderId.isEmpty()) {
        return false;
    }
    JsonDocument contextsDoc(&psramAllocator);
    if (deserializeJson(contextsDoc, settings.getRLGrinderContextsJson()) || !contextsDoc.is<JsonArrayConst>()) {
        return false;
    }
    JsonObjectConst context = findContext(contextsDoc.as<JsonArrayConst>(), grinderId);
    if (context.isNull()) {
        return false;
    }

    outGrinder.contextId = grinderId.c_str();
    outGrinder.contextName = settings.getRLGrinderContextName().c_str();
    outGrinder.calibrationMode = grinderCalibrationMode(context).c_str();
    outGrinder.stepDirection = normalizedStepDirection(context["step_direction"]).c_str();
    outGrinder.adjustmentMode = normalizedGrinderAdjustmentMode(context["grinder_adjustment_mode"]).c_str();
    outGrinder.referenceLabel = context["reference_label"].as<String>().c_str();

    if (finiteNumber(context["current_absolute_step"])) {
        outGrinder.currentAbsoluteStep = context["current_absolute_step"].as<float>();
    }
    if (finiteNumber(context["absolute_reference_step"])) {
        outGrinder.absoluteReferenceStep = context["absolute_reference_step"].as<float>();
    }
    if (outGrinder.currentAbsoluteStep.has_value() && outGrinder.absoluteReferenceStep.has_value()) {
        outGrinder.relativeStepsFromReference = *outGrinder.currentAbsoluteStep - *outGrinder.absoluteReferenceStep;
    } else if (finiteNumber(context["current_relative_step"])) {
        outGrinder.relativeStepsFromReference = context["current_relative_step"].as<float>();
    }
    if (positiveFiniteNumber(context["microns_per_step"])) {
        outGrinder.micronsPerStep = context["microns_per_step"].as<float>();
        if (outGrinder.relativeStepsFromReference.has_value()) {
            const float directionSign = (outGrinder.stepDirection == "higher_is_coarser") ? -1.0f : 1.0f;
            outGrinder.relativeMicronsFromReference =
                (*outGrinder.relativeStepsFromReference) * (*outGrinder.micronsPerStep) * directionSign;
        }
    }
    outGrinder.observed = false;
    return true;
}

bool rebaseRecommendationGrindProjection(Settings const &settings, AutoTuning::Recommendation &recommendation,
                                         std::string &reason) {
    AutoTuning::GrinderSnapshot active;
    if (!loadActiveGrinder(settings, active)) {
        reason = "active grinder position is unavailable";
        return false;
    }
    return AutoTuning::rebaseRecommendationGrind(recommendation, active, settings.getRLRecipeDomain(), reason);
}

bool stageIntendedGrinderPosition(Settings &settings, AutoTuning::Recommendation const &recommendation) {
    const String activeContextId = settings.getRLGrinderContextId();
    if (activeContextId.isEmpty()) {
        return false;
    }
    AutoTuning::GrinderSnapshot active;
    if (!loadActiveGrinder(settings, active)) {
        return false;
    }
    AutoTuning::GrinderSnapshot staged;
    if (!AutoTuning::computeIntendedGrinderPosition(recommendation, active, staged) ||
        !staged.relativeStepsFromReference.has_value()) {
        return false;
    }

    JsonDocument contextsDoc(&psramAllocator);
    if (deserializeJson(contextsDoc, settings.getRLGrinderContextsJson()) || !contextsDoc.is<JsonArray>()) {
        return false;
    }
    JsonObject activeContext;
    for (JsonObject context : contextsDoc.as<JsonArray>()) {
        if (context["id"].as<String>() == activeContextId) {
            activeContext = context;
            break;
        }
    }
    if (activeContext.isNull()) {
        return false;
    }

    activeContext["current_relative_step"] = *staged.relativeStepsFromReference;
    if (staged.currentAbsoluteStep.has_value()) {
        activeContext["current_absolute_step"] = *staged.currentAbsoluteStep;
        if (!finiteNumber(activeContext["absolute_reference_step"]) && staged.absoluteReferenceStep.has_value()) {
            activeContext["absolute_reference_step"] = *staged.absoluteReferenceStep;
        }
        activeContext["grinder_calibration_mode"] = "absolute_display_calibrated";
    } else if (positiveFiniteNumber(activeContext["microns_per_step"])) {
        activeContext["grinder_calibration_mode"] = "relative_calibrated";
    }

    String contextsJson;
    serializeJson(contextsDoc, contextsJson);
    settings.setRLGrinderContextsJson(contextsJson);
    return true;
}

void persistRecommendationView(Settings &settings, AutoTuning::Recommendation const &recommendation) {
    JsonDocument view(&psramAllocator);
    if (!AutoTuningJsonCodec::writeRecommendation(recommendation, view)) {
        return;
    }
    view["updated_at"] = recommendation.createdAt;
    view["shown_count"] = 0;
    for (const char *key : {"accepted_at", "ignored_at", "edited_at", "used_at", "superseded_at",
                            "apply_acknowledged_at", "apply_status", "apply_error", "reason"}) {
        view.remove(key);
    }
    String json;
    serializeJson(view, json);
    if (json.length() > 4096) {
        return;
    }
    if (json != settings.getRLSavedRecommendationJson()) {
        settings.setRLSavedRecommendationJson(json);
    }
}

void clearSavedRecommendationViewIfMatches(Settings &settings, std::string const &recommendationId) {
    const String saved = settings.getRLSavedRecommendationJson();
    if (saved.isEmpty()) {
        return;
    }
    if (recommendationId.empty()) {
        settings.setRLSavedRecommendationJson("");
        return;
    }
    JsonDocument doc(&psramAllocator);
    if (deserializeJson(doc, saved) || !doc.is<JsonObject>() ||
        doc["recommendation_id"].as<String>() == recommendationId.c_str()) {
        settings.setRLSavedRecommendationJson("");
    }
}

} // namespace AutoTuningPayloadMetadata
