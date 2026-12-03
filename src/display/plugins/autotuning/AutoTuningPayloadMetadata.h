#ifndef AUTOTUNINGPAYLOADMETADATA_H
#define AUTOTUNINGPAYLOADMETADATA_H

#include <ArduinoJson.h>
#include <display/core/AutoTuningModels.h>
#include <string>

class Controller;
class Settings;

namespace AutoTuningPayloadMetadata {
void captureRecipe(Controller *controller, AutoTuning::RecipeSnapshot &recipe);
void captureProfile(Controller *controller, AutoTuning::ProfileSnapshot &profile);
void addRecipe(Controller *controller, JsonDocument &doc);
void addProfile(Controller *controller, JsonDocument &doc);
bool loadActiveGrinder(Settings const &settings, AutoTuning::GrinderSnapshot &outGrinder);
bool rebaseRecommendationGrindProjection(Settings const &settings, AutoTuning::Recommendation &recommendation,
                                         std::string &reason);
// Stages the accepted recommendation's intended manual grinder position in Settings
// for UI display and next-shot prefill. Never marks physical movement as observed.
bool stageIntendedGrinderPosition(Settings &settings, AutoTuning::Recommendation const &recommendation);
void persistRecommendationView(Settings &settings, AutoTuning::Recommendation const &recommendation);
void clearSavedRecommendationViewIfMatches(Settings &settings, std::string const &recommendationId);
} // namespace AutoTuningPayloadMetadata

#endif // AUTOTUNINGPAYLOADMETADATA_H
