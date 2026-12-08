#ifndef AUTOTUNINGPREFERENCEPLUGIN_H
#define AUTOTUNINGPREFERENCEPLUGIN_H

#ifndef GAGGIMATE_HEADLESS

#include "../core/Event.h"
#include "../core/Plugin.h"
#include <cstdint>
#include <deque>
#include <display/core/AutoTuningModels.h>
#include <lvgl.h>

enum class AutoTuningOverlayMode { NONE, DOSE_CONFIRMATION, PREFERENCE, RECOMMENDATION };

class AutoTuningPreferencePlugin : public Plugin {
  public:
    void setup(Controller *controller, PluginManager *pluginManager) override;
    void loop() override {}

    void selectPreference(const String &label);
    void selectDoseConfirmation(int selection);
    void useRecommendation();
    void ignoreRecommendation();
    void closeOverlay();

  private:
    void storeRecommendation(Event const &event);
    void showDoseConfirmationOverlay();
    void showPreferenceOverlay();
    void showRecommendationOverlay();
    bool activateDosePrompt(Event const &event);
    bool activatePreferencePrompt(Event const &event);
    void showNextPendingOverlay();
    bool autoTuningEnabled() const;
    bool preferenceLearningEnabled() const;
    bool shouldPromptRecommendation() const;
    void clearOverlay(bool clearShotContext);

    Controller *controller = nullptr;
    PluginManager *pluginManager = nullptr;
    lv_obj_t *overlay = nullptr;
    AutoTuningOverlayMode overlayMode = AutoTuningOverlayMode::NONE;

    String pendingShotId;
    std::uint32_t pendingPreferencePromptRevision = 0;
    String pendingDoseShotId;
    std::uint32_t pendingDosePromptRevision = 0;
    float pendingDoseTargetG = 0.0f;
    std::optional<float> pendingRecipeGrind;
    bool pendingRecipeAbsolute = false;
    bool editingRecipe = false;
    lv_obj_t *recipeGrindInput = nullptr;
    lv_obj_t *recipeDoseInput = nullptr;
    lv_obj_t *recipeKeyboard = nullptr;
    lv_obj_t *recipeError = nullptr;
    String pendingShotRecommendationId;
    String pendingPreferenceInstallId;
    String pendingPreferenceRunId;
    String pendingPreferenceAnchorShotId;
    std::optional<AutoTuning::PreferenceAnchorSummary> pendingPreferenceAnchor;
    String pendingPreferenceComparisonMode;
    AutoTuning::TasteGoal pendingPreferenceTasteGoal = AutoTuning::TasteGoal::balanced();
    String pendingPreferenceTasteGoalSummary = "Balanced";

    String pendingRecommendationId;
    String pendingRecommendationStatus;
    float pendingCurrentRelativeStepFromReference = 0.0f;
    float pendingProjectedRelativeStepFromReference = 0.0f;
    bool pendingHasCurrentAbsoluteStep = false;
    float pendingCurrentAbsoluteStep = 0.0f;
    bool pendingHasProjectedAbsoluteStep = false;
    float pendingProjectedAbsoluteStep = 0.0f;
    float pendingNextDoseG = 0.0f;
    float pendingTargetYieldG = 0.0f;
    float pendingTargetRatio = 0.0f;
    bool hasPendingRecommendation = false;
    std::deque<Event> pendingDosePrompts;
    std::deque<Event> pendingPreferencePrompts;
};

#endif // GAGGIMATE_HEADLESS
#endif // AUTOTUNINGPREFERENCEPLUGIN_H
