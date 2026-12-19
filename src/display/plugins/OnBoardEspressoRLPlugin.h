#ifndef ONBOARDESPRESSORLPLUGIN_H
#define ONBOARDESPRESSORLPLUGIN_H

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <Arduino.h>
#include <OnBoardOptimizationMode.h>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <display/core/AutoTuningPorts.h>
#include <display/core/Event.h>
#include <display/core/Plugin.h>
#include <display/util/PsramStlAllocator.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/// On-board EspressoRL adapter for ESP32-S3 N16R8:
/// - Inner loop: 4 Hz closed-loop Recurrent NEUBAY RL Actor (`v6_deepsets`, `/rll/actor.bin`)
///   conditioned on Distance-Gated H3 Preference History (`/rll/h3.bin`) and equipped BrewStylePrior.
/// - Outer loop: 2D `[grind, dose]` Gauss-Hermite VI CPBO (with mandatory 3D static-profile BO fallback),
///   safe per-shot trust-region step caps, and Shot-1 PiBO monotonic hydraulic prior.
/// - Defaults to Shadow Mode (evaluates & logs 4 Hz RL proposals without actuating pump setpoints until armed).
/// - All model weights and CPBO workspaces reside in 8 MB PSRAM via makePsramUnique (zero internal SRAM bloat).
/// - Between-shot CPBO fits run on Core 1 at low priority with a 20 ms cooperative YieldCallback.
class OnBoardEspressoRLPlugin : public Plugin, public AutoTuning::OnBoardOptimizerPort {
  public:
    OnBoardEspressoRLPlugin();
    ~OnBoardEspressoRLPlugin() override;

    void setup(Controller *controller, PluginManager *pluginManager) override;
    void loop() override;

    // AutoTuning::OnBoardOptimizerPort
    bool ready() const override { return workspaceReady_.load(std::memory_order_acquire); }
    bool shadowModeOnly() const override { return shadowModeOnly_.load(std::memory_order_acquire); }
    void setShadowModeOnly(bool shadowOnly) override;
    bool shadowLoggingEnabled() const override { return shadowLoggingEnabled_.load(std::memory_order_acquire); }
    void setShadowLoggingEnabled(bool enabled) override {
        shadowLoggingEnabled_.store(enabled, std::memory_order_release);
    }
    std::uint8_t controlMode() const override { return static_cast<std::uint8_t>(effectiveControlMode()); }
    bool resetActiveSplineDelta() override { return false; }
    bool installNeuralModelOverride(const char *kind, const std::uint8_t *bytes, std::size_t len,
                                    std::string &errorOut) override;
    bool clearNeuralModelOverride(const char *kind, std::string &errorOut) override;
    AutoTuning::OnBoardRuntimeTelemetry runtimeTelemetry() const override;
    AutoTuning::ShotSubmissionResult submitShot(AutoTuning::ShotRecord const &shot,
                                                AutoTuning::ShotDeliveryAttempt const &attempt) override;
    bool submitHydraulicShot(AutoTuning::ShotRecord const &shot) override;
    bool onLiveShotStarted(AutoTuning::LiveShotStarted const &event) override;
    bool onLiveShotSample(AutoTuning::LiveShotSample const &event) override;
    bool onLiveShotEnded(AutoTuning::LiveShotEnded const &event) override;

  private:
    struct Workspace;

    enum class WorkKind : uint8_t {
        LoadPersistedState,
        ReloadModels,
        InstallModelOverride,
        ClearModelOverride,
        IngestShot,
        ProcessPreference,
        ProposeExploration,
        PersistState,
        ResetContext,
        RefreshStatus,
    };

    struct PendingModelOverride {
        std::string kind; // "actor" or "h3"
        std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> bytes;
    };

    struct PendingShotWork {
        std::string shotId;
        std::string machineId;
        std::string contextKey;
        std::string beanContextId;
        std::string grinderContextId;
        std::string profileId;
        std::string profileLabel;
        std::string rawProfileHash;
        AutoTuning::TasteGoal tasteGoal = AutoTuning::TasteGoal::balanced();
        std::uint32_t recordRevision = 1;
        AutoTuning::Timestamp timestamp = 0;
        float relativeGrindSteps = 0.0f;
        float hydraulicGrindSteps = 0.0f; // Canonical sign: positive = finer / higher resistance
        bool higherIsCoarser = false;
        std::optional<float> micronsPerStep;
        float doseG = 18.0f;
        float targetYieldG = 36.0f;
        float beverageOutG = 0.0f;
        float shotTimeS = 0.0f;
        bool hasUsableDose = false;
        bool localOptimizationEnabled = true;
        bool tasteLearningOnly = false;
        bool excludeFromOptimization = false;
        bool hydraulicOnly = false;
        bool hasAppliedTargetRatio = false;
        float appliedTargetRatio = 2.0f;
        bool hasAppliedMaxPressureBar = false;
        float appliedMaxPressureBar = 9.0f;
        std::vector<AutoTuning::ShotSample, PsramStlAllocator<AutoTuning::ShotSample>> samples;
    };

    struct WorkItem {
        WorkKind kind = WorkKind::RefreshStatus;
        std::unique_ptr<PendingShotWork, PsramDeleter<PendingShotWork>> shot;
        std::unique_ptr<AutoTuning::PreferenceFeedback, PsramDeleter<AutoTuning::PreferenceFeedback>> preference;
        std::unique_ptr<PendingModelOverride, PsramDeleter<PendingModelOverride>> modelOverride;
        std::string clearModelKind;
        std::string explorationSourceShotId;
    };

    static void workerTaskEntry(void *arg);
    void workerLoop();
    void processWorkItem(WorkItem &item);
    void handleIngestShot(PendingShotWork const &shot);
    void handleProcessPreference(AutoTuning::PreferenceFeedback const &feedback);
    bool runUnifiedOuterStepAndPublish(const std::string &sourceShotId, const char *reasonSuffix,
                                       bool onlyIfNoActiveRec, bool allowHardwareMoves);
    bool proposeExplorationFallback(const std::string &sourceShotId, const char *reasonSuffix, bool onlyIfNoActiveRec);
    void maybeBackfillInitialRecommendation();
    void syncCachedTelemetryLocked();
    bool applyLatestRecommendation(const std::string &recommendationId);
    bool ignoreLatestRecommendation(const std::string &recommendationId);
    void handleStopBest(Event &event);
    void handleAutoConverged();
    void handleClearTasteHistory();
    void handleResumeExploration(Event &event);
    void loadPersistedState();
    void loadNeuralModels();
    void handleInstallModelOverride(PendingModelOverride const &overrideData);
    void handleClearModelOverride(std::string const &kind);
    bool savePersistedState();
    void clearPersistedState();
    void updateAdaptiveFallbackProfileIfApplicable(PendingShotWork const &shot);
    void publishLiveTelemetryEvent(const AutoTuning::OnBoardRuntimeTelemetry &t);
    void publishStatusEvent();
    void queueMainThreadEvent(Event event);
    void drainMainThreadEvents();
    bool enqueueWork(WorkItem item);
    bool isOnBoardSelected() const;
    bool isLiveRlEvaluationEnabled() const {
        return !shadowModeOnly_.load(std::memory_order_acquire) ||
               shadowLoggingEnabled_.load(std::memory_order_acquire);
    }
    OnBoardOpt::ControlMode effectiveControlMode() const {
        return OnBoardOpt::deriveEffectiveControlMode(modelsLoaded_.load(std::memory_order_acquire),
                                                      shadowModeOnly_.load(std::memory_order_acquire));
    }
    std::string activeContextKey() const;
    std::string machineId() const;

    Controller *controller_ = nullptr;
    PluginManager *pluginManager_ = nullptr;

    std::unique_ptr<Workspace, PsramDeleter<Workspace>> workspace_;
    mutable std::mutex workspaceMutex_;
    mutable std::mutex telemetryMutex_;
    AutoTuning::OnBoardRuntimeTelemetry cachedTelemetry_{};
    std::mutex workQueueMutex_;
    std::deque<WorkItem> workQueue_;
    std::mutex mainEventMutex_;
    std::deque<Event> mainThreadEvents_;

    TaskHandle_t workerTaskHandle_ = nullptr;
    std::atomic<bool> workspaceReady_{false};
    std::atomic<bool> brewActive_{false};
    std::atomic<bool> otaActive_{false};
    std::atomic<bool> shadowModeOnly_{true};       // Safe default: Live Assist OFF until explicitly armed.
    std::atomic<bool> shadowLoggingEnabled_{true}; // Default ON: quiet 4 Hz shadow evaluation/logging while Live Assist is OFF.
    std::atomic<bool> persistenceAvailable_{false};
    std::atomic<bool> persistedStateLoaded_{false};
    std::atomic<bool> modelsLoaded_{false}; // True only when both Actor and H3 pass zero-trust verification.
    std::atomic<bool> actorOverrideInstalled_{false};
    std::atomic<bool> h3OverrideInstalled_{false};
    std::atomic<std::uint32_t> activeActorBytes_{0};
    std::atomic<std::uint32_t> activeH3Bytes_{0};

    // Active live-shot state captured at brew start.
    float liveDoseG_ = 18.0f;
    float liveTargetYieldG_ = 36.0f;
    float livePrevPressureTargetBar_ = 1.0f;
    float livePrevFlowTargetMlS_ = 4.0f;
    float livePrevYieldStopG_ = 36.0f;
    std::uint8_t livePrevPumpMode_ = 1u; // 1=PRESSURE, 2=FLOW
    bool liveValveLatchStarted_ = false;
    bool liveIsAdaptiveProfile_ = false;
    bool liveUseFullEnvelope_ = false;
    bool liveHasTightYieldCorridor_ = false;
    float liveYieldMinMult_ = -1.0f;
    float liveYieldMaxMult_ = -1.0f;
    std::uint32_t liveSampleCount_ = 0;
    float maxLiveWeightG_ = 0.0f;
    std::string currentLiveShotId_;
    std::string liveAppliedShotId_;
    float liveAppliedTargetRatio_ = 2.0f;
    float liveAppliedMaxPressureBar_ = 9.0f;
    bool liveAppliedEnvelopeConfirmed_ = false;
    std::uint32_t lastStatusPublishMs_ = 0;
};

extern OnBoardEspressoRLPlugin OnBoardEspressoRL;

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
#endif // ONBOARDESPRESSORLPLUGIN_H
