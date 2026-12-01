#pragma once

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <atomic>
#include <cstdint>
#include <display/core/AutoTuningPorts.h>
#include <display/core/Plugin.h>
#include <display/plugins/community/CommunityUploadQueue.h>
#include <mutex>

// On-board N16R8 direct Supabase community upload + verified ETP1 community prior sync.
// Runs over pinned HTTPS from a transient idle-only 8 KB worker task (0 B permanent task stack).
// Off-board builds deliver shots directly to the EspressoRL container over MQTT and do not compile this plugin.
class CommunityUploadPlugin : public Plugin, public AutoTuning::CommunityUploadPort {
  public:
    void setup(Controller *controller, PluginManager *pluginManager) override;
    void loop() override;

    // AutoTuning::CommunityUploadPort
    bool enqueueShot(AutoTuning::ShotRecord const &shot) override;
    bool enqueueComparison(AutoTuning::PreferenceFeedback const &feedback,
                           AutoTuning::CommunityComparisonContext const &context) override;
    bool enqueueRecommendation(AutoTuning::Recommendation const &recommendation) override;
    bool patchShotCorrection(AutoTuning::ShotCorrection const &correction) override;
    void requestSync() override;

  private:
    struct DirectStatusSnapshot {
        bool requested = false;
        bool effective = false;
        bool configured = false;
        bool storageAvailable = false;
        int pendingCount = 0;
        int failedCount = 0;
        int rejectedCount = 0;
        String status;
        String summary;
    };

    bool isOnBoardSelected() const;
    bool isDirectUploadEnabled() const;
    bool shouldAbortSync() const;
    static bool abortCheckBridge(void *ctx);
    static void cloudSyncTask(void *argument);
    void runDirectSyncPass();
    bool finalizePayloadForInstall(const String &installId, const String &recordType, const String &recordId,
                                   String &payloadJson, String &errorOut) const;
    bool writePriorAtomically(const std::uint8_t *bytes, std::size_t len) const;
    bool refreshDirectStatus(const String &statusOverride = "", const String &summaryOverride = "",
                             bool nonBlocking = false);
    void publishDirectStatus();

    Controller *controller = nullptr;
    PluginManager *pluginManager = nullptr;
    CommunityUploadQueue backlog;
    std::atomic<bool> syncTaskRunning_{false};
    std::atomic<bool> otaBusy_{false};
    std::atomic<bool> syncRequested_{false};
    std::atomic<bool> statusPublishRequested_{false};
    std::atomic<bool> hasWorkHint_{false};
    std::atomic<std::uint32_t> nextSyncAllowedMs_{0};
    std::atomic<std::int64_t> lastPriorCheckEpoch_{0};
    std::atomic<std::int64_t> nextPriorRetryEpoch_{0};
    std::uint32_t bootMs_ = 0;
    std::uint32_t lastIdlePollMs_ = 0;
    std::uint32_t lastStatusPublishMs_ = 0;
    std::uint32_t lastStatusAttemptMs_ = 0;
    mutable std::mutex statusMutex_;
    DirectStatusSnapshot cachedStatus_{};
    String lastAuthOrSyncError_;
};

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
