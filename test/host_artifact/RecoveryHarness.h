#pragma once

#include <display/core/AutoTuningPorts.h>
#include <display/core/EpochTime.h>
#include <display/plugins/autotuning/AutoTuningJsonCodec.h>
#include <display/plugins/autotuning/local/CompletedShotArtifactStore.h>
#include <display/plugins/autotuning/local/LocalAutoTuningFiles.h>
#include <display/plugins/autotuning/local/LocalAutoTuningSummaryStore.h>
#include <display/util/PsramAllocator.h>
#include <display/util/PsramStlAllocator.h>
#include <algorithm>
#include <deque>
#include <mutex>
#include <vector>

// Exercise the device's recovery and prompt completion methods with real stores and a fake controller.
class LocalAutoTuningStorePlugin {
  public:
    struct CompletionNotice {
        String shotId;
        AutoTuning::ShotCompletion completion;
        std::uint32_t promptRevision = 0;
    };
    struct ClaimablePrompt {
        String shotId;
        std::uint32_t revision = 0;
        bool claimed = false;
    };
    struct Controller {
        AutoTuning::CompletedShotProjectionPort *projection = nullptr;
        AutoTuning::CompletedShotProjectionPort *getCompletedShotProjection() const { return projection; }
    } machine;
    Controller *controller = &machine;
    CompletedShotArtifactStore artifactStore;
    std::deque<CompletionNotice> completionNotices;
    std::vector<String> queuedCompletionShotIds;
    std::vector<ClaimablePrompt> claimablePrompts;
    bool recoverCommittedArtifacts();
    bool prepareShotComplete(const String &shotId, JsonDocument &envelope);

  private:
    struct ContextStore {
        bool begin() const { return true; }
    } contextStore;
    LocalAutoTuningSummaryStore summaryStore;
    std::recursive_mutex storeMutex;
    std::mutex workMutex;
    bool artifactStoreReady = false;

    bool ensureDirectories();
    bool saveReplaySnapshot(AutoTuning::CompletedShotArtifact const &artifact);
    bool loadReplaySnapshot(const String &shotId, JsonDocument &out) const;
    bool loadCommittedShot(const String &shotId, AutoTuning::CompletedShotArtifact &artifact) const;
    bool transitionPrompt(JsonObject root, AutoTuning::PromptStatus status, std::int64_t timestamp) const;
    bool updateReplayArtifactIdentity(JsonObject root, AutoTuning::CompletedShotArtifact const &artifact) const;
    bool upsertArtifactSummary(AutoTuning::CompletedShotArtifact const &artifact);
    void requestStatusRefresh() {}
};
