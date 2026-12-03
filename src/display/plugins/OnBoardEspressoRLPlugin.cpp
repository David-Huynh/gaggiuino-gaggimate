#include "OnBoardEspressoRLPlugin.h"

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <EspressoRLCore.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <display/core/AutoTuning.h>
#include <display/core/Controller.h>
#include <display/core/EpochTime.h>
#include <display/core/PluginManager.h>
#include <display/core/ProfileHorizonSampler.h>
#include <display/core/RecommendationContext.h>
#include <display/core/StorageCoordinator.h>
#include <display/core/process/BrewProcess.h>
#include <display/models/shot_log_format.h>
#include <display/plugins/autotuning/AutoTuningPayloadMetadata.h>
#include <display/plugins/autotuning/AutoTuningTasteGoalJson.h>
#include <display/plugins/autotuning/local/LocalAutoTuningFiles.h>
#include <display/util/AtomicFile.h>
#include <display/util/LittleFSUtil.h>
#include <esp_log.h>
#include <esp_system.h>

namespace {

constexpr const char *LOG_TAG = "OnBoardEspressoRL";
constexpr const char *PERSIST_DIR = "/rll";
constexpr const char *PERSIST_STATE_PATH = "/rll/ob_state.bin";
constexpr const char *PRIOR_ARTIFACT_PATH = "/rll/prior.bin";
constexpr std::size_t MAX_HYDRAULIC_HISTORY = 480; // ~6-8 shots at 4 Hz in PSRAM
constexpr std::size_t MAX_CPBO_POINTS = 40;
constexpr std::size_t MAX_CPBO_COMPARISONS = 48;
constexpr std::size_t MAX_PHASE_WINDOW = 16; // Sliding lookahead window from currentPhaseIdx (handles any profile length)
constexpr uint32_t LIVE_LEASE_DURATION_MS = 500;
constexpr uint32_t CPBO_MAX_RUNTIME_MS = 25000;
constexpr uint32_t CPBO_YIELD_INTERVAL_MS = 20;

struct YieldContext {
    std::atomic<bool> *brewActive = nullptr;
    std::atomic<bool> *otaActive = nullptr;
    uint32_t startedAtMs = 0;
    uint32_t lastYieldMs = 0;
    uint32_t maxRuntimeMs = CPBO_MAX_RUNTIME_MS;
};

bool cooperativeYieldCallback(void *raw) {
    auto *ctx = static_cast<YieldContext *>(raw);
    if (ctx == nullptr) {
        return true;
    }
    if ((ctx->brewActive != nullptr && ctx->brewActive->load(std::memory_order_acquire)) ||
        (ctx->otaActive != nullptr && ctx->otaActive->load(std::memory_order_acquire))) {
        return false; // Immediate cooperative abort on brew start or OTA update
    }
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - ctx->startedAtMs) > ctx->maxRuntimeMs) {
        return false;
    }
    if (static_cast<uint32_t>(now - ctx->lastYieldMs) >= CPBO_YIELD_INTERVAL_MS) {
        vTaskDelay(1);
        ctx->lastYieldMs = millis();
    }
    return true;
}

ProfileHorizon::Easing mapEasing(TransitionType t) {
    switch (t) {
    case TransitionType::LINEAR:
        return ProfileHorizon::Easing::LINEAR;
    case TransitionType::EASE_IN:
        return ProfileHorizon::Easing::EASE_IN;
    case TransitionType::EASE_OUT:
        return ProfileHorizon::Easing::EASE_OUT;
    case TransitionType::EASE_IN_OUT:
        return ProfileHorizon::Easing::EASE_IN_OUT;
    case TransitionType::INSTANT:
    default:
        return ProfileHorizon::Easing::INSTANT;
    }
}

ProfileHorizon::TransTarget mapTransTarget(TransitionTarget t) {
    switch (t) {
    case TransitionTarget::VOLUMETRIC:
        return ProfileHorizon::TransTarget::VOLUMETRIC;
    case TransitionTarget::PUMPED:
        return ProfileHorizon::TransTarget::PUMPED;
    case TransitionTarget::TIME:
    default:
        return ProfileHorizon::TransTarget::TIME;
    }
}

ProfileHorizon::ExitTargetType mapExitTargetType(TargetType t) {
    switch (t) {
    case TargetType::TARGET_TYPE_RATIO:
        return ProfileHorizon::ExitTargetType::RATIO;
    case TargetType::TARGET_TYPE_PRESSURE:
        return ProfileHorizon::ExitTargetType::PRESSURE;
    case TargetType::TARGET_TYPE_FLOW:
        return ProfileHorizon::ExitTargetType::FLOW;
    case TargetType::TARGET_TYPE_PUMPED:
        return ProfileHorizon::ExitTargetType::PUMPED;
    case TargetType::TARGET_TYPE_VOLUMETRIC:
    default:
        return ProfileHorizon::ExitTargetType::VOLUMETRIC;
    }
}

ProfileHorizon::ExitTargetOp mapExitTargetOp(TargetOperator op) {
    return (op == TargetOperator::LTE) ? ProfileHorizon::ExitTargetOp::LTE : ProfileHorizon::ExitTargetOp::GTE;
}

float selectBeverageFlowGS(const AutoTuning::ShotSample &smp) {
    return EspressoRL::selectBeverageFlowGS(smp.measuredFlow, smp.flow);
}

float canonicalFinerGrindSteps(const AutoTuning::GrinderSnapshot &grinder) {
    return EspressoRL::canonicalFinerGrindSteps(grinder.relativeStepsFromReference.value_or(0.0f),
                                                grinder.stepDirection == "higher_is_coarser");
}

EspressoRL::CpboRecipeDomain toCoreDomain(const AutoTuning::RecipeDomain &d) {
    EspressoRL::CpboRecipeDomain out;
    out.grindRadiusSteps = d.grindRadiusSteps;
    out.doseMinG = d.doseMinG;
    out.doseMaxG = d.doseMaxG;
    out.targetOutputMinG = d.targetOutputMinG;
    out.targetOutputMaxG = d.targetOutputMaxG;
    return out;
}

EspressoRL::PumpMode mapHorizonMode(ProfileHorizon::Mode m) {
    switch (m) {
    case ProfileHorizon::Mode::PRESSURE:
        return EspressoRL::PumpMode::PRESSURE;
    case ProfileHorizon::Mode::FLOW:
        return EspressoRL::PumpMode::FLOW;
    case ProfileHorizon::Mode::SIMPLE:
    default:
        return EspressoRL::PumpMode::SIMPLE;
    }
}

LiveLeasePumpMode mapCoreToLeaseMode(EspressoRL::PumpMode m) {
    switch (m) {
    case EspressoRL::PumpMode::PRESSURE:
        return LiveLeasePumpMode::PRESSURE;
    case EspressoRL::PumpMode::FLOW:
        return LiveLeasePumpMode::FLOW;
    case EspressoRL::PumpMode::SIMPLE:
    default:
        return LiveLeasePumpMode::SIMPLE;
    }
}

std::string makeRecommendationId() {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "obrec_%08lx%08lx", static_cast<unsigned long>(esp_random()),
                  static_cast<unsigned long>(esp_random()));
    return std::string(buf);
}

std::string makeRunId(const std::string &contextKey) { return EspressoRL::makeDeterministicRunId(contextKey); }

EspressoRL::PreferenceLabel mapPreferenceLabel(AutoTuning::PreferenceLabel label) {
    switch (label) {
    case AutoTuning::PreferenceLabel::NewBetter:
        return EspressoRL::PreferenceLabel::NEW_BETTER;
    case AutoTuning::PreferenceLabel::AnchorBetter:
        return EspressoRL::PreferenceLabel::ANCHOR_BETTER;
    case AutoTuning::PreferenceLabel::Tie:
    default:
        return EspressoRL::PreferenceLabel::TIE;
    }
}

const char *trustActionName(EspressoRL::TrustRegionAction action) {
    switch (action) {
    case EspressoRL::TrustRegionAction::IMPROVED:
        return "improved";
    case EspressoRL::TrustRegionAction::NON_IMPROVEMENT:
        return "non_improvement";
    case EspressoRL::TrustRegionAction::EXPANDED:
        return "expanded";
    case EspressoRL::TrustRegionAction::CONTRACTED:
        return "contracted";
    case EspressoRL::TrustRegionAction::CONVERGED:
        return "converged";
    case EspressoRL::TrustRegionAction::NONE:
    default:
        return "none";
    }
}

std::uint64_t computeTasteGoalBucketHash(AutoTuning::TasteGoal const &goal) {
    if (goal.mode == AutoTuning::TasteGoalMode::Balanced) {
        return 0ULL;
    }
    std::vector<std::pair<std::string, std::string>> entries;
    for (std::size_t i = 0; i < AutoTuning::TASTE_GOAL_ATTRIBUTE_COUNT; ++i) {
        const AutoTuning::TasteLevel lvl = goal.targets[i];
        if (lvl == AutoTuning::TasteLevel::Unspecified) {
            continue;
        }
        const char *key = AutoTuning::tasteGoalAttributeKey(i);
        const char *val = (lvl == AutoTuning::TasteLevel::Low)
                              ? "low"
                              : (lvl == AutoTuning::TasteLevel::Medium ? "medium" : "high");
        if (key != nullptr) {
            entries.emplace_back(key, val);
        }
    }
    return EspressoRL::computeTasteGoalBucketHash(false, entries);
}

void extractProfileHydraulicSummary(Controller *controller, float &basePeakP, float &baseTailP, float &baseTempC) {
    basePeakP = 8.5f;
    baseTailP = 5.5f;
    baseTempC = 93.0f;
    if (controller == nullptr) {
        return;
    }
    if (auto *pm = controller->getProfileManager()) {
        const Profile &sel = pm->getSelectedProfile();
        if (std::isfinite(sel.temperature) && sel.temperature >= 60.0f && sel.temperature <= 110.0f) {
            baseTempC = sel.temperature;
        }
        float maxP = 0.0f;
        float lastP = 0.0f;
        for (const auto &ph : sel.phases) {
            if (!ph.pumpIsSimple && ph.pumpAdvanced.target == PumpTarget::PUMP_TARGET_PRESSURE &&
                ph.pumpAdvanced.pressure > 0.5f) {
                maxP = std::max(maxP, ph.pumpAdvanced.pressure);
                lastP = ph.pumpAdvanced.pressure;
            }
        }
        if (maxP >= 2.0f) {
            basePeakP = maxP;
            baseTailP = (lastP >= 1.5f) ? lastP : maxP;
        }
    }
}

void populateRecommendationGrinderMetadata(Controller *controller, AutoTuning::Recommendation &rec) {
    if (controller == nullptr) {
        return;
    }
    const Settings &settings = controller->getSettings();
    const String activeGrinderId = settings.getRLGrinderContextId();
    if (!activeGrinderId.isEmpty() && !rec.grinderContextId.empty() && activeGrinderId.c_str() != rec.grinderContextId) {
        return;
    }
    std::string rebaseReason;
    if (AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, rec, rebaseReason)) {
        return;
    }
    auto recipe = makePsramUnique<AutoTuning::RecipeSnapshot>();
    if (!recipe) {
        return;
    }
    AutoTuningPayloadMetadata::captureRecipe(controller, *recipe);
    const auto &g = recipe->grinder;
    if (!g.contextId.empty() && !rec.grinderContextId.empty() && g.contextId != rec.grinderContextId) {
        return;
    }
    if (!g.calibrationMode.empty()) {
        rec.grinderCalibrationMode = g.calibrationMode;
    }
    if (!g.adjustmentMode.empty()) {
        rec.grinderAdjustmentMode = g.adjustmentMode;
    }
    if (!g.stepDirection.empty()) {
        rec.stepDirection = g.stepDirection;
    }
    if (!g.referenceLabel.empty()) {
        rec.referenceLabel = g.referenceLabel;
    }
    rec.micronsPerStep = g.micronsPerStep;
    rec.currentAbsoluteStep = g.currentAbsoluteStep;
    rec.absoluteReferenceStep = g.absoluteReferenceStep;
    if (g.absoluteReferenceStep.has_value() && std::isfinite(*g.absoluteReferenceStep) &&
        std::isfinite(rec.projectedRelativeStepFromReference)) {
        rec.projectedAbsoluteStep = *g.absoluteReferenceStep + rec.projectedRelativeStepFromReference;
    }
    if (g.micronsPerStep.has_value() && std::isfinite(*g.micronsPerStep) && *g.micronsPerStep > 0.0f) {
        const float dirSign = (rec.stepDirection == "higher_is_coarser") ? -1.0f : 1.0f;
        rec.grindDeltaMicronsFromCurrent = rec.grindDeltaStepsFromCurrent * (*g.micronsPerStep) * dirSign;
        rec.projectedRelativeMicronsFromReference =
            rec.projectedRelativeStepFromReference * (*g.micronsPerStep) * dirSign;
    }
}

std::uint8_t encodeRecMode(AutoTuning::RecommendationMode mode) {
    return (mode == AutoTuning::RecommendationMode::RestoreBest) ? 1u : 0u;
}

AutoTuning::RecommendationMode decodeRecMode(std::uint8_t v) {
    return (v == 1u) ? AutoTuning::RecommendationMode::RestoreBest
                     : AutoTuning::RecommendationMode::CpboBestIncumbent;
}

std::uint8_t encodeRecStatus(AutoTuning::RecommendationStatus st) {
    switch (st) {
    case AutoTuning::RecommendationStatus::Shown:
        return 1u;
    case AutoTuning::RecommendationStatus::Accepted:
        return 2u;
    case AutoTuning::RecommendationStatus::Ignored:
        return 3u;
    case AutoTuning::RecommendationStatus::Pending:
    default:
        return 0u;
    }
}

AutoTuning::RecommendationStatus decodeRecStatus(std::uint8_t v) {
    switch (v) {
    case 1u:
        return AutoTuning::RecommendationStatus::Shown;
    case 2u:
        return AutoTuning::RecommendationStatus::Accepted;
    case 3u:
        return AutoTuning::RecommendationStatus::Ignored;
    case 0u:
    default:
        return AutoTuning::RecommendationStatus::Pending;
    }
}

} // namespace

struct OnBoardEspressoRLPlugin::Workspace {
    EspressoRL::CombinedHydraulicPredictor predictor;
    EspressoRL::CemGpMpcController mpc;

    std::string activeContextKey;
    std::string optimizationRunId;
    std::string activeBeanContextId;
    std::string activeGrinderContextId;
    std::string activeProfileId;
    std::string activeProfileLabel;
    std::string activeRawProfileHash;
    AutoTuning::TasteGoal activeTasteGoal = AutoTuning::TasteGoal::balanced();

    // Rolling cross-shot hydraulic history (PSRAM-backed).
    std::vector<EspressoRL::FeatureVec4, PsramStlAllocator<EspressoRL::FeatureVec4>> histZ;
    std::vector<float, PsramStlAllocator<float>> histY;

    // Between-shot CPBO point & comparison store for the active run.
    struct CpboPoint : EspressoRL::CpboObservedPoint {
        std::string shotId;
        AutoTuning::Timestamp timestamp = 0;
    };

    OnBoardOpt::ControlMode controlMode = OnBoardOpt::ControlMode::RecipeOnly;
    EspressoRL::TrajectoryTastePrior communityPrior;
    std::vector<CpboPoint> points;
    std::vector<EspressoRL::ComparisonPair> comparisons;
    EspressoRL::Level1TrustRegionState trustRegion;
    EspressoRL::EmbeddedPreferenceGPModel lastModel;
    std::array<float, 3> activeSplineDelta{0.0f, 0.0f, 0.0f}; // Level 1 Assist default (0, 0, 0)
    bool hasPendingSplineDelta = false;
    std::array<float, 3> pendingSplineDelta{0.0f, 0.0f, 0.0f};
    std::string pendingSplineRecId;
    bool hasLatestRecommendation = false;
    AutoTuning::Recommendation latestRecommendation;
    EspressoRL::NominalBaselinePolicy baselinePolicy;
    bool hasLastShotRecipe = false;
    float lastShotHydraulicGrindSteps = 0.0f;
    float lastShotDoseG = 18.0f;

    std::size_t bestPointIndex = 0;
    bool hasBestPoint = false;
    std::string lastShotId;
    AutoTuning::Timestamp lastShotAt = 0;
    float lastShotTimeS = 0.0f;
    float lastShotBeverageOutG = 0.0f;
    float lastShotTargetYieldG = 0.0f;
    std::string lastRecommendationId;
    AutoTuning::Timestamp lastRecommendationAt = 0;
    int localShotCount = 0;
    uint32_t lastMpcFitUs = 0;
    uint32_t lastCpboFitMs = 0;
    bool lastCpboCancelled = false;

    // PSRAM-backed scratch buffers for 4 Hz onLiveShotSample() so loopTask's 8 KB stack
    // never carries multi-kilobyte phase/horizon arrays. Guarded by workspaceMutex_.
    std::array<ProfileHorizon::PhaseSpec, MAX_PHASE_WINDOW> livePhaseSpecs{};
    ProfileHorizon::HorizonSample liveHorizon{};
    std::array<EspressoRL::PumpMode, EspressoRL::MAX_MPC_HORIZON> liveModes{};
    std::array<float, EspressoRL::MAX_MPC_HORIZON> liveNominalRefFlow{};

    Workspace()
        : predictor(),
          mpc(predictor, EspressoRL::HydraulicControlEnvelope{}, EspressoRL::SplineTrajectoryBasis{3, 1.0f},
              makeMpcConfig()) {
        histZ.reserve(MAX_HYDRAULIC_HISTORY);
        histY.reserve(MAX_HYDRAULIC_HISTORY);
        resetContext("", "", "", "", "", "", AutoTuning::TasteGoal::balanced());
    }

    static EspressoRL::CemGpMpcConfig makeMpcConfig() {
        EspressoRL::CemGpMpcConfig cfg;
        cfg.horizonSteps = 16;
        cfg.controlKnots = 4;
        cfg.cemIterations = 2;
        cfg.candidateCount = 24;
        cfg.eliteCount = 5;
        return cfg;
    }

    void resetCpboRunOnly(OnBoardOpt::ControlMode mode) {
        controlMode = mode;
        const std::string runKey = activeContextKey.empty()
                                       ? ""
                                       : (activeContextKey + "|" + OnBoardOpt::controlModeKey(mode));
        optimizationRunId = runKey.empty() ? "" : makeRunId(runKey);
        points.clear();
        comparisons.clear();
        trustRegion = EspressoRL::Level1TrustRegionState{};
        trustRegion.center.assign(OnBoardOpt::rawDimForMode(mode), 0.5);
        trustRegion.length = 0.20;
        lastModel = EspressoRL::EmbeddedPreferenceGPModel{};
        activeSplineDelta = {0.0f, 0.0f, 0.0f};
        hasPendingSplineDelta = false;
        pendingSplineDelta = {0.0f, 0.0f, 0.0f};
        pendingSplineRecId.clear();
        hasLatestRecommendation = false;
        latestRecommendation = AutoTuning::Recommendation{};
        bestPointIndex = 0;
        hasBestPoint = false;
        localShotCount = 0;
    }

    void resetContext(const std::string &ctxKey, const std::string &beanId, const std::string &grinderId,
                      const std::string &profileId, const std::string &profileLabel, const std::string &rawHash,
                      const AutoTuning::TasteGoal &goal,
                      OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly) {
        activeContextKey = ctxKey;
        activeBeanContextId = beanId;
        activeGrinderContextId = grinderId;
        activeProfileId = profileId;
        activeProfileLabel = profileLabel;
        activeRawProfileHash = rawHash;
        activeTasteGoal = goal;
        predictor.resetAll();
        histZ.clear();
        histY.clear();
        baselinePolicy.resetShot(false, false, true, true);
        hasLastShotRecipe = false;
        lastShotHydraulicGrindSteps = 0.0f;
        lastShotDoseG = 18.0f;
        resetCpboRunOnly(mode);
    }

    int findPointByShotId(const std::string &shotId) const {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (points[i].shotId == shotId) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }
};

OnBoardEspressoRLPlugin OnBoardEspressoRL;

OnBoardEspressoRLPlugin::OnBoardEspressoRLPlugin() = default;
OnBoardEspressoRLPlugin::~OnBoardEspressoRLPlugin() = default;

void OnBoardEspressoRLPlugin::setup(Controller *ctrl, PluginManager *pm) {
    controller_ = ctrl;
    pluginManager_ = pm;

    if (controller_ != nullptr) {
        const Settings &s = controller_->getSettings();
        shadowModeOnly_.store(s.isRLOnBoardShadowOnly(), std::memory_order_release);
        shadowLoggingEnabled_.store(s.isRLOnBoardShadowLogging(), std::memory_order_release);
        OnBoardOpt::ControlMode parsedMode = OnBoardOpt::ControlMode::RecipeOnly;
        OnBoardOpt::parseControlModeKey(s.getRLOnBoardControlMode().c_str(), parsedMode);
        controlMode_.store(static_cast<std::uint8_t>(parsedMode), std::memory_order_release);
    }

    workspace_ = makePsramUnique<Workspace>();
    if (workspace_) {
        workspace_->resetCpboRunOnly(OnBoardOpt::controlModeFromByte(controlMode_.load(std::memory_order_acquire)));
    }
    workspaceReady_.store(workspace_ != nullptr, std::memory_order_release);

    if (controller_ != nullptr) {
        controller_->setOnBoardOptimizer(this);
    }

    // Spawn dedicated Core-1 background worker for between-shot GP/CPBO optimization & flash persistence.
    if (xTaskCreatePinnedToCore(workerTaskEntry, "OnBoardEspressoRL", 10240, this, 1, &workerTaskHandle_, 1) !=
        pdPASS) {
        workerTaskHandle_ = nullptr;
        workspaceReady_.store(false, std::memory_order_release);
        ESP_LOGE(LOG_TAG, "Failed to create Core-1 OnBoardEspressoRL worker task");
        return;
    }

    {
        WorkItem loadWork;
        loadWork.kind = WorkKind::LoadPersistedState;
        enqueueWork(std::move(loadWork));
    }

    pm->on("controller:brew:start", [this](Event const &) { brewActive_.store(true, std::memory_order_release); });
    pm->on("controller:brew:end", [this](Event const &) { brewActive_.store(false, std::memory_order_release); });
    pm->on("ota:update:start", [this](Event const &) { otaActive_.store(true, std::memory_order_release); });
    pm->on("ota:update:phase", [this](Event const &ev) {
        const int ph = ev.getInt("phase");
        if (ph == 4 || ph == 5) { // PHASE_FINISHED or PHASE_FAILED
            otaActive_.store(false, std::memory_order_release);
        }
    });

    pm->on("rl:preference", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        AutoTuning::PreferenceFeedback const *pref = event.getPayload<AutoTuning::PreferenceFeedback>();
        if (pref == nullptr || pref->newShotId.empty() || pref->anchorShotId.empty() ||
            pref->newShotId == pref->anchorShotId) {
            event.setInt("decision_persisted", 0);
            return;
        }
        if (pref->label == AutoTuning::PreferenceLabel::Abstain) {
            // Abstaining does not record a comparison observation, but proposes a fresh
            // safety-validated exploration step if no active recommendation exists.
            WorkItem exploreWork;
            exploreWork.kind = WorkKind::ProposeExploration;
            exploreWork.explorationSourceShotId = pref->newShotId;
            enqueueWork(std::move(exploreWork));
            event.setInt("decision_persisted", 1);
            return;
        }
        auto prefCopy = makePsramUnique<AutoTuning::PreferenceFeedback>(*pref);
        if (!prefCopy) {
            event.setInt("decision_persisted", 0);
            return;
        }
        WorkItem work;
        work.kind = WorkKind::ProcessPreference;
        work.preference = std::move(prefCopy);
        event.setInt("decision_persisted", enqueueWork(std::move(work)) ? 1 : 0);
    });

    pm->on("rl:recommendation:apply", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        const String recId = event.getString("recommendation_id");
        if (!recId.isEmpty()) {
            event.setInt("decision_persisted", applyLatestRecommendation(recId.c_str()) ? 1 : 0);
        }
    });

    pm->on("rl:recommendation:ignore", [this](Event &event) {
        if (!isOnBoardSelected()) {
            return;
        }
        const String recId = event.getString("recommendation_id");
        if (!recId.isEmpty()) {
            event.setInt("decision_persisted", ignoreLatestRecommendation(recId.c_str()) ? 1 : 0);
        }
    });

    pm->on("rl:optimization:stop-best", [this](Event &event) { handleStopBest(event); });
    pm->on("rl:optimization:resume-exploration", [this](Event &event) { handleResumeExploration(event); });

    pm->on("rl:local:reset", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        WorkItem work;
        work.kind = WorkKind::ResetContext;
        enqueueWork(std::move(work));
    });

    pm->on("rl:status:refresh", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    });

    pm->on("rl:settings:changed", [this](Event const &) {
        if (!isOnBoardSelected()) {
            return;
        }
        WorkItem work;
        work.kind = WorkKind::RefreshStatus;
        enqueueWork(std::move(work));
    });

    pm->on("rl:taste-goal:changed", [this](Event const &) {
        if (!isOnBoardSelected() || !workspace_) {
            return;
        }
        bool clearedAny = false;
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_->hasLatestRecommendation) {
                workspace_->hasLatestRecommendation = false;
                workspace_->latestRecommendation = AutoTuning::Recommendation{};
                workspace_->hasPendingSplineDelta = false;
                workspace_->pendingSplineDelta = {0.0f, 0.0f, 0.0f};
                workspace_->pendingSplineRecId.clear();
                clearedAny = true;
            }
        }
        if (clearedAny && pluginManager_ != nullptr) {
            Event cleared;
            cleared.id = "rl:recommendation:cleared";
            pluginManager_->trigger(cleared);
            WorkItem persistWork;
            persistWork.kind = WorkKind::PersistState;
            enqueueWork(std::move(persistWork));
        }
    });

    ESP_LOGI(LOG_TAG, "OnBoardEspressoRL ready on Core 1 (PSRAM workspace, shadowModeOnly=%d)",
             shadowModeOnly_.load() ? 1 : 0);
}

void OnBoardEspressoRLPlugin::loop() {
    drainMainThreadEvents();
    if (isOnBoardSelected()) {
        const uint32_t now = millis();
        if (lastStatusPublishMs_ == 0 || static_cast<uint32_t>(now - lastStatusPublishMs_) >= 15000u) {
            lastStatusPublishMs_ = now;
            WorkItem work;
            work.kind = WorkKind::RefreshStatus;
            enqueueWork(std::move(work));
        }
    }
}

bool OnBoardEspressoRLPlugin::isOnBoardSelected() const {
    if (controller_ == nullptr || !ready()) {
        return false;
    }
    return AutoTuning::Router(controller_->getSettings().getRLOptimizerConfiguration(),
                              controller_->getOptimizerTransport())
        .useOnBoardOptimizer();
}

std::string OnBoardEspressoRLPlugin::machineId() const {
    String mac = WiFi.macAddress();
    mac.replace(":", "_");
    return std::string("gaggimate:") + mac.c_str();
}

std::string OnBoardEspressoRLPlugin::activeContextKey() const {
    if (controller_ == nullptr) {
        return "";
    }
    const Settings &s = controller_->getSettings();
    std::string profileId;
    if (auto *pm = controller_->getProfileManager()) {
        profileId = pm->getSelectedProfile().id.c_str();
    }
    return std::string(s.getRLBeanContextId().c_str()) + "|" + std::string(s.getRLGrinderContextId().c_str()) + "|" +
           profileId;
}

bool OnBoardEspressoRLPlugin::enqueueWork(WorkItem item) {
    if (workerTaskHandle_ == nullptr) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(workQueueMutex_);
        if (workQueue_.size() >= 16) {
            return false;
        }
        workQueue_.push_back(std::move(item));
    }
    xTaskNotifyGive(workerTaskHandle_);
    return true;
}

void OnBoardEspressoRLPlugin::queueMainThreadEvent(Event event) {
    std::lock_guard<std::mutex> lock(mainEventMutex_);
    if (mainThreadEvents_.size() < 24) {
        mainThreadEvents_.push_back(std::move(event));
    }
}

void OnBoardEspressoRLPlugin::drainMainThreadEvents() {
    if (pluginManager_ == nullptr) {
        return;
    }
    for (;;) {
        Event ev;
        {
            std::lock_guard<std::mutex> lock(mainEventMutex_);
            if (mainThreadEvents_.empty()) {
                return;
            }
            ev = std::move(mainThreadEvents_.front());
            mainThreadEvents_.pop_front();
        }
        pluginManager_->trigger(ev);
    }
}

bool OnBoardEspressoRLPlugin::setControlMode(std::uint8_t mode) {
    if (mode > static_cast<std::uint8_t>(OnBoardOpt::ControlMode::Joint6D)) {
        return false;
    }
    if (brewActive_.load(std::memory_order_acquire) || (controller_ != nullptr && controller_->isActive())) {
        return false;
    }
    controlMode_.store(mode, std::memory_order_release);
    WorkItem work;
    work.kind = WorkKind::SwitchControlMode;
    work.targetControlMode = mode;
    return enqueueWork(std::move(work));
}

bool OnBoardEspressoRLPlugin::resetActiveSplineDelta() {
    if (brewActive_.load(std::memory_order_acquire) || (controller_ != nullptr && controller_->isActive())) {
        return false;
    }
    WorkItem work;
    work.kind = WorkKind::ResetSpline;
    return enqueueWork(std::move(work));
}

bool OnBoardEspressoRLPlugin::reloadCommunityPrior() {
    WorkItem work;
    work.kind = WorkKind::ReloadPrior;
    return enqueueWork(std::move(work));
}

bool OnBoardEspressoRLPlugin::onLiveShotStarted(AutoTuning::LiveShotStarted const &event) {
    if (!isOnBoardSelected() || !workspace_) {
        return false;
    }
    brewActive_.store(true, std::memory_order_release);
    liveSampleCount_ = 0;
    maxLiveWeightG_ = 0.0f;
    currentLiveShotId_ = event.shotId;
    shotAppliedSplineDelta_ = {0.0f, 0.0f, 0.0f};
    shotHadLiveActuation_ = false;
    if (!isLiveMpcEnabled()) {
        return false;
    }

    bool grindConfirmedPreShot = false;
    if (controller_ != nullptr) {
        AutoTuning::RecipeSnapshot recipe;
        AutoTuningPayloadMetadata::captureRecipe(controller_, recipe);
        const Settings &s = controller_->getSettings();
        float dose = recipe.doseTargetG.value_or(static_cast<float>(s.getTargetGrindVolume()));
        if (!std::isfinite(dose) || dose <= 1.0f) {
            dose = 0.0f;
        }
        float yield = 0.0f;
        if (auto *pm = controller_->getProfileManager()) {
            const Profile &sel = pm->getSelectedProfile();
            if (dose <= 1.0f && std::isfinite(sel.dose) && sel.dose > 1.0f) {
                dose = sel.dose;
            }
            const float vol = sel.getTotalVolume();
            if (std::isfinite(vol) && vol >= 5.0f) {
                yield = vol;
            }
        }
        if (dose <= 1.0f) {
            dose = 18.0f;
        }
        liveDoseG_ = dose;
        liveTargetYieldG_ = (yield >= 5.0f) ? yield : std::clamp(2.0f * liveDoseG_, 10.0f, 90.0f);
        liveGrindSteps_ = canonicalFinerGrindSteps(recipe.grinder);
        grindConfirmedPreShot = recipe.grinder.observed && recipe.grinder.relativeStepsFromReference.has_value();
    }

    std::unique_lock<std::mutex> lock(workspaceMutex_, std::try_to_lock);
    if (lock.owns_lock()) {
        workspace_->predictor.resetShot();
        workspace_->mpc.resetShot();
        const OnBoardOpt::ControlMode mode = OnBoardOpt::controlModeFromByte(controlMode_.load(std::memory_order_acquire));
        if (!OnBoardOpt::modeTunesSpline(mode) || !OnBoardOpt::isValidSplineDelta(workspace_->activeSplineDelta)) {
            workspace_->activeSplineDelta = {0.0f, 0.0f, 0.0f};
        }
        shotAppliedSplineDelta_ = workspace_->activeSplineDelta;
        const bool hasCrossShotHistory = workspace_->histZ.size() >= 12;
        const bool recipeChanged =
            !workspace_->hasLastShotRecipe ||
            std::fabs(liveGrindSteps_ - workspace_->lastShotHydraulicGrindSteps) > 0.05f ||
            std::fabs(liveDoseG_ - workspace_->lastShotDoseG) > 0.15f;
        const bool assistOnly = (std::fabs(workspace_->activeSplineDelta[0]) +
                                 std::fabs(workspace_->activeSplineDelta[1]) +
                                 std::fabs(workspace_->activeSplineDelta[2])) < 1e-4f;
        workspace_->baselinePolicy.resetShot(hasCrossShotHistory, grindConfirmedPreShot, recipeChanged, assistOnly);
    }
    return true;
}

bool OnBoardEspressoRLPlugin::onLiveShotSample(AutoTuning::LiveShotSample const &event) {
    if (!isOnBoardSelected() || !isLiveMpcEnabled() || !workspace_ || controller_ == nullptr) {
        return false;
    }
    // Never block the 4 Hz brew loop if the Core-1 worker is finishing a brief cleanup.
    std::unique_lock<std::mutex> lock(workspaceMutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return false;
    }

    const AutoTuning::ShotSample &smp = event.sample;
    // Ignore post-stop extended recording or cup-removal weight drops cleanly.
    if ((smp.systemInfo & SYSTEM_INFO_EXTENDED_RECORDING) != 0) {
        return true;
    }
    if (std::isfinite(smp.weight)) {
        if (smp.weight + 1.0f < maxLiveWeightG_) {
            return true;
        }
        if (smp.weight > maxLiveWeightG_) {
            maxLiveWeightG_ = smp.weight;
        }
    }

    const float waterPumped = smp.waterPumped.value_or(0.0f);
    const float bevFlow = selectBeverageFlowGS(smp);
    const bool pumpActive = smp.targetPressure > 0.1f || smp.targetFlow > 0.1f || smp.pumpFlow > 0.15f;
    const bool activeEst = smp.valveOpen && pumpActive && smp.pressure >= 1.2f && bevFlow >= 0.15f;

    workspace_->predictor.observeTick(smp.pressure, bevFlow, waterPumped, liveGrindSteps_, liveDoseG_, activeEst);

    // Snapshot a sliding phase window into PSRAM scratch without holding processMutex during CEM rollouts.
    auto &phaseSpecs = workspace_->livePhaseSpecs;
    std::size_t windowCount = 0;
    float currentPhaseElapsedS = 0.0f;
    float phaseStartP = smp.pressure;
    float phaseStartQ = smp.pumpFlow;
    float curEffP = smp.targetPressure;
    float curEffQ = smp.targetFlow;
    float phaseStartWeightG = 0.0f;
    float phaseStartPumpedMl = 0.0f;
    bool volumetricEnabled = true;
    bool inExtractionPhase = false;
    bool activeAdvancedBrew = false;

    {
        std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
        Process *proc = controller_->getProcess();
        if (proc != nullptr && proc->getType() == MODE_BREW && proc->isActive()) {
            auto *bp = static_cast<BrewProcess *>(proc);
            if (bp->isUtility()) {
                return true;
            }
            activeAdvancedBrew = bp->isAdvancedPump();
            const std::size_t totalPhases = bp->profile.phases.size();
            const std::size_t startIdx = bp->phaseIndex;
            if (startIdx < totalPhases) {
                const unsigned long nowMs = millis();
                currentPhaseElapsedS = (nowMs >= bp->currentPhaseStarted)
                                           ? static_cast<float>(nowMs - bp->currentPhaseStarted) / 1000.0f
                                           : 0.0f;
                phaseStartP = bp->getPhaseStartPressure();
                phaseStartQ = bp->getPhaseStartFlow();
                curEffP = bp->getEffectivePressure();
                curEffQ = bp->getEffectiveFlow();
                phaseStartWeightG = static_cast<float>(bp->phaseStartVolume);
                phaseStartPumpedMl = bp->phaseStartedPumped;
                volumetricEnabled = (bp->target == ProcessTarget::VOLUMETRIC);
                const bool isStandard = (bp->profile.type == "standard");
                const float profDose = (std::isfinite(bp->profile.dose) && bp->profile.dose > 0.0f)
                                           ? bp->profile.dose
                                           : liveDoseG_;

                windowCount = std::min(totalPhases - startIdx, MAX_PHASE_WINDOW);
                for (std::size_t wi = 0; wi < windowCount; ++wi) {
                    const Phase &ph = bp->profile.phases[startIdx + wi];
                    ProfileHorizon::PhaseSpec &sp = phaseSpecs[wi];
                    sp = ProfileHorizon::PhaseSpec{};
                    sp.isBrewPhase = (ph.phase == PhaseType::PHASE_TYPE_BREW);
                    sp.valveOpen = (ph.valve > 0);
                    sp.isStandardProfile = isStandard;
                    sp.profileDoseG = profDose;
                    sp.pumpIsSimple = ph.pumpIsSimple;
                    sp.mode = ph.pumpIsSimple
                                  ? ProfileHorizon::Mode::SIMPLE
                                  : (ph.pumpAdvanced.target == PumpTarget::PUMP_TARGET_FLOW
                                         ? ProfileHorizon::Mode::FLOW
                                         : ProfileHorizon::Mode::PRESSURE);
                    sp.durationS = ph.duration;
                    sp.targetPressureBar = ph.pumpAdvanced.pressure;
                    sp.targetFlowMlS = ph.pumpAdvanced.flow;
                    sp.easing = mapEasing(ph.transition.type);
                    sp.transitionDurationS = ph.transition.duration;
                    sp.transitionAdaptive = ph.transition.adaptive;
                    sp.transitionTarget = mapTransTarget(ph.transition.target);
                    for (const Target &t : ph.targets) {
                        sp.addTarget(mapExitTargetType(t.type), mapExitTargetOp(t.operator_), t.value);
                    }
                }

                bool hasLaterBrewBeyondWindow = false;
                for (std::size_t idx = startIdx + windowCount; idx < totalPhases; ++idx) {
                    if (bp->profile.phases[idx].phase == PhaseType::PHASE_TYPE_BREW) {
                        hasLaterBrewBeyondWindow = true;
                        break;
                    }
                }
                inExtractionPhase = ProfileHorizon::isExtractionPhaseActive(
                    phaseSpecs.data(), windowCount, 0, curEffP, curEffQ, hasLaterBrewBeyondWindow);
            }
        }
    }

    if (!activeAdvancedBrew || windowCount == 0) {
        return true;
    }

    const float fallbackRefFlow = std::clamp(liveTargetYieldG_ / 22.0f, 0.8f, 3.5f);
    auto &horizon = workspace_->liveHorizon;
    horizon = ProfileHorizon::HorizonSample{};
    if (!ProfileHorizon::sampleHorizon(phaseSpecs.data(), windowCount, 0, currentPhaseElapsedS, phaseStartP,
                                       phaseStartQ, smp.pressure, smp.pumpFlow, fallbackRefFlow,
                                       workspace_->predictor.bevToPumpRatio(), workspace_->predictor.physics().dtS, 16,
                                       horizon, smp.weight, phaseStartWeightG, waterPumped, phaseStartPumpedMl,
                                       volumetricEnabled, /*hasExplicitCurrentEffective=*/true, curEffP, curEffQ)) {
        return true;
    }

    auto &modes = workspace_->liveModes;
    for (std::size_t i = 0; i < horizon.steps; ++i) {
        modes[i] = mapHorizonMode(horizon.modes[i]);
    }

    EspressoRL::HydraulicState st;
    st.elapsedS = static_cast<float>(smp.elapsedMs) / 1000.0f;
    st.pressureBar = smp.pressure;
    st.pumpFlowMlS = smp.pumpFlow;
    st.beverageFlowGS = bevFlow;
    st.waterPumpedMl = waterPumped;
    st.weightG = smp.weight;
    st.pumpMode = modes[0];
    st.liveOffset = workspace_->predictor.liveFilter().offset();
    st.liveRate = workspace_->predictor.liveFilter().rate();
    st.liveCov00 = workspace_->predictor.liveFilter().cov00();
    st.liveCov01 = workspace_->predictor.liveFilter().cov01();
    st.liveCov11 = workspace_->predictor.liveFilter().cov11();

    const bool readyForMpc =
        inExtractionPhase && ProfileHorizon::isHydraulicallyReadyForMpc(smp.valveOpen, smp.pressure, bevFlow, smp.weight);

    // Physics-induced nominal reference flow with two-timescale anti-conflict baseline latching:
    // whenever CPBO changed grind/dose, grinder wasn't confirmed pre-shot, cold-start, or Assist-Only,
    // latch steady early-brew conductance so MPC never cancels out intentional grind changes while still
    // rescuing mid-shot channeling surges & flow runaways.
    const float baselineOffset = workspace_->baselinePolicy.updateAndResolve(readyForMpc, st.liveOffset);

    auto &nominalRefFlow = workspace_->liveNominalRefFlow;
    nominalRefFlow.fill(0.0f);
    workspace_->predictor.predictNominalReferenceFlow(st, modes.data(), horizon.basePressureBar.data(),
                                                      horizon.baseFlowMlS.data(), horizon.steps, liveGrindSteps_,
                                                      liveDoseG_, baselineOffset, nominalRefFlow.data());

    const uint32_t t0Us = micros();
    const EspressoRL::ControlCommand cmd = workspace_->mpc.computeCommand(
        st, modes.data(), horizon.basePressureBar.data(), horizon.baseFlowMlS.data(), nominalRefFlow.data(),
        horizon.steps, workspace_->activeSplineDelta.data(), workspace_->activeSplineDelta.size(), liveGrindSteps_,
        liveDoseG_, liveTargetYieldG_, readyForMpc);
    workspace_->lastMpcFitUs = static_cast<uint32_t>(micros() - t0Us);

    ++liveSampleCount_;
    if (!cmd.fallbackUsed) {
        const bool shadow = shadowModeOnly_.load(std::memory_order_acquire);
        LiveBrewLeaseCommand leaseCmd;
        leaseCmd.mode = mapCoreToLeaseMode(cmd.pumpMode);
        leaseCmd.pressureTargetBar = cmd.pressureTargetBar;
        leaseCmd.flowTargetMlS = cmd.flowTargetMlS;
        leaseCmd.leaseDurationMs = LIVE_LEASE_DURATION_MS;
        leaseCmd.shadowOnly = shadow;
        controller_->applyLeasedLiveBrewTarget(leaseCmd, shadow);

        if ((liveSampleCount_ % 4u) == 0u) {
            ESP_LOGI(LOG_TAG, "[%s] t=%.1fs mode=%u baseP=%.2f mpcP=%.2f baseQ=%.2f mpcQ=%.2f kf=%.2f dt=%luus",
                     shadow ? "SHADOW" : "LIVE", st.elapsedS, static_cast<unsigned>(cmd.pumpMode),
                     horizon.basePressureBar[0], cmd.pressureTargetBar, horizon.baseFlowMlS[0], cmd.flowTargetMlS,
                     st.liveOffset, static_cast<unsigned long>(workspace_->lastMpcFitUs));

            LiveBrewLeaseDiagnostics leaseDiag{};
            {
                std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
                Process *proc = controller_->getProcess();
                if (proc != nullptr && proc->getType() == MODE_BREW) {
                    leaseDiag = static_cast<BrewProcess *>(proc)->getLiveLeaseDiagnostics();
                }
            }
            AutoTuning::OnBoardRuntimeTelemetry tele;
            tele.ready = workspaceReady_.load(std::memory_order_acquire);
            tele.shadowModeOnly = shadow;
            tele.persistedStateLoaded = persistedStateLoaded_.load(std::memory_order_acquire);
            tele.persistenceAvailable = persistenceAvailable_.load(std::memory_order_acquire);
            tele.vfeSampleCount = workspace_->histZ.size();
            tele.cpboPointCount = workspace_->points.size();
            tele.cpboComparisonCount = workspace_->comparisons.size();
            tele.lastMpcFitUs = workspace_->lastMpcFitUs;
            tele.lastCpboFitMs = workspace_->lastCpboFitMs;
            tele.lastLiveActive = true;
            tele.lastLiveMode = static_cast<std::uint8_t>(cmd.pumpMode);
            tele.lastBasePressureBar = horizon.basePressureBar[0];
            tele.lastMpcPressureBar = cmd.pressureTargetBar;
            tele.lastBaseFlowMlS = horizon.baseFlowMlS[0];
            tele.lastMpcFlowMlS = cmd.flowTargetMlS;
            tele.lastKfOffset = st.liveOffset;
            tele.leaseEvaluatedCount = leaseDiag.evaluatedCount;
            tele.leaseShadowCount = leaseDiag.shadowCount;
            tele.leaseAppliedCount = leaseDiag.appliedCount;
            tele.leaseRejectedCount = leaseDiag.rejectedCount;
            tele.leaseExpiredCount = leaseDiag.expiredCount;
            {
                std::lock_guard<std::mutex> tLock(telemetryMutex_);
                cachedTelemetry_ = tele;
            }
            publishLiveTelemetryEvent(tele);
        }
    }
    return true;
}

bool OnBoardEspressoRLPlugin::onLiveShotEnded(AutoTuning::LiveShotEnded const &) {
    brewActive_.store(false, std::memory_order_release);
    LiveBrewLeaseDiagnostics leaseDiag{};
    if (controller_ != nullptr) {
        std::lock_guard<std::recursive_mutex> pLock(controller_->getProcessLock());
        Process *last = controller_->getLastProcess();
        if (last != nullptr && last->getType() == MODE_BREW) {
            auto *bp = static_cast<BrewProcess *>(last);
            bp->clearLiveControlLease();
            leaseDiag = bp->getLiveLeaseDiagnostics();
            if (leaseDiag.evaluatedCount > 0) {
                ESP_LOGI(LOG_TAG, "Shot lease summary: eval=%lu shadow=%lu applied=%lu rej=%lu exp=%lu",
                         static_cast<unsigned long>(leaseDiag.evaluatedCount),
                         static_cast<unsigned long>(leaseDiag.shadowCount),
                         static_cast<unsigned long>(leaseDiag.appliedCount),
                         static_cast<unsigned long>(leaseDiag.rejectedCount),
                         static_cast<unsigned long>(leaseDiag.expiredCount));
            }
        }
    }
    // Zero-trust follow-through: only record the non-zero spline warp if LiveBrewLease actually actuated the pump.
    shotHadLiveActuation_ = (leaseDiag.appliedCount > 0u);
    lastLiveShotId_ = currentLiveShotId_;
    lastLiveRealizedSpline_ = shotHadLiveActuation_ ? shotAppliedSplineDelta_ : std::array<float, 3>{0.0f, 0.0f, 0.0f};

    AutoTuning::OnBoardRuntimeTelemetry tele = runtimeTelemetry();
    tele.lastLiveActive = false;
    tele.leaseEvaluatedCount = leaseDiag.evaluatedCount;
    tele.leaseShadowCount = leaseDiag.shadowCount;
    tele.leaseAppliedCount = leaseDiag.appliedCount;
    tele.leaseRejectedCount = leaseDiag.rejectedCount;
    tele.leaseExpiredCount = leaseDiag.expiredCount;
    {
        std::lock_guard<std::mutex> tLock(telemetryMutex_);
        cachedTelemetry_ = tele;
    }
    publishLiveTelemetryEvent(tele);
    return true;
}

AutoTuning::ShotSubmissionResult OnBoardEspressoRLPlugin::submitShot(AutoTuning::ShotRecord const &shot,
                                                                     AutoTuning::ShotDeliveryAttempt const &attempt) {
    if (!ready() || !isOnBoardSelected()) {
        return {AutoTuning::ShotSubmissionOutcome::NotConnected, "on_board_optimizer_unavailable"};
    }
    auto workShot = makePsramUnique<PendingShotWork>();
    workShot->shotId = shot.shotId;
    workShot->machineId = shot.machineId;
    workShot->beanContextId = shot.recipe.beanContextId;
    workShot->grinderContextId = shot.recipe.grinder.contextId;
    workShot->profileId = shot.profile.id;
    workShot->profileLabel = shot.profile.label;
    workShot->rawProfileHash = shot.profile.rawProfileHash;
    workShot->tasteGoal = shot.recipe.tasteGoal;
    workShot->contextKey =
        workShot->beanContextId + "|" + workShot->grinderContextId + "|" + workShot->profileId;
    workShot->recordRevision = attempt.recordRevision;
    workShot->timestamp = shot.timestamp > 0 ? shot.timestamp : EpochTime::now();
    workShot->relativeGrindSteps = shot.recipe.grinder.relativeStepsFromReference.value_or(0.0f);
    workShot->hydraulicGrindSteps = canonicalFinerGrindSteps(shot.recipe.grinder);
    workShot->higherIsCoarser = (shot.recipe.grinder.stepDirection == "higher_is_coarser");
    workShot->doseG = shot.measuredDoseG.value_or(shot.recipe.doseTargetG.value_or(18.0f));
    workShot->targetYieldG = shot.recipe.targetYieldG.value_or(36.0f);
    workShot->beverageOutG = shot.beverageOutG;
    workShot->shotTimeS = shot.shotTimeS;
    workShot->realizedSplineDelta =
        (!lastLiveShotId_.empty() && shot.shotId == lastLiveShotId_) ? lastLiveRealizedSpline_
                                                                     : std::array<float, 3>{0.0f, 0.0f, 0.0f};
    workShot->hasUsableDose = shot.hasUsableDose();
    workShot->localOptimizationEnabled = shot.localOptimizationEnabled;
    workShot->excludeFromOptimization = shot.excludeFromLocalOptimization || shot.utility;
    workShot->samples.assign(shot.samples.begin(), shot.samples.end());

    // Enqueue edge-minimized shot_record for direct Supabase upload when opted in (on-board owns cloud delivery).
    if (shot.communityUploadEnabled && !shot.utility && controller_ != nullptr &&
        controller_->getSettings().isRLCommunityUploadEnabled()) {
        if (auto *communityUpload = controller_->getCommunityUploadPort()) {
            communityUpload->enqueueShot(shot);
        }
    }

    WorkItem item;
    item.kind = WorkKind::IngestShot;
    item.shot = std::move(workShot);
    if (!enqueueWork(std::move(item))) {
        return {AutoTuning::ShotSubmissionOutcome::RetryableFailure, "on_board_queue_full"};
    }
    return {AutoTuning::ShotSubmissionOutcome::Submitted, "queued_on_board"};
}

bool OnBoardEspressoRLPlugin::submitHydraulicShot(AutoTuning::ShotRecord const &shot) {
    if (!ready() || !isOnBoardSelected() || shot.utility || shot.excludeFromLocalOptimization || shot.samples.empty()) {
        return false;
    }
    auto workShot = makePsramUnique<PendingShotWork>();
    workShot->shotId = shot.shotId;
    workShot->machineId = shot.machineId;
    workShot->timestamp = shot.timestamp > 0 ? shot.timestamp : EpochTime::now();
    workShot->relativeGrindSteps = shot.recipe.grinder.relativeStepsFromReference.value_or(0.0f);
    workShot->hydraulicGrindSteps = canonicalFinerGrindSteps(shot.recipe.grinder);
    workShot->higherIsCoarser = (shot.recipe.grinder.stepDirection == "higher_is_coarser");
    workShot->doseG = shot.measuredDoseG.value_or(shot.recipe.doseTargetG.value_or(18.0f));
    workShot->targetYieldG = shot.recipe.targetYieldG.value_or(36.0f);
    workShot->beverageOutG = shot.beverageOutG;
    workShot->shotTimeS = shot.shotTimeS;
    workShot->excludeFromOptimization = false;
    workShot->hydraulicOnly = true;
    workShot->samples.assign(shot.samples.begin(), shot.samples.end());

    WorkItem item;
    item.kind = WorkKind::IngestShot;
    item.shot = std::move(workShot);
    return enqueueWork(std::move(item));
}

void OnBoardEspressoRLPlugin::workerTaskEntry(void *arg) {
    static_cast<OnBoardEspressoRLPlugin *>(arg)->workerLoop();
}

void OnBoardEspressoRLPlugin::workerLoop() {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        for (;;) {
            WorkItem item;
            {
                std::lock_guard<std::mutex> lock(workQueueMutex_);
                if (workQueue_.empty()) {
                    break;
                }
                item = std::move(workQueue_.front());
                workQueue_.pop_front();
            }
            processWorkItem(item);
        }
    }
}

void OnBoardEspressoRLPlugin::processWorkItem(WorkItem &item) {
    switch (item.kind) {
    case WorkKind::LoadPersistedState:
        loadPersistedState();
        loadCommunityPrior();
        maybeBackfillInitialRecommendation();
        publishStatusEvent();
        break;
    case WorkKind::ReloadPrior:
        loadCommunityPrior();
        publishStatusEvent();
        break;
    case WorkKind::IngestShot:
        if (item.shot) {
            handleIngestShot(*item.shot);
        }
        break;
    case WorkKind::ProcessPreference:
        if (item.preference) {
            handleProcessPreference(*item.preference);
        }
        break;
    case WorkKind::ProposeExploration:
        proposeExplorationFallback(item.explorationSourceShotId, "_explore_probe", true);
        break;
    case WorkKind::SwitchControlMode:
        handleSwitchControlMode(item.targetControlMode);
        break;
    case WorkKind::ResetSpline:
        handleResetSpline();
        break;
    case WorkKind::PersistState:
        savePersistedState();
        publishStatusEvent();
        break;
    case WorkKind::ResetContext: {
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_) {
                workspace_->resetContext(activeContextKey(), "", "", "", "", "", AutoTuning::TasteGoal::balanced(),
                                         OnBoardOpt::controlModeFromByte(controlMode_.load(std::memory_order_acquire)));
                syncCachedTelemetryLocked();
            }
        }
        clearPersistedState();
        publishStatusEvent();
        break;
    }
    case WorkKind::RefreshStatus:
        publishStatusEvent();
        break;
    }
}

AutoTuning::OnBoardRuntimeTelemetry OnBoardEspressoRLPlugin::runtimeTelemetry() const {
    AutoTuning::OnBoardRuntimeTelemetry tele;
    {
        std::lock_guard<std::mutex> tLock(telemetryMutex_);
        tele = cachedTelemetry_;
    }
    tele.ready = workspaceReady_.load(std::memory_order_acquire);
    tele.shadowModeOnly = shadowModeOnly_.load(std::memory_order_acquire);
    tele.shadowLoggingEnabled = shadowLoggingEnabled_.load(std::memory_order_acquire);
    tele.controlMode = controlMode_.load(std::memory_order_acquire);
    tele.persistedStateLoaded = persistedStateLoaded_.load(std::memory_order_acquire);
    tele.persistenceAvailable = persistenceAvailable_.load(std::memory_order_acquire);
    tele.priorLoaded = priorLoaded_.load(std::memory_order_acquire);
    std::unique_lock<std::mutex> wLock(workspaceMutex_, std::try_to_lock);
    if (wLock.owns_lock() && workspace_) {
        tele.priorConfidence = workspace_->communityPrior.primaryConfidence();
        tele.activeSplineDelta = workspace_->activeSplineDelta;
        tele.hasPendingSplineDelta = workspace_->hasPendingSplineDelta;
        tele.pendingSplineDelta = workspace_->pendingSplineDelta;
        tele.vfeSampleCount = workspace_->histZ.size();
        tele.cpboPointCount = workspace_->points.size();
        tele.cpboComparisonCount = workspace_->comparisons.size();
        tele.lastMpcFitUs = workspace_->lastMpcFitUs;
        tele.lastCpboFitMs = workspace_->lastCpboFitMs;
    }
    return tele;
}

void OnBoardEspressoRLPlugin::syncCachedTelemetryLocked() {
    if (!workspace_) {
        return;
    }
    std::lock_guard<std::mutex> tLock(telemetryMutex_);
    cachedTelemetry_.ready = workspaceReady_.load(std::memory_order_acquire);
    cachedTelemetry_.shadowModeOnly = shadowModeOnly_.load(std::memory_order_acquire);
    cachedTelemetry_.shadowLoggingEnabled = shadowLoggingEnabled_.load(std::memory_order_acquire);
    cachedTelemetry_.controlMode = controlMode_.load(std::memory_order_acquire);
    cachedTelemetry_.persistedStateLoaded = persistedStateLoaded_.load(std::memory_order_acquire);
    cachedTelemetry_.persistenceAvailable = persistenceAvailable_.load(std::memory_order_acquire);
    cachedTelemetry_.priorLoaded = priorLoaded_.load(std::memory_order_acquire);
    cachedTelemetry_.priorConfidence = workspace_->communityPrior.primaryConfidence();
    cachedTelemetry_.activeSplineDelta = workspace_->activeSplineDelta;
    cachedTelemetry_.hasPendingSplineDelta = workspace_->hasPendingSplineDelta;
    cachedTelemetry_.pendingSplineDelta = workspace_->pendingSplineDelta;
    cachedTelemetry_.vfeSampleCount = workspace_->histZ.size();
    cachedTelemetry_.cpboPointCount = workspace_->points.size();
    cachedTelemetry_.cpboComparisonCount = workspace_->comparisons.size();
    cachedTelemetry_.lastMpcFitUs = workspace_->lastMpcFitUs;
    cachedTelemetry_.lastCpboFitMs = workspace_->lastCpboFitMs;
}

bool OnBoardEspressoRLPlugin::proposeExplorationFallback(const std::string &sourceShotId, const char *reasonSuffix,
                                                         bool onlyIfNoActiveRec) {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected()) {
        return false;
    }
    const Settings &settings = controller_->getSettings();
    if (!settings.isRLLocalOptimizationEnabled() || settings.isRLOptimizationPaused()) {
        return false;
    }
    auto *profiles = controller_->getProfileManager();
    if (profiles == nullptr) {
        return false;
    }

    struct FallbackSnapshot {
        AutoTuning::RecipeDomain domain{};
        AutoTuning::TasteGoal activeGoal = AutoTuning::TasteGoal::balanced();
        std::string selectedProfileId;
        std::string curMachineId;
        OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
        Workspace::CpboPoint anchorPt;
        std::string runId, beanId, grinderId, profileId, rawHash, resolvedSourceId;
        AutoTuning::TasteGoal goal = AutoTuning::TasteGoal::balanced();
        bool usePrior = false;
        EspressoRL::TrajectoryTastePrior priorCopy;
        std::unique_ptr<EspressoRL::CombinedHydraulicPredictor, PsramDeleter<EspressoRL::CombinedHydraulicPredictor>>
            predictorCopy;
        AutoTuning::RecommendationTargets targetCheck{};
        std::string rejectReason;
    };
    auto snap = makePsramUnique<FallbackSnapshot>();
    if (!snap) {
        return false;
    }
    snap->domain = settings.getRLRecipeDomain();
    if (!AutoTuning::activeTasteGoal(settings, snap->activeGoal)) {
        return false;
    }
    snap->selectedProfileId = profiles->getSelectedProfile().id.c_str();
    snap->curMachineId = machineId();

    bool higherIsCoarser = false;
    if (auto recipe = makePsramUnique<AutoTuning::RecipeSnapshot>()) {
        AutoTuningPayloadMetadata::captureRecipe(controller_, *recipe);
        higherIsCoarser = (recipe->grinder.stepDirection == "higher_is_coarser");
    }
    float basePeakP = 8.5f;
    float baseTailP = 5.5f;
    float baseTempC = 93.0f;
    extractProfileHydraulicSummary(controller_, basePeakP, baseTailP, baseTempC);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (onlyIfNoActiveRec && workspace_->hasLatestRecommendation) {
            return false;
        }
        if (!workspace_->hasBestPoint || workspace_->bestPointIndex >= workspace_->points.size()) {
            return false;
        }
        snap->mode = workspace_->controlMode;
        snap->anchorPt = workspace_->points[workspace_->bestPointIndex];
        snap->runId = workspace_->optimizationRunId;
        snap->beanId = workspace_->activeBeanContextId;
        snap->grinderId = workspace_->activeGrinderContextId;
        snap->profileId = workspace_->activeProfileId;
        snap->rawHash = workspace_->activeRawProfileHash;
        snap->goal = workspace_->activeTasteGoal;
        snap->resolvedSourceId =
            !sourceShotId.empty() ? sourceShotId
                                  : (!workspace_->lastShotId.empty() ? workspace_->lastShotId : snap->anchorPt.shotId);
        snap->usePrior = workspace_->communityPrior.valid && workspace_->communityPrior.approved;
        if (snap->usePrior) {
            snap->priorCopy = workspace_->communityPrior;
            snap->predictorCopy = makePsramUnique<EspressoRL::CombinedHydraulicPredictor>(workspace_->predictor);
        }
    }

    auto probeIn = makePsramUnique<EspressoRL::InitialCpboExplorationInput>();
    auto probeOut = makePsramUnique<EspressoRL::InitialCpboExplorationResult>();
    if (!probeIn || !probeOut) {
        return false;
    }
    probeIn->mode = snap->mode;
    probeIn->domain = toCoreDomain(snap->domain);
    probeIn->baselinePoint = static_cast<const EspressoRL::CpboObservedPoint &>(snap->anchorPt);
    probeIn->higherIsCoarser = higherIsCoarser;
    probeIn->communityPrior = (snap->usePrior && snap->predictorCopy) ? &snap->priorCopy : nullptr;
    probeIn->hydraulicPredictor = (snap->usePrior && snap->predictorCopy) ? snap->predictorCopy.get() : nullptr;
    probeIn->tasteGoalHash = snap->usePrior ? computeTasteGoalBucketHash(snap->goal) : 0ULL;
    probeIn->basePeakPressureBar = basePeakP;
    probeIn->baseTailPressureBar = baseTailP;
    probeIn->baseTemperatureC = baseTempC;

    if (!EspressoRL::proposeInitialCpboExploration(*probeIn, *probeOut) || !probeOut->valid) {
        return false;
    }

    snap->targetCheck.nextDoseG = static_cast<float>(probeOut->nextDoseG);
    snap->targetCheck.targetYieldG = static_cast<float>(probeOut->nextYieldG);
    snap->targetCheck.targetRatio = static_cast<float>(probeOut->nextYieldG / std::max(probeOut->nextDoseG, 0.1));
    snap->targetCheck.grindDeltaStepsFromCurrent = static_cast<float>(probeOut->nextGrindDeltaFromBaseline);
    if (!AutoTuning::validateRecommendationTargets(snap->targetCheck, snap->domain, snap->rejectReason)) {
        ESP_LOGW(LOG_TAG, "On-board exploration probe rejected by safety validator: %s", snap->rejectReason.c_str());
        return false;
    }

    const AutoTuning::Timestamp nowSec = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        return false;
    }
    rec->recommendationId = makeRecommendationId();
    rec->sourceShotId = snap->resolvedSourceId;
    rec->installId = "on_board_esp32s3";
    rec->machineId = snap->curMachineId;
    rec->beanContextId = snap->beanId;
    rec->grinderContextId = snap->grinderId;
    rec->profileId = snap->profileId;
    rec->rawProfileHash = snap->rawHash;
    rec->tasteGoal = snap->goal;
    rec->createdAt = nowSec;
    rec->updatedAt = nowSec;
    rec->mode = AutoTuning::RecommendationMode::CpboBestIncumbent;
    rec->status = AutoTuning::RecommendationStatus::Pending;
    rec->reason = std::string("on_board_") + OnBoardOpt::controlModeKey(snap->mode) +
                  (probeOut->usedCommunityPrior ? "_prior" : "") + (reasonSuffix != nullptr ? reasonSuffix : "_probe");
    rec->optimizationRunId = snap->runId;
    rec->comparisonAnchorShotId = snap->anchorPt.shotId;
    rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
    rec->preferenceFeedbackRequired = true;
    rec->grindDeltaStepsFromCurrent = snap->targetCheck.grindDeltaStepsFromCurrent;
    rec->projectedRelativeStepFromReference = static_cast<float>(probeOut->nextGrindRel);
    rec->nextDoseG = snap->targetCheck.nextDoseG;
    rec->targetYieldG = snap->targetCheck.targetYieldG;
    rec->targetRatio = snap->targetCheck.targetRatio;
    rec->confidence = static_cast<float>(probeOut->confidence);
    populateRecommendationGrinderMetadata(controller_, *rec);

    if (!AutoTuning::recommendationContextMatches(*rec, snap->curMachineId, settings.getRLBeanContextId().c_str(),
                                                  settings.getRLGrinderContextId().c_str(), snap->selectedProfileId,
                                                  snap->activeGoal)) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_ || workspace_->optimizationRunId != snap->runId) {
            return false;
        }
        if (onlyIfNoActiveRec && workspace_->hasLatestRecommendation) {
            return false;
        }
        workspace_->latestRecommendation = *rec;
        workspace_->hasLatestRecommendation = true;
        workspace_->lastRecommendationId = rec->recommendationId;
        workspace_->lastRecommendationAt = nowSec;
        workspace_->hasPendingSplineDelta = probeOut->hasSplineDelta;
        workspace_->pendingSplineDelta = probeOut->nextSplineDelta;
        workspace_->pendingSplineRecId = probeOut->hasSplineDelta ? rec->recommendationId : "";
        syncCachedTelemetryLocked();
    }

    ESP_LOGI(LOG_TAG,
             "On-board exploration probe (%s) proposed (dGrind=%.2f, dose=%.1f, yield=%.1f, prior=%d)",
             rec->reason.c_str(), rec->grindDeltaStepsFromCurrent, rec->nextDoseG, rec->targetYieldG,
             probeOut->usedCommunityPrior ? 1 : 0);

    if (settings.isRLCommunityUploadEnabled()) {
        if (auto *communityUpload = controller_->getCommunityUploadPort()) {
            communityUpload->enqueueRecommendation(*rec);
        }
    }
    if (auto *store = controller_->getAutoTuningRecordStore()) {
        store->storeRecommendation(*rec);
    }
    Event recEv;
    recEv.id = "rl:recommendation:received";
    recEv.setPayload(std::move(*rec));
    queueMainThreadEvent(std::move(recEv));
    savePersistedState();
    publishStatusEvent();
    return true;
}

void OnBoardEspressoRLPlugin::maybeBackfillInitialRecommendation() {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected()) {
        return;
    }
    bool needsBackfill = false;
    std::string sourceShotId;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        needsBackfill = !workspace_->points.empty() && workspace_->comparisons.empty() &&
                        !workspace_->hasLatestRecommendation && workspace_->lastRecommendationId.empty() &&
                        workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size() &&
                        !workspace_->activeContextKey.empty() && workspace_->activeContextKey == activeContextKey();
        if (needsBackfill) {
            sourceShotId = !workspace_->lastShotId.empty() ? workspace_->lastShotId
                                                           : workspace_->points[workspace_->bestPointIndex].shotId;
        }
    }
    if (needsBackfill) {
        proposeExplorationFallback(sourceShotId, "_initial_probe", true);
    }
}

void OnBoardEspressoRLPlugin::handleSwitchControlMode(std::uint8_t modeByte) {
    if (!workspace_) {
        return;
    }
    const OnBoardOpt::ControlMode newMode = OnBoardOpt::controlModeFromByte(modeByte);
    controlMode_.store(static_cast<std::uint8_t>(newMode), std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_->controlMode != newMode) {
            // Preserve the taste-agnostic hydraulic VFE Nyström world model while isolating CPBO runs per mode.
            workspace_->resetCpboRunOnly(newMode);
        } else if (!OnBoardOpt::modeTunesSpline(newMode)) {
            workspace_->activeSplineDelta = {0.0f, 0.0f, 0.0f};
            workspace_->hasPendingSplineDelta = false;
            workspace_->pendingSplineDelta = {0.0f, 0.0f, 0.0f};
        }
    }
    Event cleared;
    cleared.id = "rl:recommendation:cleared";
    queueMainThreadEvent(std::move(cleared));
    savePersistedState();
    publishStatusEvent();
}

void OnBoardEspressoRLPlugin::handleResetSpline() {
    if (!workspace_) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        workspace_->activeSplineDelta = {0.0f, 0.0f, 0.0f};
    }
    savePersistedState();
    publishStatusEvent();
}

bool OnBoardEspressoRLPlugin::applyLatestRecommendation(const std::string &recommendationId) {
    if (!workspace_ || controller_ == nullptr || !isOnBoardSelected() || recommendationId.empty() ||
        controller_->isActive()) {
        return false;
    }

    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        return false;
    }
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
    bool applySpline = false;
    std::array<float, 3> proposedSpline{0.0f, 0.0f, 0.0f};
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasLatestRecommendation ||
            workspace_->latestRecommendation.recommendationId != recommendationId) {
            return false;
        }
        *rec = workspace_->latestRecommendation;
        mode = workspace_->controlMode;
        applySpline = OnBoardOpt::modeTunesSpline(mode) && workspace_->hasPendingSplineDelta &&
                      workspace_->pendingSplineRecId == recommendationId;
        proposedSpline = workspace_->pendingSplineDelta;
    }

    if (rec->status != AutoTuning::RecommendationStatus::Pending &&
        rec->status != AutoTuning::RecommendationStatus::Shown) {
        return false;
    }

    const Settings &settings = controller_->getSettings();
    AutoTuning::TasteGoal goal;
    auto *profiles = controller_->getProfileManager();
    if (!profiles || !AutoTuning::activeTasteGoal(settings, goal) ||
        !AutoTuning::recommendationContextMatches(*rec, machineId(), settings.getRLBeanContextId().c_str(),
                                                   settings.getRLGrinderContextId().c_str(),
                                                   profiles->getSelectedProfile().id.c_str(), goal)) {
        ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: active context changed");
        return false;
    }

    if (applySpline && !OnBoardOpt::isValidSplineDelta(proposedSpline)) {
        ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: spline warp outside safety bounds");
        return false;
    }

    if (OnBoardOpt::modeTunesRecipe(mode)) {
        std::string reason;
        if (!AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, *rec, reason) &&
            reason != "active grinder position is unavailable") {
            ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: %s", reason.c_str());
            return false;
        }

        AutoTuning::RecommendationTargets check;
        check.nextDoseG = rec->nextDoseG;
        check.targetYieldG = rec->targetYieldG;
        check.targetRatio = rec->targetRatio;
        check.grindDeltaStepsFromCurrent = rec->grindDeltaStepsFromCurrent;
        reason.clear();
        if (!AutoTuning::validateRecommendationTargets(check, settings.getRLRecipeDomain(), reason)) {
            ESP_LOGW(LOG_TAG, "Refused on-board recommendation apply: %s", reason.c_str());
            return false;
        }

        auto profile = makePsramUnique<Profile>(profiles->getSelectedProfile());
        if (!profile || profile->id.c_str() != rec->profileId) {
            return false;
        }
        // Apply fallible profile yield write before mutating Settings so failures never half-apply.
        if (rec->targetYieldG > 0.0f) {
            if (!profile->setFinalVolumetricTarget(rec->targetYieldG, rec->nextDoseG) ||
                !profiles->saveProfile(*profile)) {
                ESP_LOGW(LOG_TAG, "Failed to update profile target yield on recommendation apply");
                return false;
            }
        }

        auto &mutableSettings = controller_->getSettings();
        // Stage intended manual grinder setting for UI display and next-shot confirmation prefill.
        // AutoTuningCapturePlugin still forces grinder.observed=false so actual follow-through is verified post-shot.
        AutoTuningPayloadMetadata::stageIntendedGrinderPosition(mutableSettings, *rec);
        if (rec->nextDoseG > 0.0f) {
            controller_->setTargetGrindVolume(rec->nextDoseG);
        }
        rec->status = AutoTuning::RecommendationStatus::Accepted;
        rec->updatedAt = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
        AutoTuningPayloadMetadata::persistRecommendationView(mutableSettings, *rec);
        mutableSettings.setRLRecipeChangedAt(EpochTime::now());
        mutableSettings.save(true);
        if (pluginManager_ != nullptr) {
            pluginManager_->trigger("rl:recipe:changed");
        }
    } else {
        rec->status = AutoTuning::RecommendationStatus::Accepted;
        rec->updatedAt = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
        auto &mutableSettings = controller_->getSettings();
        AutoTuningPayloadMetadata::persistRecommendationView(mutableSettings, *rec);
        mutableSettings.save(true);
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            workspace_->latestRecommendation = *rec;
            if (applySpline) {
                workspace_->activeSplineDelta = OnBoardOpt::quantizeSplineDelta(proposedSpline);
            } else if (!OnBoardOpt::modeTunesSpline(mode)) {
                workspace_->activeSplineDelta = {0.0f, 0.0f, 0.0f};
            }
            workspace_->hasPendingSplineDelta = false;
            workspace_->pendingSplineDelta = {0.0f, 0.0f, 0.0f};
            workspace_->pendingSplineRecId.clear();
        }
    }

    if (pluginManager_ != nullptr) {
        Event accepted;
        accepted.id = "rl:recommendation:received";
        accepted.setPayload(*rec);
        pluginManager_->trigger(accepted);
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    return true;
}

bool OnBoardEspressoRLPlugin::ignoreLatestRecommendation(const std::string &recommendationId) {
    if (!workspace_ || !isOnBoardSelected() || recommendationId.empty()) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasLatestRecommendation ||
            workspace_->latestRecommendation.recommendationId != recommendationId) {
            return false;
        }
        workspace_->latestRecommendation.status = AutoTuning::RecommendationStatus::Ignored;
        workspace_->hasLatestRecommendation = false;
        if (workspace_->pendingSplineRecId == recommendationId) {
            workspace_->hasPendingSplineDelta = false;
            workspace_->pendingSplineDelta = {0.0f, 0.0f, 0.0f};
            workspace_->pendingSplineRecId.clear();
        }
    }
    if (controller_ != nullptr) {
        auto &mutableSettings = controller_->getSettings();
        const String before = mutableSettings.getRLSavedRecommendationJson();
        AutoTuningPayloadMetadata::clearSavedRecommendationViewIfMatches(mutableSettings, recommendationId);
        if (before != mutableSettings.getRLSavedRecommendationJson()) {
            mutableSettings.save(true);
        }
    }
    if (pluginManager_ != nullptr) {
        Event cleared;
        cleared.id = "rl:recommendation:cleared";
        pluginManager_->trigger(cleared);
    }
    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    return true;
}

void OnBoardEspressoRLPlugin::handleStopBest(Event &event) {
    if (!isOnBoardSelected()) {
        return;
    }
    if (!workspace_ || controller_ == nullptr) {
        event.setInt("control_persisted", 0);
        event.setString("error", "On-board optimizer is not ready");
        return;
    }
    if (controller_->isActive()) {
        event.setInt("control_persisted", 0);
        event.setString("error", "Stop brewing before restoring the best recipe");
        return;
    }

    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        event.setInt("control_persisted", 0);
        event.setString("error", "Unable to allocate restore recommendation");
        return;
    }

    std::array<float, 3> bestSplineDelta{0.0f, 0.0f, 0.0f};
    OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (!workspace_->hasBestPoint || workspace_->bestPointIndex >= workspace_->points.size()) {
            event.setInt("control_persisted", 0);
            event.setString("error", "No recorded best shot is available in this session");
            return;
        }
        const auto &bestPt = workspace_->points[workspace_->bestPointIndex];
        rec->sourceShotId = bestPt.shotId;
        rec->comparisonAnchorShotId = bestPt.shotId;
        rec->projectedRelativeStepFromReference = static_cast<float>(bestPt.grindSteps);
        rec->nextDoseG = static_cast<float>(bestPt.doseG);
        rec->targetYieldG = static_cast<float>(bestPt.targetYieldG);
        rec->targetRatio = static_cast<float>(bestPt.targetYieldG / std::max(bestPt.doseG, 0.1));
        bestSplineDelta = bestPt.splineDelta;
        mode = workspace_->controlMode;
        rec->optimizationRunId = workspace_->optimizationRunId;
        rec->beanContextId = workspace_->activeBeanContextId;
        rec->grinderContextId = workspace_->activeGrinderContextId;
        rec->profileId = workspace_->activeProfileId;
        rec->rawProfileHash = workspace_->activeRawProfileHash;
        rec->tasteGoal = workspace_->activeTasteGoal;
    }

    auto &settings = controller_->getSettings();
    auto *profiles = controller_->getProfileManager();
    const bool applyRecipe = OnBoardOpt::modeTunesRecipe(mode);
    const bool applySpline = OnBoardOpt::modeTunesSpline(mode);
    const std::array<float, 3> restoredSpline =
        applySpline ? OnBoardOpt::quantizeSplineDelta(bestSplineDelta) : std::array<float, 3>{0.0f, 0.0f, 0.0f};

    if (applySpline && !OnBoardOpt::isValidSplineDelta(restoredSpline)) {
        event.setInt("control_persisted", 0);
        event.setString("error", "Best profile warp is outside safety bounds");
        return;
    }

    const AutoTuning::Timestamp nowSec = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
    rec->recommendationId = makeRecommendationId();
    rec->installId = "on_board_esp32s3";
    rec->machineId = machineId();
    rec->createdAt = nowSec;
    rec->updatedAt = nowSec;
    rec->mode = AutoTuning::RecommendationMode::RestoreBest;
    rec->status = AutoTuning::RecommendationStatus::Accepted;
    rec->reason = "on_board_restore_best";
    rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
    rec->preferenceFeedbackRequired = false;
    rec->grindDeltaStepsFromCurrent = 0.0f;

    if (applyRecipe) {
        std::string reason;
        if (!AutoTuningPayloadMetadata::rebaseRecommendationGrindProjection(settings, *rec, reason) &&
            reason != "active grinder position is unavailable") {
            event.setInt("control_persisted", 0);
            event.setString("error", reason.c_str());
            return;
        }

        AutoTuning::RecommendationTargets targetCheck;
        targetCheck.nextDoseG = rec->nextDoseG;
        targetCheck.targetYieldG = rec->targetYieldG;
        targetCheck.targetRatio = rec->targetRatio;
        targetCheck.grindDeltaStepsFromCurrent = rec->grindDeltaStepsFromCurrent;
        reason.clear();
        if (!AutoTuning::validateRecommendationTargets(targetCheck, settings.getRLRecipeDomain(), reason)) {
            event.setInt("control_persisted", 0);
            event.setString("error", reason.c_str());
            return;
        }

        if (!profiles) {
            event.setInt("control_persisted", 0);
            event.setString("error", "Profile manager is unavailable");
            return;
        }
        auto profile = makePsramUnique<Profile>(profiles->getSelectedProfile());
        if (!profile || (!rec->profileId.empty() && profile->id.c_str() != rec->profileId)) {
            event.setInt("control_persisted", 0);
            event.setString("error", "Selected profile does not match the best shot");
            return;
        }
        if (targetCheck.targetYieldG > 0.0f) {
            if (!profile->setFinalVolumetricTarget(targetCheck.targetYieldG, targetCheck.nextDoseG) ||
                !profiles->saveProfile(*profile)) {
                event.setInt("control_persisted", 0);
                event.setString("error", "Unable to save profile target yield");
                return;
            }
        }
        AutoTuningPayloadMetadata::stageIntendedGrinderPosition(settings, *rec);
        if (targetCheck.nextDoseG > 0.0f) {
            controller_->setTargetGrindVolume(targetCheck.nextDoseG);
        }
        settings.setRLRecipeChangedAt(EpochTime::now());
    }

    AutoTuningPayloadMetadata::persistRecommendationView(settings, *rec);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            if (applySpline) {
                workspace_->activeSplineDelta = restoredSpline;
            }
            workspace_->hasPendingSplineDelta = false;
            workspace_->pendingSplineDelta = {0.0f, 0.0f, 0.0f};
            workspace_->pendingSplineRecId.clear();
            workspace_->latestRecommendation = *rec;
            workspace_->hasLatestRecommendation = true;
            workspace_->lastRecommendationId = rec->recommendationId;
            workspace_->lastRecommendationAt = nowSec;
        }
    }

    // Freeze Dial-In (outer CPBO) cleanly while preserving Live Assist (inner 4 Hz GP-MPC).
    settings.setRLLocalOptimizationEnabled(false);
    settings.setRLOptimizationPaused(true);
    settings.setRLRestoreBestStatus("restored");
    settings.save(true);

    if (pluginManager_ != nullptr) {
        if (applyRecipe) {
            pluginManager_->trigger("rl:recipe:changed");
        }
        {
            Event recEv;
            recEv.id = "rl:recommendation:received";
            recEv.setPayload(*rec);
            pluginManager_->trigger(recEv);
        }
        pluginManager_->trigger("rl:restore:state");
        pluginManager_->trigger("rl:prompts:invalidated");
    }

    WorkItem persistWork;
    persistWork.kind = WorkKind::PersistState;
    enqueueWork(std::move(persistWork));
    event.setInt("control_persisted", 1);
}

void OnBoardEspressoRLPlugin::handleResumeExploration(Event &event) {
    if (!isOnBoardSelected() || controller_ == nullptr) {
        return;
    }
    auto &settings = controller_->getSettings();
    settings.setRLLocalOptimizationEnabled(true);
    settings.setRLOptimizationPaused(false);
    settings.setRLRestoreBestStatus("");
    settings.setRLRestoreBestRequestId("");
    settings.save(true);
    if (pluginManager_ != nullptr) {
        pluginManager_->trigger("rl:restore:state");
    }
    WorkItem refresh;
    refresh.kind = WorkKind::RefreshStatus;
    enqueueWork(std::move(refresh));
    event.setInt("control_persisted", 1);
}

void OnBoardEspressoRLPlugin::loadPersistedState() {
    if (!workspace_) {
        return;
    }
    std::vector<std::uint8_t> raw;
    bool filePresent = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        const bool dirReady = LocalAutoTuningFiles::ensureDirectory(PERSIST_DIR);
        persistenceAvailable_.store(dirReady, std::memory_order_release);
        if (!dirReady) {
            return;
        }
        const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
        if (LittleFSUtil::existsQuietly(tmpPath)) {
            bool tmpValid = false;
            File tf = LittleFS.open(tmpPath, FILE_READ);
            if (tf) {
                const size_t sz = tf.size();
                if (sz >= OnBoardStateCodec::HEADER_SIZE && sz <= OnBoardStateCodec::MAX_ENCODED_BYTES) {
                    std::vector<std::uint8_t> tmpBuf(sz);
                    if (tf.read(tmpBuf.data(), sz) == sz) {
                        OnBoardStateCodec::PersistedState check;
                        tmpValid = OnBoardStateCodec::decode(tmpBuf.data(), tmpBuf.size(), check);
                    }
                }
                tf.close();
            }
            AtomicFile::recoverPending(PERSIST_STATE_PATH, tmpValid);
        }
        if (LittleFSUtil::existsQuietly(PERSIST_STATE_PATH)) {
            File f = LittleFS.open(PERSIST_STATE_PATH, FILE_READ);
            if (f) {
                const size_t sz = f.size();
                if (sz >= OnBoardStateCodec::HEADER_SIZE && sz <= OnBoardStateCodec::MAX_ENCODED_BYTES) {
                    raw.resize(sz);
                    filePresent = (f.read(raw.data(), sz) == sz);
                }
                f.close();
            }
        }
    }

    if (!filePresent || raw.empty()) {
        return;
    }
    OnBoardStateCodec::PersistedState st;
    if (!OnBoardStateCodec::decode(raw.data(), raw.size(), st)) {
        ESP_LOGW(LOG_TAG, "Persisted on-board state failed CRC/schema validation; starting fresh");
        return;
    }

    std::unique_ptr<AutoTuning::Recommendation, PsramDeleter<AutoTuning::Recommendation>> restoredRec;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const OnBoardOpt::ControlMode configuredMode =
            OnBoardOpt::controlModeFromByte(controlMode_.load(std::memory_order_acquire));
        const OnBoardOpt::ControlMode persistedMode = OnBoardOpt::controlModeFromByte(st.controlMode);

        workspace_->activeContextKey = st.activeContextKey;
        workspace_->activeBeanContextId = st.activeBeanContextId;
        workspace_->activeGrinderContextId = st.activeGrinderContextId;
        workspace_->activeProfileId = st.activeProfileId;
        workspace_->activeProfileLabel = st.activeProfileLabel;
        workspace_->activeRawProfileHash = st.activeRawProfileHash;

        AutoTuning::TasteGoal goal;
        goal.mode = (st.tasteGoalMode == 1u) ? AutoTuning::TasteGoalMode::Custom : AutoTuning::TasteGoalMode::Balanced;
        for (std::size_t i = 0; i < AutoTuning::TASTE_GOAL_ATTRIBUTE_COUNT; ++i) {
            goal.targets[i] = static_cast<AutoTuning::TasteLevel>(st.tasteGoalTargets[i]);
        }
        workspace_->activeTasteGoal = goal.valid() ? goal : AutoTuning::TasteGoal::balanced();

        workspace_->predictor.resetAll();
        workspace_->predictor.setBevToPumpRatio(st.bevToPumpRatio);
        workspace_->hasLastShotRecipe = st.hasLastShotRecipe;
        workspace_->lastShotHydraulicGrindSteps = st.lastShotHydraulicGrindSteps;
        workspace_->lastShotDoseG = st.lastShotDoseG;
        workspace_->histZ.assign(st.histZ.begin(), st.histZ.end());
        workspace_->histY.assign(st.histY.begin(), st.histY.end());

        if (persistedMode == configuredMode) {
            workspace_->controlMode = configuredMode;
            workspace_->optimizationRunId = st.optimizationRunId;
            workspace_->activeSplineDelta =
                OnBoardOpt::modeTunesSpline(configuredMode) && OnBoardOpt::isValidSplineDelta(st.activeSplineDelta)
                    ? st.activeSplineDelta
                    : std::array<float, 3>{0.0f, 0.0f, 0.0f};
            workspace_->hasPendingSplineDelta = OnBoardOpt::modeTunesSpline(configuredMode) &&
                                                st.hasPendingSplineDelta &&
                                                OnBoardOpt::isValidSplineDelta(st.pendingSplineDelta);
            workspace_->pendingSplineDelta = workspace_->hasPendingSplineDelta
                                                 ? st.pendingSplineDelta
                                                 : std::array<float, 3>{0.0f, 0.0f, 0.0f};
            workspace_->pendingSplineRecId = workspace_->hasPendingSplineDelta ? st.pendingSplineRecId : "";

            const std::size_t rawDim = OnBoardOpt::rawDimForMode(configuredMode);
            workspace_->trustRegion.center.assign(rawDim, 0.5);
            if (st.trustDim == rawDim) {
                for (std::size_t d = 0; d < rawDim; ++d) {
                    workspace_->trustRegion.center[d] = st.trustCenter[d];
                }
            }
            workspace_->trustRegion.length = st.trustLength;
            workspace_->trustRegion.successCount = st.trustSuccesses;
            workspace_->trustRegion.failureCount = st.trustFailures;
            workspace_->trustRegion.locallyConverged = st.trustConverged;
            workspace_->trustRegion.lastAction = static_cast<EspressoRL::TrustRegionAction>(st.trustLastAction);

            workspace_->hasBestPoint = st.hasBestPoint;
            workspace_->bestPointIndex = st.bestPointIndex;
            workspace_->localShotCount = st.localShotCount;
            workspace_->lastShotId = st.lastShotId;
            workspace_->lastShotAt = st.lastShotAt;
            workspace_->lastShotTimeS = st.lastShotTimeS;
            workspace_->lastShotBeverageOutG = st.lastShotBeverageOutG;
            workspace_->lastShotTargetYieldG = st.lastShotTargetYieldG;
            workspace_->lastRecommendationId = st.lastRecommendationId;
            workspace_->lastRecommendationAt = st.lastRecommendationAt;

            workspace_->points.clear();
            workspace_->points.reserve(st.points.size());
            for (const auto &sp : st.points) {
                Workspace::CpboPoint pt;
                pt.shotId = sp.shotId;
                pt.grindSteps = sp.grindSteps;
                pt.doseG = sp.doseG;
                pt.targetYieldG = sp.targetYieldG;
                pt.beverageOutG = sp.beverageOutG;
                pt.splineDelta = sp.splineDelta;
                pt.normDim = sp.normDim;
                pt.normX = sp.normX;
                pt.phi0 = sp.phi0;
                workspace_->points.push_back(std::move(pt));
            }
            workspace_->comparisons.clear();
            workspace_->comparisons.reserve(st.comparisons.size());
            for (const auto &sc : st.comparisons) {
                workspace_->comparisons.push_back(EspressoRL::ComparisonPair{
                    sc.newIndex, sc.anchorIndex, static_cast<EspressoRL::PreferenceLabel>(sc.label)});
            }

            if (st.hasLatestRecommendation) {
                const auto &pr = st.latestRecommendation;
                const auto recMode = decodeRecMode(pr.mode);
                const auto recStatus = decodeRecStatus(pr.status);
                const bool restorableStatus =
                    (recStatus == AutoTuning::RecommendationStatus::Pending ||
                     recStatus == AutoTuning::RecommendationStatus::Shown ||
                     (recStatus == AutoTuning::RecommendationStatus::Accepted &&
                      recMode == AutoTuning::RecommendationMode::RestoreBest));
                if (restorableStatus) {
                    auto rec = makePsramUnique<AutoTuning::Recommendation>();
                    if (rec) {
                        rec->recommendationId = pr.recommendationId;
                        rec->sourceShotId = pr.sourceShotId;
                        rec->installId = "on_board_esp32s3";
                        rec->machineId = machineId();
                        rec->beanContextId = workspace_->activeBeanContextId;
                        rec->grinderContextId = workspace_->activeGrinderContextId;
                        rec->profileId = workspace_->activeProfileId;
                        rec->rawProfileHash = workspace_->activeRawProfileHash;
                        rec->tasteGoal = workspace_->activeTasteGoal;
                        rec->createdAt = pr.createdAt;
                        rec->updatedAt = pr.updatedAt;
                        rec->mode = recMode;
                        rec->status = recStatus;
                        rec->reason = pr.reason;
                        rec->optimizationRunId = workspace_->optimizationRunId;
                        rec->comparisonAnchorShotId = pr.comparisonAnchorShotId;
                        rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                        rec->preferenceFeedbackRequired = pr.preferenceFeedbackRequired;
                        rec->grindDeltaStepsFromCurrent = pr.grindDeltaStepsFromCurrent;
                        rec->projectedRelativeStepFromReference = pr.projectedRelativeStepFromReference;
                        rec->nextDoseG = pr.nextDoseG;
                        rec->targetYieldG = pr.targetYieldG;
                        rec->targetRatio = pr.targetRatio;
                        rec->confidence = pr.confidence;
                        restoredRec = std::move(rec);
                    }
                }
            }
        } else {
            // Mode changed between boots: keep hydraulic world model, start a clean CPBO run for the new mode.
            workspace_->resetCpboRunOnly(configuredMode);
        }

        if (!workspace_->histZ.empty()) {
            const float noiseStd = workspace_->predictor.physics().obsLogConductanceNoiseStd;
            workspace_->predictor.residualGP().refreshFromHistory(
                workspace_->histZ.data(), workspace_->histY.data(), workspace_->histZ.size(), noiseStd * noiseStd);
        }
        syncCachedTelemetryLocked();
    }

    // Zero-trust re-validation of any V3 persisted recommendation against current active context & safety domain.
    if (restoredRec && controller_ != nullptr) {
        const Settings &settings = controller_->getSettings();
        auto *profiles = controller_->getProfileManager();
        AutoTuning::TasteGoal activeGoal;
        AutoTuning::RecommendationTargets targetCheck;
        targetCheck.nextDoseG = restoredRec->nextDoseG;
        targetCheck.targetYieldG = restoredRec->targetYieldG;
        targetCheck.targetRatio = restoredRec->targetRatio;
        targetCheck.grindDeltaStepsFromCurrent = restoredRec->grindDeltaStepsFromCurrent;
        std::string rejectReason;
        const bool contextOk =
            profiles != nullptr && AutoTuning::activeTasteGoal(settings, activeGoal) &&
            AutoTuning::recommendationContextMatches(*restoredRec, machineId(), settings.getRLBeanContextId().c_str(),
                                                     settings.getRLGrinderContextId().c_str(),
                                                     profiles->getSelectedProfile().id.c_str(), activeGoal);
        const bool targetsOk =
            AutoTuning::validateRecommendationTargets(targetCheck, settings.getRLRecipeDomain(), rejectReason);
        if (contextOk && targetsOk) {
            populateRecommendationGrinderMetadata(controller_, *restoredRec);
            {
                std::lock_guard<std::mutex> lock(workspaceMutex_);
                if (workspace_) {
                    workspace_->latestRecommendation = *restoredRec;
                    workspace_->hasLatestRecommendation = true;
                }
            }
            if (isOnBoardSelected()) {
                Event recEv;
                recEv.id = "rl:recommendation:received";
                recEv.setPayload(*restoredRec);
                queueMainThreadEvent(std::move(recEv));
            }
        } else {
            ESP_LOGW(LOG_TAG, "Skipped restoring persisted recommendation (contextOk=%d targetsOk=%d %s)",
                     contextOk ? 1 : 0, targetsOk ? 1 : 0, rejectReason.c_str());
        }
    }

    persistedStateLoaded_.store(true, std::memory_order_release);
    ESP_LOGI(LOG_TAG, "Restored persisted on-board state (%u VFE samples, %u CPBO points, %u comparisons)",
             static_cast<unsigned>(st.histZ.size()), static_cast<unsigned>(st.points.size()),
             static_cast<unsigned>(st.comparisons.size()));
}

void OnBoardEspressoRLPlugin::loadCommunityPrior() {
    if (!workspace_) {
        return;
    }
    std::vector<std::uint8_t> raw;
    bool found = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        if (LittleFSUtil::existsQuietly(PRIOR_ARTIFACT_PATH)) {
            File f = LittleFS.open(PRIOR_ARTIFACT_PATH, FILE_READ);
            if (f) {
                const size_t sz = f.size();
                if (sz >= EspressoRL::ETP1_HEADER_SIZE && sz <= EspressoRL::ETP1_MAX_BYTES) {
                    raw.resize(sz);
                    found = (f.read(raw.data(), sz) == sz);
                }
                f.close();
            }
        }
    }
    if (!found || raw.empty()) {
        priorLoaded_.store(false, std::memory_order_release);
        return;
    }
    auto decoded = makePsramUnique<EspressoRL::TrajectoryTastePrior>();
#if defined(GAGGIMATE_ESPRESSORL_PRIOR_PUBKEY_HEX)
    std::uint8_t pinnedPubKey[EspressoRL::ED25519_PUBLIC_KEY_BYTES]{};
    const char *hexPub = GAGGIMATE_ESPRESSORL_PRIOR_PUBKEY_HEX;
    bool pubOk = (std::strlen(hexPub) == 64);
    for (std::size_t i = 0; pubOk && i < EspressoRL::ED25519_PUBLIC_KEY_BYTES; ++i) {
        auto hexVal = [](char c) -> int {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
            if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
            return -1;
        };
        const int hi = hexVal(hexPub[2 * i]);
        const int lo = hexVal(hexPub[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            pubOk = false;
        } else {
            pinnedPubKey[i] = static_cast<std::uint8_t>((hi << 4) | lo);
        }
    }
    if (!pubOk || !EspressoRL::decodeEtp1(raw.data(), raw.size(), *decoded, pinnedPubKey, true) || !decoded->approved) {
        ESP_LOGW(LOG_TAG, "Ignoring /rll/prior.bin: failed ETP1 Ed25519 signature/CRC/approval gate");
        priorLoaded_.store(false, std::memory_order_release);
        return;
    }
#else
    if (!EspressoRL::decodeEtp1(raw.data(), raw.size(), *decoded) || !decoded->approved) {
        ESP_LOGW(LOG_TAG, "Ignoring /rll/prior.bin: failed ETP1 CRC/schema/approval gate");
        priorLoaded_.store(false, std::memory_order_release);
        return;
    }
#endif
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        workspace_->communityPrior = *decoded;
    }
    priorLoaded_.store(true, std::memory_order_release);
    ESP_LOGI(LOG_TAG, "Loaded optional community J_taste prior (%u buckets, conf=%.2f)",
             static_cast<unsigned>(decoded->bucketCount), decoded->primaryConfidence());
}

bool OnBoardEspressoRLPlugin::savePersistedState() {
    if (!workspace_ || brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire)) {
        return false;
    }

    OnBoardStateCodec::PersistedState st;
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        st.activeContextKey = workspace_->activeContextKey;
        st.optimizationRunId = workspace_->optimizationRunId;
        st.activeBeanContextId = workspace_->activeBeanContextId;
        st.activeGrinderContextId = workspace_->activeGrinderContextId;
        st.activeProfileId = workspace_->activeProfileId;
        st.activeProfileLabel = workspace_->activeProfileLabel;
        st.activeRawProfileHash = workspace_->activeRawProfileHash;

        st.controlMode = static_cast<std::uint8_t>(workspace_->controlMode);
        st.tasteGoalMode = (workspace_->activeTasteGoal.mode == AutoTuning::TasteGoalMode::Custom) ? 1u : 0u;
        for (std::size_t i = 0; i < AutoTuning::TASTE_GOAL_ATTRIBUTE_COUNT; ++i) {
            st.tasteGoalTargets[i] = static_cast<std::uint8_t>(workspace_->activeTasteGoal.targets[i]);
        }

        st.bevToPumpRatio = workspace_->predictor.bevToPumpRatio();
        st.hasLastShotRecipe = workspace_->hasLastShotRecipe;
        st.lastShotHydraulicGrindSteps = workspace_->lastShotHydraulicGrindSteps;
        st.lastShotDoseG = workspace_->lastShotDoseG;
        st.activeSplineDelta = workspace_->activeSplineDelta;
        st.hasPendingSplineDelta = workspace_->hasPendingSplineDelta;
        st.pendingSplineDelta = workspace_->pendingSplineDelta;
        st.pendingSplineRecId = workspace_->pendingSplineRecId;

        const std::size_t rawDim = OnBoardOpt::rawDimForMode(workspace_->controlMode);
        st.trustDim = static_cast<std::uint8_t>(rawDim);
        st.trustCenter.fill(0.5);
        for (std::size_t d = 0; d < std::min(rawDim, workspace_->trustRegion.center.size()); ++d) {
            st.trustCenter[d] = workspace_->trustRegion.center[d];
        }
        st.trustLength = workspace_->trustRegion.length;
        st.trustSuccesses = workspace_->trustRegion.successCount;
        st.trustFailures = workspace_->trustRegion.failureCount;
        st.trustConverged = workspace_->trustRegion.locallyConverged;
        st.trustLastAction = static_cast<std::uint8_t>(workspace_->trustRegion.lastAction);

        st.hasBestPoint = workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size();
        st.bestPointIndex = st.hasBestPoint ? static_cast<std::uint16_t>(workspace_->bestPointIndex) : 0u;
        st.localShotCount = workspace_->localShotCount;
        st.lastShotId = workspace_->lastShotId;
        st.lastShotAt = workspace_->lastShotAt;
        st.lastShotTimeS = workspace_->lastShotTimeS;
        st.lastShotBeverageOutG = workspace_->lastShotBeverageOutG;
        st.lastShotTargetYieldG = workspace_->lastShotTargetYieldG;
        st.lastRecommendationId = workspace_->lastRecommendationId;
        st.lastRecommendationAt = workspace_->lastRecommendationAt;

        st.histZ.assign(workspace_->histZ.begin(), workspace_->histZ.end());
        st.histY.assign(workspace_->histY.begin(), workspace_->histY.end());
        st.points.reserve(workspace_->points.size());
        for (const auto &pt : workspace_->points) {
            OnBoardStateCodec::PersistedPoint sp;
            sp.shotId = pt.shotId;
            sp.grindSteps = pt.grindSteps;
            sp.doseG = pt.doseG;
            sp.targetYieldG = pt.targetYieldG;
            sp.beverageOutG = pt.beverageOutG;
            sp.splineDelta = pt.splineDelta;
            sp.normDim = pt.normDim;
            sp.normX = pt.normX;
            sp.phi0 = pt.phi0;
            st.points.push_back(std::move(sp));
        }
        st.comparisons.reserve(workspace_->comparisons.size());
        for (const auto &cmp : workspace_->comparisons) {
            st.comparisons.push_back(OnBoardStateCodec::PersistedComparison{
                static_cast<std::uint16_t>(cmp.newIdx), static_cast<std::uint16_t>(cmp.anchorIdx),
                static_cast<std::uint8_t>(cmp.label)});
        }

        const auto &lr = workspace_->latestRecommendation;
        const bool persistRec =
            workspace_->hasLatestRecommendation && !lr.recommendationId.empty() &&
            (lr.status == AutoTuning::RecommendationStatus::Pending ||
             lr.status == AutoTuning::RecommendationStatus::Shown ||
             lr.status == AutoTuning::RecommendationStatus::Accepted);
        st.hasLatestRecommendation = persistRec;
        if (persistRec) {
            auto &pr = st.latestRecommendation;
            pr.recommendationId = lr.recommendationId;
            pr.sourceShotId = lr.sourceShotId;
            pr.comparisonAnchorShotId = lr.comparisonAnchorShotId;
            pr.reason = lr.reason;
            pr.createdAt = lr.createdAt;
            pr.updatedAt = lr.updatedAt;
            pr.mode = encodeRecMode(lr.mode);
            pr.status = encodeRecStatus(lr.status);
            pr.grindDeltaStepsFromCurrent = lr.grindDeltaStepsFromCurrent;
            pr.projectedRelativeStepFromReference = lr.projectedRelativeStepFromReference;
            pr.nextDoseG = lr.nextDoseG;
            pr.targetYieldG = lr.targetYieldG;
            pr.targetRatio = lr.targetRatio;
            pr.confidence = std::clamp(lr.confidence.value_or(0.0f), 0.0f, 1.0f);
            pr.preferenceFeedbackRequired = lr.preferenceFeedbackRequired;
        }
    }

    std::vector<std::uint8_t> bytes;
    if (!OnBoardStateCodec::encode(st, bytes)) {
        ESP_LOGW(LOG_TAG, "Failed to encode on-board state for persistence");
        return false;
    }

    bool ok = false;
    {
        auto flashLease = StorageCoordinator::instance().acquireFlash();
        if (LocalAutoTuningFiles::ensureDirectory(PERSIST_DIR)) {
            const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
            File f = LittleFS.open(tmpPath, FILE_WRITE);
            if (f) {
                const size_t written = f.write(bytes.data(), bytes.size());
                f.flush();
                f.close();
                if (written == bytes.size()) {
                    ok = AtomicFile::commit(PERSIST_STATE_PATH);
                } else {
                    LittleFS.remove(tmpPath);
                }
            }
        }
    }
    persistenceAvailable_.store(ok, std::memory_order_release);
    if (ok) {
        persistedStateLoaded_.store(true, std::memory_order_release);
    }
    return ok;
}

void OnBoardEspressoRLPlugin::clearPersistedState() {
    auto flashLease = StorageCoordinator::instance().acquireFlash();
    const String tmpPath = AtomicFile::temporaryPath(PERSIST_STATE_PATH);
    const String bakPath = AtomicFile::backupPath(PERSIST_STATE_PATH);
    if (LittleFSUtil::existsQuietly(PERSIST_STATE_PATH)) {
        LittleFS.remove(PERSIST_STATE_PATH);
    }
    if (LittleFSUtil::existsQuietly(tmpPath)) {
        LittleFS.remove(tmpPath);
    }
    if (LittleFSUtil::existsQuietly(bakPath)) {
        LittleFS.remove(bakPath);
    }
    persistedStateLoaded_.store(false, std::memory_order_release);
}

void OnBoardEspressoRLPlugin::publishLiveTelemetryEvent(const AutoTuning::OnBoardRuntimeTelemetry &t) {
    if (!isOnBoardSelected()) {
        return;
    }
    Event ev;
    ev.id = "rl:onboard:live";
    ev.setInt("shadow_only", t.shadowModeOnly ? 1 : 0);
    ev.setInt("active", t.lastLiveActive ? 1 : 0);
    ev.setInt("mode", static_cast<int>(t.lastLiveMode));
    ev.setFloat("base_p", t.lastBasePressureBar);
    ev.setFloat("mpc_p", t.lastMpcPressureBar);
    ev.setFloat("base_q", t.lastBaseFlowMlS);
    ev.setFloat("mpc_q", t.lastMpcFlowMlS);
    ev.setFloat("kf_offset", t.lastKfOffset);
    ev.setInt("mpc_us", static_cast<int>(t.lastMpcFitUs));
    ev.setInt("eval_count", static_cast<int>(t.leaseEvaluatedCount));
    ev.setInt("shadow_count", static_cast<int>(t.leaseShadowCount));
    ev.setInt("applied_count", static_cast<int>(t.leaseAppliedCount));
    ev.setInt("rejected_count", static_cast<int>(t.leaseRejectedCount));
    ev.setInt("expired_count", static_cast<int>(t.leaseExpiredCount));
    queueMainThreadEvent(std::move(ev));
}

void OnBoardEspressoRLPlugin::handleIngestShot(PendingShotWork const &shot) {
    if (!workspace_ || controller_ == nullptr) {
        return;
    }
    auto prefReq = makePsramUnique<AutoTuning::PreferenceRequest>();
    bool hasPrefReq = false;
    std::unique_ptr<AutoTuning::Recommendation, PsramDeleter<AutoTuning::Recommendation>> initialProbeRec;
    const OnBoardOpt::ControlMode currentMode =
        OnBoardOpt::controlModeFromByte(controlMode_.load(std::memory_order_acquire));
    float basePeakP = 8.5f;
    float baseTailP = 5.5f;
    float baseTempC = 93.0f;
    if (!shot.hydraulicOnly && shot.localOptimizationEnabled && !shot.excludeFromOptimization) {
        extractProfileHydraulicSummary(controller_, basePeakP, baseTailP, baseTempC);
    }

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const AutoTuning::Timestamp prevLastShotAt = workspace_->lastShotAt;
        if (!shot.hydraulicOnly && shot.localOptimizationEnabled) {
            if (workspace_->activeContextKey != shot.contextKey) {
                workspace_->resetContext(shot.contextKey, shot.beanContextId, shot.grinderContextId, shot.profileId,
                                         shot.profileLabel, shot.rawProfileHash, shot.tasteGoal, currentMode);
            } else if (workspace_->controlMode != currentMode) {
                workspace_->resetCpboRunOnly(currentMode);
            }

            workspace_->lastShotId = shot.shotId;
            workspace_->lastShotAt = shot.timestamp;
            workspace_->lastShotTimeS = shot.shotTimeS;
            workspace_->lastShotBeverageOutG = shot.beverageOutG;
            workspace_->lastShotTargetYieldG = shot.targetYieldG;
        }
        workspace_->hasLastShotRecipe = true;
        workspace_->lastShotHydraulicGrindSteps = shot.hydraulicGrindSteps;
        workspace_->lastShotDoseG = shot.doseG;

        // 1. Update hydraulic VFE Nyström GP + bev/pump ratio from shot telemetry via EspressoRLCore.
        if (!shot.samples.empty() && !shot.excludeFromOptimization) {
            const std::size_t n = shot.samples.size();
            std::vector<EspressoRL::HydraulicShotSample, PsramStlAllocator<EspressoRL::HydraulicShotSample>> hSamples(n);
            for (std::size_t i = 0; i < n; ++i) {
                const auto &s = shot.samples[i];
                hSamples[i].pressureBar = s.pressure;
                hSamples[i].pumpFlowMlS = s.pumpFlow;
                hSamples[i].measuredFlowGS = s.measuredFlow;
                hSamples[i].rawFlowGS = s.flow;
                hSamples[i].weightG = s.weight;
                hSamples[i].waterPumpedMl = s.waterPumped.value_or(0.0f);
                hSamples[i].targetPressureBar = s.targetPressure;
                hSamples[i].targetFlowMlS = s.targetFlow;
                hSamples[i].valveOpen = s.valveOpen;
                hSamples[i].systemInfo = static_cast<std::uint8_t>(s.systemInfo & 0xFFu);
            }
            std::vector<float, PsramStlAllocator<float>> qPump(n), qBev(n), residBuf(n);
            std::vector<uint8_t, PsramStlAllocator<uint8_t>> mask(n, 0);
            std::vector<EspressoRL::FeatureVec4, PsramStlAllocator<EspressoRL::FeatureVec4>> featBuf(n);
            const std::size_t residCount = EspressoRL::extractHydraulicShotResiduals(
                hSamples.data(), n, shot.hydraulicGrindSteps, shot.doseG, workspace_->predictor.physics(), qPump.data(),
                qBev.data(), mask.data(), featBuf.data(), residBuf.data());
            for (std::size_t i = 0; i < residCount; ++i) {
                if (workspace_->histZ.size() >= MAX_HYDRAULIC_HISTORY) {
                    workspace_->histZ.erase(workspace_->histZ.begin());
                    workspace_->histY.erase(workspace_->histY.begin());
                }
                workspace_->histZ.push_back(featBuf[i]);
                workspace_->histY.push_back(residBuf[i]);
            }
            workspace_->predictor.updateBevToPumpRatio(qPump.data(), qBev.data(), mask.data(), n);
            if (!workspace_->histZ.empty()) {
                const float noiseStd = workspace_->predictor.physics().obsLogConductanceNoiseStd;
                workspace_->predictor.residualGP().refreshFromHistory(
                    workspace_->histZ.data(), workspace_->histY.data(), workspace_->histZ.size(), noiseStd * noiseStd);
            }
        }

        // 2. Register recipe / spline point for CPBO and construct a pairwise preference prompt against incumbent anchor.
        if (!shot.hydraulicOnly && shot.localOptimizationEnabled && !shot.excludeFromOptimization &&
            shot.hasUsableDose && workspace_->findPointByShotId(shot.shotId) < 0) {
            const AutoTuning::RecipeDomain domain = controller_->getSettings().getRLRecipeDomain();
            auto pt = makePsramUnique<Workspace::CpboPoint>();
            const bool pointBuilt =
                pt && EspressoRL::buildCpboObservedPoint(currentMode, toCoreDomain(domain), shot.relativeGrindSteps,
                                                         shot.doseG, shot.targetYieldG, shot.beverageOutG,
                                                         shot.realizedSplineDelta, *pt);
            if (pointBuilt) {
                pt->shotId = shot.shotId;
                pt->timestamp = shot.timestamp;
                if (shot.samples.size() >= 2) {
                    std::vector<EspressoRL::TrajectorySamplePoint, PsramStlAllocator<EspressoRL::TrajectorySamplePoint>>
                        tPts(shot.samples.size());
                    for (std::size_t i = 0; i < shot.samples.size(); ++i) {
                        const auto &s = shot.samples[i];
                        tPts[i].elapsedS = static_cast<float>(s.elapsedMs) / 1000.0f;
                        tPts[i].pressureBar = s.pressure;
                        tPts[i].beverageFlowGS = selectBeverageFlowGS(s);
                        tPts[i].weightG = s.weight;
                        tPts[i].temperatureC = s.temperature;
                        tPts[i].valveOpen = s.valveOpen;
                        tPts[i].systemInfo = static_cast<std::uint8_t>(s.systemInfo & 0xFFu);
                    }
                    pt->hasTrajectoryFeatures = EspressoRL::extractTrajectoryFeatures(
                        tPts.data(), tPts.size(), shot.doseG, shot.beverageOutG, shot.shotTimeS, pt->trajFeatures);
                }

                if (workspace_->points.size() >= MAX_CPBO_POINTS) {
                    workspace_->points.erase(workspace_->points.begin());
                    if (workspace_->bestPointIndex > 0) {
                        --workspace_->bestPointIndex;
                    }
                    std::vector<EspressoRL::ComparisonPair> shifted;
                    shifted.reserve(workspace_->comparisons.size());
                    for (const auto &c : workspace_->comparisons) {
                        if (c.newIdx > 0 && c.anchorIdx > 0) {
                            shifted.push_back({c.newIdx - 1, c.anchorIdx - 1, c.label});
                        }
                    }
                    workspace_->comparisons.swap(shifted);
                }
                const std::size_t newIdx = workspace_->points.size();
                workspace_->points.push_back(*pt);
                workspace_->localShotCount += 1;

                if (!workspace_->hasBestPoint) {
                    workspace_->bestPointIndex = newIdx;
                    workspace_->hasBestPoint = true;
                    workspace_->trustRegion.center.assign(pt->normX.begin(), pt->normX.begin() + pt->normDim);

                    // Propose a domain-clamped, safety-validated Shot #2 exploration recommendation across
                    // all 3 control modes (RecipeOnly, SplineOnly, Joint6D) so Shot #2 contrasts cleanly.
                    auto probeIn = makePsramUnique<EspressoRL::InitialCpboExplorationInput>();
                    auto probeOut = makePsramUnique<EspressoRL::InitialCpboExplorationResult>();
                    if (probeIn && probeOut) {
                        probeIn->mode = currentMode;
                        probeIn->domain = toCoreDomain(domain);
                        probeIn->baselinePoint = static_cast<const EspressoRL::CpboObservedPoint &>(*pt);
                        probeIn->higherIsCoarser = shot.higherIsCoarser;
                        const bool usePrior =
                            workspace_->communityPrior.valid && workspace_->communityPrior.approved;
                        probeIn->communityPrior = usePrior ? &workspace_->communityPrior : nullptr;
                        probeIn->hydraulicPredictor = usePrior ? &workspace_->predictor : nullptr;
                        probeIn->tasteGoalHash = usePrior ? computeTasteGoalBucketHash(shot.tasteGoal) : 0ULL;
                        probeIn->basePeakPressureBar = basePeakP;
                        probeIn->baseTailPressureBar = baseTailP;
                        probeIn->baseTemperatureC = baseTempC;

                        if (EspressoRL::proposeInitialCpboExploration(*probeIn, *probeOut) && probeOut->valid) {
                            AutoTuning::RecommendationTargets targetCheck;
                            targetCheck.nextDoseG = static_cast<float>(probeOut->nextDoseG);
                            targetCheck.targetYieldG = static_cast<float>(probeOut->nextYieldG);
                            targetCheck.targetRatio =
                                static_cast<float>(probeOut->nextYieldG / std::max(probeOut->nextDoseG, 0.1));
                            targetCheck.grindDeltaStepsFromCurrent =
                                static_cast<float>(probeOut->nextGrindDeltaFromBaseline);
                            std::string rejectReason;
                            if (AutoTuning::validateRecommendationTargets(targetCheck, domain, rejectReason)) {
                                const AutoTuning::Timestamp nowSec =
                                    std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
                                auto rec = makePsramUnique<AutoTuning::Recommendation>();
                                if (rec) {
                                    rec->recommendationId = makeRecommendationId();
                                    rec->sourceShotId = shot.shotId;
                                    rec->installId = "on_board_esp32s3";
                                    rec->machineId = shot.machineId.empty() ? machineId() : shot.machineId;
                                    rec->beanContextId = shot.beanContextId;
                                    rec->grinderContextId = shot.grinderContextId;
                                    rec->profileId = shot.profileId;
                                    rec->rawProfileHash = shot.rawProfileHash;
                                    rec->tasteGoal = shot.tasteGoal;
                                    rec->createdAt = nowSec;
                                    rec->updatedAt = nowSec;
                                    rec->mode = AutoTuning::RecommendationMode::CpboBestIncumbent;
                                    rec->status = AutoTuning::RecommendationStatus::Pending;
                                    rec->reason = std::string("on_board_") + OnBoardOpt::controlModeKey(currentMode) +
                                                  (probeOut->usedCommunityPrior ? "_initial_prior_probe"
                                                                                : "_initial_probe");
                                    rec->optimizationRunId = workspace_->optimizationRunId;
                                    rec->comparisonAnchorShotId = shot.shotId;
                                    rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                                    rec->preferenceFeedbackRequired = true;
                                    rec->grindDeltaStepsFromCurrent = targetCheck.grindDeltaStepsFromCurrent;
                                    rec->projectedRelativeStepFromReference =
                                        static_cast<float>(probeOut->nextGrindRel);
                                    rec->nextDoseG = targetCheck.nextDoseG;
                                    rec->targetYieldG = targetCheck.targetYieldG;
                                    rec->targetRatio = targetCheck.targetRatio;
                                    rec->confidence = static_cast<float>(probeOut->confidence);
                                    populateRecommendationGrinderMetadata(controller_, *rec);

                                    workspace_->latestRecommendation = *rec;
                                    workspace_->hasLatestRecommendation = true;
                                    workspace_->lastRecommendationId = rec->recommendationId;
                                    workspace_->lastRecommendationAt = nowSec;
                                    workspace_->hasPendingSplineDelta = probeOut->hasSplineDelta;
                                    workspace_->pendingSplineDelta = probeOut->nextSplineDelta;
                                    workspace_->pendingSplineRecId =
                                        probeOut->hasSplineDelta ? rec->recommendationId : "";
                                    initialProbeRec = std::move(rec);
                                }
                            } else {
                                ESP_LOGW(LOG_TAG, "On-board Shot #1 probe rejected by safety validator: %s",
                                         rejectReason.c_str());
                            }
                        }
                    }
                } else if (workspace_->bestPointIndex < workspace_->points.size() &&
                           workspace_->bestPointIndex != newIdx && prefReq) {
                    const auto &anchor = workspace_->points[workspace_->bestPointIndex];
                    *prefReq = AutoTuning::PreferenceRequest{};
                    prefReq->recommendationId = workspace_->lastRecommendationId;
                    prefReq->installId = "on_board_esp32s3";
                    prefReq->optimizationRunId = workspace_->optimizationRunId;
                    prefReq->newShotId = shot.shotId;
                    prefReq->anchorShotId = anchor.shotId;
                    prefReq->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                    prefReq->tasteGoal = workspace_->activeTasteGoal;
                    auto ancSum = makePsramUnique<AutoTuning::PreferenceAnchorSummary>();
                    if (ancSum) {
                        ancSum->timestamp = (anchor.timestamp > 0) ? anchor.timestamp : prevLastShotAt;
                        ancSum->relativeGrindSteps = static_cast<float>(anchor.grindSteps);
                        ancSum->doseG = static_cast<float>(anchor.doseG);
                        ancSum->targetYieldG = static_cast<float>(anchor.targetYieldG);
                        if (anchor.beverageOutG > 0.0) {
                            ancSum->beverageOutG = static_cast<float>(anchor.beverageOutG);
                        }
                        ancSum->profileLabel = workspace_->activeProfileLabel;
                        prefReq->anchor = *ancSum;
                    }
                    if (prefReq->valid()) {
                        workspace_->hasLatestRecommendation = false;
                        hasPrefReq = true;
                    }
                }
            }
        }
        syncCachedTelemetryLocked();
    }

    if (shot.hydraulicOnly) {
        savePersistedState();
        publishStatusEvent();
        return;
    }

    // Emit canonical shot delivery acknowledgement so LocalAutoTuningStore transitions cleanly.
    if (auto ack = makePsramUnique<AutoTuning::ShotDeliveryAcknowledgement>()) {
        ack->shotId = shot.shotId;
        ack->machineId = shot.machineId.empty() ? machineId() : shot.machineId;
        ack->recordRevision = shot.recordRevision;
        ack->outcome = "accepted";
        ack->reason = "ingested_on_board";
        ack->timestamp = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
        if (hasPrefReq && prefReq) {
            ack->preferenceRequest = *prefReq;
        }

        Event ackEv;
        ackEv.id = "rl:shot:delivery:ack";
        ackEv.setString("shot_id", ack->shotId.c_str());
        ackEv.setString("outcome", ack->outcome.c_str());
        ackEv.setString("reason", ack->reason.c_str());
        ackEv.setInt("retryable", 0);
        ackEv.setInt64("timestamp", ack->timestamp);
        ackEv.setPayload(std::move(*ack));
        queueMainThreadEvent(std::move(ackEv));
    }

    if (initialProbeRec) {
        if (controller_->getSettings().isRLCommunityUploadEnabled()) {
            if (auto *communityUpload = controller_->getCommunityUploadPort()) {
                communityUpload->enqueueRecommendation(*initialProbeRec);
            }
        }
        if (auto *store = controller_->getAutoTuningRecordStore()) {
            store->storeRecommendation(*initialProbeRec);
        }
        Event recEv;
        recEv.id = "rl:recommendation:received";
        recEv.setPayload(std::move(*initialProbeRec));
        queueMainThreadEvent(std::move(recEv));
    }

    savePersistedState();
    publishStatusEvent();
}

void OnBoardEspressoRLPlugin::handleProcessPreference(AutoTuning::PreferenceFeedback const &feedback) {
    if (!workspace_ || controller_ == nullptr) {
        return;
    }

    // Snapshot domain & copy CPBO data into PSRAM under lock (keeps worker stack frame compact),
    // then run CPBO optimization cooperatively on Core 1.
    struct PrefSnapshot {
        AutoTuning::RecipeDomain domain{};
        OnBoardOpt::ControlMode mode = OnBoardOpt::ControlMode::RecipeOnly;
        std::vector<Workspace::CpboPoint> pointsCopy;
        std::vector<EspressoRL::ComparisonPair> compsCopy;
        EspressoRL::Level1TrustRegionState trState;
        std::size_t anchorIdx = 0;
        std::string runId, beanId, grinderId, profileId, rawHash, sourceShotId;
        AutoTuning::TasteGoal goal = AutoTuning::TasteGoal::balanced();
        EspressoRL::TrajectoryTastePrior priorCopy;
        std::unique_ptr<EspressoRL::CombinedHydraulicPredictor, PsramDeleter<EspressoRL::CombinedHydraulicPredictor>>
            predictorCopy;
        AutoTuning::RecommendationTargets targetCheck{};
        std::string rejectReason;
    };
    auto snap = makePsramUnique<PrefSnapshot>();
    if (!snap) {
        return;
    }
    snap->domain = controller_->getSettings().getRLRecipeDomain();
    float basePeakP = 8.5f;
    float baseTailP = 5.5f;
    float baseTempC = 93.0f;
    extractProfileHydraulicSummary(controller_, basePeakP, baseTailP, baseTempC);

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        const int newIdx = workspace_->findPointByShotId(feedback.newShotId);
        const int ancIdx = workspace_->findPointByShotId(feedback.anchorShotId);
        if (newIdx < 0 || ancIdx < 0 || newIdx == ancIdx) {
            ESP_LOGW(LOG_TAG, "Skipping preference comparison: shot not found in active on-board run");
            return;
        }
        snap->mode = workspace_->controlMode;
        snap->priorCopy = workspace_->communityPrior;
        if (snap->priorCopy.valid && snap->priorCopy.approved) {
            snap->predictorCopy = makePsramUnique<EspressoRL::CombinedHydraulicPredictor>(workspace_->predictor);
        }
        const std::size_t rawDim = OnBoardOpt::rawDimForMode(snap->mode);
        const EspressoRL::PreferenceLabel lbl = mapPreferenceLabel(feedback.label);
        if (workspace_->comparisons.size() >= MAX_CPBO_COMPARISONS) {
            workspace_->comparisons.erase(workspace_->comparisons.begin());
        }
        workspace_->comparisons.push_back(
            EspressoRL::ComparisonPair{static_cast<std::size_t>(newIdx), static_cast<std::size_t>(ancIdx), lbl});

        if (lbl == EspressoRL::PreferenceLabel::NEW_BETTER) {
            workspace_->bestPointIndex = static_cast<std::size_t>(newIdx);
            workspace_->hasBestPoint = true;
        }

        const EspressoRL::TrustRegionConfig trCfg;
        auto nextTr = makePsramUnique<EspressoRL::Level1TrustRegionState>();
        const auto &newPt = workspace_->points[static_cast<std::size_t>(newIdx)];
        std::vector<double> newCenter(newPt.normX.begin(), newPt.normX.begin() + rawDim);
        if (workspace_->trustRegion.center.size() != rawDim) {
            workspace_->trustRegion.center.assign(rawDim, 0.5);
        }
        if (nextTr && EspressoRL::updateLevel1TrustRegion(workspace_->trustRegion, lbl, newCenter, trCfg, *nextTr)) {
            workspace_->trustRegion = *nextTr;
        }

        snap->pointsCopy = workspace_->points;
        snap->compsCopy = workspace_->comparisons;
        snap->trState = workspace_->trustRegion;
        snap->anchorIdx = workspace_->bestPointIndex;
        snap->runId = workspace_->optimizationRunId;
        snap->beanId = workspace_->activeBeanContextId;
        snap->grinderId = workspace_->activeGrinderContextId;
        snap->profileId = workspace_->activeProfileId;
        snap->rawHash = workspace_->activeRawProfileHash;
        snap->sourceShotId = feedback.newShotId;
        snap->goal = workspace_->activeTasteGoal;
        syncCachedTelemetryLocked();
    }

    // Persist the recorded comparison immediately so it can never be lost if CPBO is aborted or power cycles.
    savePersistedState();

    if (snap->pointsCopy.size() < 2 || snap->compsCopy.empty() || snap->anchorIdx >= snap->pointsCopy.size()) {
        publishStatusEvent();
        return;
    }

    if (feedback.label != AutoTuning::PreferenceLabel::Abstain &&
        controller_->getSettings().isRLCommunityUploadEnabled()) {
        if (auto *communityUpload = controller_->getCommunityUploadPort()) {
            auto normalizedFeedback = makePsramUnique<AutoTuning::PreferenceFeedback>(feedback);
            auto compCtx = makePsramUnique<AutoTuning::CommunityComparisonContext>();
            if (normalizedFeedback && compCtx) {
                if (normalizedFeedback->optimizationRunId.empty()) {
                    normalizedFeedback->optimizationRunId = snap->runId;
                }
                if (normalizedFeedback->comparisonMode == AutoTuning::ComparisonMode::None) {
                    normalizedFeedback->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
                }
                if (!normalizedFeedback->tasteGoal.valid()) {
                    normalizedFeedback->tasteGoal = snap->goal;
                }
                compCtx->machineId = machineId();
                compCtx->beanContextId = snap->beanId;
                compCtx->grinderContextId = snap->grinderId;
                compCtx->profileId = snap->profileId;
                compCtx->rawProfileHash = snap->rawHash;
                compCtx->createdAt = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
                communityUpload->enqueueComparison(*normalizedFeedback, *compCtx);
            }
        }
    }

    std::vector<EspressoRL::CpboObservedPoint> obsPoints;
    obsPoints.reserve(snap->pointsCopy.size());
    for (const auto &pt : snap->pointsCopy) {
        obsPoints.push_back(static_cast<const EspressoRL::CpboObservedPoint &>(pt));
    }

    YieldContext yCtx;
    yCtx.brewActive = &brewActive_;
    yCtx.otaActive = &otaActive_;
    yCtx.startedAtMs = millis();
    yCtx.lastYieldMs = yCtx.startedAtMs;

    const bool usePrior = snap->priorCopy.valid && snap->priorCopy.approved;
    auto stepIn = makePsramUnique<EspressoRL::CpboStepInput>();
    auto stepOut = makePsramUnique<EspressoRL::CpboStepResult>();
    if (!stepIn || !stepOut) {
        return;
    }
    stepIn->mode = snap->mode;
    stepIn->domain = toCoreDomain(snap->domain);
    stepIn->points = obsPoints.data();
    stepIn->pointCount = obsPoints.size();
    stepIn->comparisons = snap->compsCopy.data();
    stepIn->comparisonCount = snap->compsCopy.size();
    stepIn->anchorIndex = snap->anchorIdx;
    stepIn->trustRegion = snap->trState;
    stepIn->gpConfig.maxOuterIters = 35;
    stepIn->mesConfig.posteriorMaxFunctionSamples = 256;
    stepIn->mesConfig.gumbelMaximumSamples = 1000;
    stepIn->mesConfig.maximumValueBins = 8;
    stepIn->mesSeed = static_cast<std::uint64_t>(snap->compsCopy.size() + 17u);
    stepIn->communityPrior = usePrior ? &snap->priorCopy : nullptr;
    stepIn->hydraulicPredictor = usePrior ? snap->predictorCopy.get() : nullptr;
    stepIn->tasteGoalHash = usePrior ? computeTasteGoalBucketHash(snap->goal) : 0ULL;
    stepIn->basePeakPressureBar = basePeakP;
    stepIn->baseTailPressureBar = baseTailP;
    stepIn->baseTemperatureC = baseTempC;

    if (!EspressoRL::runOnBoardCpboStep(*stepIn, *stepOut, cooperativeYieldCallback, &yCtx) || stepOut->cancelled) {
        const uint32_t abortedMs = static_cast<uint32_t>(millis() - yCtx.startedAtMs);
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_) {
                workspace_->lastCpboFitMs = abortedMs;
                workspace_->lastCpboCancelled = stepOut->cancelled;
                syncCachedTelemetryLocked();
            }
        }
        const bool externallyCancelled =
            brewActive_.load(std::memory_order_acquire) || otaActive_.load(std::memory_order_acquire);
        ESP_LOGW(LOG_TAG, "On-board CPBO fit %s after %lu ms (external=%d)",
                 stepOut->cancelled ? "cooperatively aborted" : "failed", static_cast<unsigned long>(abortedMs),
                 externallyCancelled ? 1 : 0);
        if (!externallyCancelled && proposeExplorationFallback(snap->sourceShotId, "_fallback_probe", false)) {
            return;
        }
        publishStatusEvent();
        return;
    }

    const uint32_t fitMs = static_cast<uint32_t>(millis() - yCtx.startedAtMs);
    const auto &anchorPt = snap->pointsCopy[snap->anchorIdx];

    auto targetCheck = makePsramUnique<AutoTuning::RecommendationTargets>();
    if (!targetCheck) {
        publishStatusEvent();
        return;
    }
    targetCheck->nextDoseG = static_cast<float>(stepOut->nextDoseG);
    targetCheck->targetYieldG = static_cast<float>(stepOut->nextYieldG);
    targetCheck->targetRatio = static_cast<float>(stepOut->nextYieldG / std::max(stepOut->nextDoseG, 0.1));
    targetCheck->grindDeltaStepsFromCurrent = static_cast<float>(stepOut->nextGrindDeltaFromAnchor);
    std::string rejectReason;
    if (!AutoTuning::validateRecommendationTargets(*targetCheck, snap->domain, rejectReason)) {
        ESP_LOGW(LOG_TAG, "On-board CPBO recommendation rejected by safety validator: %s", rejectReason.c_str());
        {
            std::lock_guard<std::mutex> lock(workspaceMutex_);
            if (workspace_) {
                workspace_->lastCpboFitMs = fitMs;
                workspace_->lastCpboCancelled = false;
                syncCachedTelemetryLocked();
            }
        }
        if (!proposeExplorationFallback(snap->sourceShotId, "_safe_fallback_probe", false)) {
            publishStatusEvent();
        }
        return;
    }

    const AutoTuning::Timestamp nowSec = std::max<AutoTuning::Timestamp>(EpochTime::now(), EpochTime::MIN_VALID);
    auto rec = makePsramUnique<AutoTuning::Recommendation>();
    if (!rec) {
        publishStatusEvent();
        return;
    }
    rec->recommendationId = makeRecommendationId();
    rec->sourceShotId = snap->sourceShotId;
    rec->installId = "on_board_esp32s3";
    rec->machineId = machineId();
    rec->beanContextId = snap->beanId;
    rec->grinderContextId = snap->grinderId;
    rec->profileId = snap->profileId;
    rec->rawProfileHash = snap->rawHash;
    rec->tasteGoal = snap->goal;
    rec->createdAt = nowSec;
    rec->updatedAt = nowSec;
    rec->mode = AutoTuning::RecommendationMode::CpboBestIncumbent;
    rec->status = AutoTuning::RecommendationStatus::Pending;
    rec->reason = std::string("on_board_") + OnBoardOpt::controlModeKey(snap->mode) +
                  (shadowModeOnly_.load() ? "_shadow" : "_live");
    rec->optimizationRunId = snap->runId;
    rec->comparisonAnchorShotId = anchorPt.shotId;
    rec->comparisonMode = AutoTuning::ComparisonMode::BestIncumbent;
    rec->preferenceFeedbackRequired = true;
    rec->grindDeltaStepsFromCurrent = targetCheck->grindDeltaStepsFromCurrent;
    rec->projectedRelativeStepFromReference = static_cast<float>(stepOut->nextGrindRel);
    rec->nextDoseG = targetCheck->nextDoseG;
    rec->targetYieldG = targetCheck->targetYieldG;
    rec->targetRatio = targetCheck->targetRatio;
    rec->confidence = static_cast<float>(stepOut->confidence);
    populateRecommendationGrinderMetadata(controller_, *rec);

    const std::array<float, 3> nextSpline = stepOut->nextSplineDelta;
    const bool hasPendingSpline = stepOut->hasSplineDelta;
    const double acqValue = stepOut->acquisitionValue;
    const double modelElbo = stepOut->model.elbo;

    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        if (workspace_) {
            workspace_->lastModel = std::move(stepOut->model);
            workspace_->latestRecommendation = *rec;
            workspace_->hasLatestRecommendation = true;
            workspace_->lastRecommendationId = rec->recommendationId;
            workspace_->lastRecommendationAt = nowSec;
            workspace_->hasPendingSplineDelta = hasPendingSpline;
            workspace_->pendingSplineDelta = nextSpline;
            workspace_->pendingSplineRecId = hasPendingSpline ? rec->recommendationId : "";
            workspace_->lastCpboFitMs = fitMs;
            workspace_->lastCpboCancelled = false;
            syncCachedTelemetryLocked();
        }
    }

    ESP_LOGI(LOG_TAG,
             "On-board CPBO (%s) completed in %lu ms (ELBO=%.3f, IG=%.4f, dGrind=%.2f, dose=%.1f, yield=%.1f, "
             "spline=[%+.2f,%+.2f,%+.2f])",
             OnBoardOpt::controlModeKey(snap->mode), static_cast<unsigned long>(fitMs), modelElbo, acqValue,
             rec->grindDeltaStepsFromCurrent, rec->nextDoseG, rec->targetYieldG, nextSpline[0], nextSpline[1],
             nextSpline[2]);

    if (controller_->getSettings().isRLCommunityUploadEnabled()) {
        if (auto *communityUpload = controller_->getCommunityUploadPort()) {
            communityUpload->enqueueRecommendation(*rec);
        }
    }
    if (auto *store = controller_->getAutoTuningRecordStore()) {
        store->storeRecommendation(*rec);
    }

    Event recEv;
    recEv.id = "rl:recommendation:received";
    recEv.setPayload(std::move(*rec));
    queueMainThreadEvent(std::move(recEv));
    savePersistedState();
    publishStatusEvent();
}

void OnBoardEspressoRLPlugin::publishStatusEvent() {
    if (!workspace_ || !isOnBoardSelected()) {
        return;
    }
    const bool shadow = shadowModeOnly_.load(std::memory_order_acquire);
    const bool shadowLogging = shadowLoggingEnabled_.load(std::memory_order_acquire);
    const bool persisted = persistenceAvailable_.load(std::memory_order_acquire);
    Event ev;
    ev.id = "rl:status:received";
    ev.setInt("seen", 1);
    ev.setInt("addon_online", 1);
    ev.setInt64("timestamp", EpochTime::now());
    {
        std::lock_guard<std::mutex> lock(workspaceMutex_);
        ev.setString("last_shot_id", workspace_->lastShotId.c_str());
        ev.setInt64("last_shot_at", workspace_->lastShotAt);
        ev.setString("last_shot_type", "espresso");
        ev.setInt("last_shot_time_s_x10", static_cast<int>(std::lround(workspace_->lastShotTimeS * 10.0f)));
        ev.setInt("last_shot_beverage_out_g_x10", static_cast<int>(std::lround(workspace_->lastShotBeverageOutG * 10.0f)));
        ev.setInt("last_shot_target_yield_g_x10", static_cast<int>(std::lround(workspace_->lastShotTargetYieldG * 10.0f)));
        ev.setInt64("last_recommendation_at", workspace_->lastRecommendationAt);
        ev.setString("last_recommendation_id", workspace_->lastRecommendationId.c_str());
        ev.setString("mode", shadow ? "on_board_shadow" : "on_board_live");
        ev.setString("optimizer_profile_id", workspace_->activeProfileId.c_str());
        ev.setString("optimizer_profile_label", workspace_->activeProfileLabel.c_str());
        ev.setString("optimizer_configured_mode", "on_board_cpbo_level1");
        ev.setString("optimizer_effective_mode", shadow ? "on_board_cpbo_shadow" : "on_board_cpbo_live");
        ev.setString("optimizer_fallback_reason", workspace_->lastCpboCancelled ? "aborted_for_brew" : "");
        ev.setString("cpbo_profile_name", "embedded_ghvi");
        ev.setString("cpbo_comparison_mode", "best_incumbent");
        ev.setString("cpbo_optimization_run_id", workspace_->optimizationRunId.c_str());
        ev.setInt("cpbo_locally_converged", workspace_->trustRegion.locallyConverged ? 1 : 0);
        ev.setInt("cpbo_stopped_by_user", 0);
        if (workspace_->hasBestPoint && workspace_->bestPointIndex < workspace_->points.size()) {
            ev.setString("cpbo_best_shot_id", workspace_->points[workspace_->bestPointIndex].shotId.c_str());
        }
        char trBuf[24];
        std::snprintf(trBuf, sizeof(trBuf), "%.4f", workspace_->trustRegion.length);
        ev.setString("cpbo_trust_region_length", trBuf);
        ev.setInt("cpbo_trust_region_success_count", workspace_->trustRegion.successCount);
        ev.setInt("cpbo_trust_region_failure_count", workspace_->trustRegion.failureCount);
        ev.setString("cpbo_last_transition_action", trustActionName(workspace_->trustRegion.lastAction));
        ev.setInt("local_shot_count", workspace_->localShotCount);
        ev.setString("runtime_health_status", "healthy");
        ev.setString("runtime_health_summary",
                     !shadow
                         ? "On-board ESP32-S3 Live Assist active"
                         : (shadowLogging ? "On-board ESP32-S3 ready (Live Assist off, shadow logging on)"
                                          : "On-board ESP32-S3 ready (Live Assist off)"));
        ev.setString("runtime_health_storage_backend", persisted ? "littlefs_psram" : "esp32s3_psram");
        ev.setInt("runtime_health_storage_available", persisted ? 1 : 0);
        ev.setInt("onboard_present", 1);
        ev.setInt("onboard_shadow_only", shadow ? 1 : 0);
        ev.setInt("onboard_shadow_logging", shadowLogging ? 1 : 0);
        ev.setString("onboard_control_mode", OnBoardOpt::controlModeKey(workspace_->controlMode));
        ev.setFloat("onboard_spline_early", workspace_->activeSplineDelta[0]);
        ev.setFloat("onboard_spline_mid", workspace_->activeSplineDelta[1]);
        ev.setFloat("onboard_spline_late", workspace_->activeSplineDelta[2]);
        ev.setInt("onboard_has_pending_spline", workspace_->hasPendingSplineDelta ? 1 : 0);
        ev.setFloat("onboard_pending_spline_early", workspace_->pendingSplineDelta[0]);
        ev.setFloat("onboard_pending_spline_mid", workspace_->pendingSplineDelta[1]);
        ev.setFloat("onboard_pending_spline_late", workspace_->pendingSplineDelta[2]);
        ev.setInt("onboard_vfe_samples", static_cast<int>(workspace_->histZ.size()));
        ev.setInt("onboard_cpbo_points", static_cast<int>(workspace_->points.size()));
        ev.setInt("onboard_cpbo_comparisons", static_cast<int>(workspace_->comparisons.size()));
        ev.setInt("onboard_last_mpc_us", static_cast<int>(workspace_->lastMpcFitUs));
        ev.setInt("onboard_last_cpbo_ms", static_cast<int>(workspace_->lastCpboFitMs));
        ev.setInt("onboard_persisted", persistedStateLoaded_.load(std::memory_order_acquire) ? 1 : 0);
        ev.setInt("onboard_prior_loaded", priorLoaded_.load(std::memory_order_acquire) ? 1 : 0);
    }
    queueMainThreadEvent(std::move(ev));
}

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
