// Native Unity safety, deadman lease, persistence codec, and AutoTuning router tests for Phase 2B.
// Host-side, zero ESP32/Arduino/FreeRTOS runtime.
//
// Groups:
//   A — LiveBrewLease zero-trust bounds, corridor, full-envelope adaptive mode, slew-rate, Shadow Mode, and 500 ms deadman expiry
//   C — AutoTuning::Router OnBoard vs OffBoard boundary isolation
//   D — OnBoardStateCodec V4 binary persistence & zero-trust corruption rejection
//   E — Event in-place overwrite, grinder rebase, and 2D Adaptive RL / 3D Static Profile optimization modes

#include <unity.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

using String = std::string;
#ifndef ESP_LOGW
#define ESP_LOGW(tag, fmt, ...) ((void)0)
#endif
static unsigned long gTestPredictiveMillis = 0UL;
inline unsigned long millis() { return gTestPredictiveMillis; }
#include "display/core/Event.h"
#include "display/core/AutoTuningModels.cpp"
#include "display/core/AutoTuning.cpp"
#include "display/core/LiveBrewLease.h"
#include "display/core/PumpedWaterTracker.h"
#include "display/core/RecommendationContext.h"
#include "display/core/predictive.h"
#include "display/core/process/Process.h"
#include "OnBoardOptimizationMode.h"
#include "OnBoardStateCodec.h"
#include "EmbeddedCpbo.cpp"

namespace {

class FakeTransport final : public AutoTuning::OptimizerTransportPort {
  public:
    bool cfg = true;
    bool conn = true;
    bool configured() const override { return cfg; }
    bool connected() const override { return conn; }
    AutoTuning::ShotSubmissionResult publishShot(AutoTuning::ShotRecord const &,
                                                 AutoTuning::ShotDeliveryAttempt const &) override {
        return {AutoTuning::ShotSubmissionOutcome::Submitted, "fake"};
    }
    bool publishLiveShotStarted(AutoTuning::LiveShotStarted const &) override { return true; }
    bool publishLiveShotSample(AutoTuning::LiveShotSample const &) override { return true; }
    bool publishLiveShotEnded(AutoTuning::LiveShotEnded const &) override { return true; }
};

} // namespace

// ---------------------------------------------------------------------------
// Group A — LiveBrewLease Zero-Trust Safety & Deadman Expiry
// ---------------------------------------------------------------------------

static void test_live_lease_shadow_mode_never_actuates() {
    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.mode = LiveLeasePumpMode::PRESSURE;
    cmd.pressureTargetBar = 6.5f;
    cmd.leaseDurationMs = 500;
    cmd.shadowOnly = true;

    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, 1000u, false));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_EQUAL_UINT32(1u, lease.diagnostics().shadowCount);
    TEST_ASSERT_EQUAL_UINT32(0u, lease.diagnostics().appliedCount);
    TEST_ASSERT_TRUE(lease.diagnostics().lastWasShadow);

    // Resolve must return untouched base profile (8.0 bar).
    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;
    TEST_ASSERT_FALSE(lease.resolve(1100u, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f, outP);

    // Even if caller sets shadowOnly = false, forceShadowMode = true overrides and keeps actuation OFF.
    cmd.shadowOnly = false;
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, 1250u, /*forceShadowMode=*/true));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_EQUAL_UINT32(2u, lease.diagnostics().shadowCount);
}

static void test_live_lease_corridor_slew_and_deadman_expiry() {
    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.mode = LiveLeasePumpMode::PRESSURE;
    cmd.pressureTargetBar = 12.0f; // Extreme request above corridor & slew
    cmd.leaseDurationMs = 500;
    cmd.shadowOnly = false;

    // Base = 8.0 bar -> corridor [5.5, 10.5], first tick slew = 3.0 * 0.25 = 0.75 -> clamped to 8.75 bar!
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, 1000u));
    TEST_ASSERT_TRUE(lease.isActive());

    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;
    TEST_ASSERT_TRUE(lease.resolve(1200u, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.75f, outP);

    // Next tick 250 ms later: slew from 8.75 allows up to 9.50 bar.
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, 1250u));
    TEST_ASSERT_TRUE(lease.resolve(1400u, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.50f, outP);

    // If base profile ramps down to 6.0 bar mid-lease, read-time corridor re-clamps to 6.0 + 2.5 = 8.50 bar.
    TEST_ASSERT_TRUE(lease.resolve(1500u, LiveLeasePumpMode::PRESSURE, 6.0f, 0.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.50f, outP);

    // Deadman expiry: 1250 + 501 = 1751 ms -> must automatically revert to untouched base profile (6.0 bar)!
    TEST_ASSERT_FALSE(lease.resolve(1751u, LiveLeasePumpMode::PRESSURE, 6.0f, 0.0f, outMode, outP, outQ));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, outP);
    TEST_ASSERT_EQUAL_UINT32(1u, lease.diagnostics().expiredCount);
}

static void test_live_lease_uint32_wraparound_and_invalid_inputs() {
    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.mode = LiveLeasePumpMode::FLOW;
    cmd.flowTargetMlS = 1.6f;
    cmd.leaseDurationMs = 500;
    cmd.shadowOnly = false;

    // Issue 100 ms before 32-bit millis() wraparound.
    const uint32_t nearWrap = 0xFFFFFF9Cu;
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 0.0f, 2.0f, nearWrap));
    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;

    // 200 ms after wraparound (total elapsed = 300 ms <= 500 ms) -> still valid.
    TEST_ASSERT_TRUE(lease.resolve(nearWrap + 300u, LiveLeasePumpMode::FLOW, 0.0f, 2.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.6f, outQ);

    // 550 ms elapsed -> expired cleanly across wraparound!
    TEST_ASSERT_FALSE(lease.resolve(nearWrap + 550u, LiveLeasePumpMode::FLOW, 0.0f, 2.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, outQ);

    // Zero-trust rejections: NaN, mode mismatch, SIMPLE mode, zero lease duration.
    cmd.flowTargetMlS = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 0.0f, 2.0f, 5000u));
    cmd.flowTargetMlS = 1.8f;
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 0.0f, 5000u)); // mode mismatch
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::SIMPLE, 0.0f, 0.0f, 5000u));
    cmd.leaseDurationMs = 0;
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 0.0f, 2.0f, 5000u));
    TEST_ASSERT_EQUAL_UINT32(4u, lease.diagnostics().rejectedCount);
}

static void test_live_lease_full_envelope_adaptive_mode_and_deadman_fallback() {
    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.mode = LiveLeasePumpMode::FLOW;
    cmd.pressureTargetBar = 9.0f;
    cmd.flowTargetMlS = 6.0f;
    cmd.leaseDurationMs = 500;
    cmd.shadowOnly = false;
    cmd.fullEnvelopeMode = true;

    // 1. Defense-in-depth: fullEnvelopeMode MUST be rejected unless caller authorizes allowFullEnvelope=true.
    TEST_ASSERT_FALSE(
        lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 2.0f, 3.0f, 1000u, /*forceShadowMode=*/false, /*allowFullEnvelope=*/false));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_FALSE(lease.isFullEnvelopeActive());
    TEST_ASSERT_EQUAL_UINT32(1u, lease.diagnostics().rejectedCount);

    // 2. Shadow mode still keeps actuation completely OFF even when allowFullEnvelope=true.
    TEST_ASSERT_TRUE(
        lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 2.0f, 3.0f, 1000u, /*forceShadowMode=*/true, /*allowFullEnvelope=*/true));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_FALSE(lease.isFullEnvelopeActive());
    TEST_ASSERT_EQUAL_UINT32(1u, lease.diagnostics().shadowCount);

    // 3. Live full-envelope mode on [RL] Adaptive Espresso allows PRESSURE->FLOW switching with hard bounds + slew:
    //    Active channel (FLOW) is slew-limited (3.0 + 1.0 = 4.0 mL/s); inactive pressure ceiling is hard-bounded
    //    directly to [0.5, 10.5] (9.0 bar) so Flow-Only shots are never pinched down to basePressureBar on start/resume.
    TEST_ASSERT_TRUE(
        lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 2.0f, 3.0f, 1000u, /*forceShadowMode=*/false, /*allowFullEnvelope=*/true));
    TEST_ASSERT_TRUE(lease.isActive());
    TEST_ASSERT_TRUE(lease.isFullEnvelopeActive());

    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;
    TEST_ASSERT_TRUE(lease.resolve(1100u, LiveLeasePumpMode::PRESSURE, 2.0f, 3.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::FLOW), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.00f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.00f, outQ);

    // 3b. Switching FLOW -> PRESSURE must NOT inherit FLOW's 9.0 bar open ceiling into active pressure slew:
    //     First PRESSURE tick slews cleanly up from basePressureBar (2.0 + 0.75 = 2.75 bar), while inactive flow ceiling
    //     clamps directly to hard bound 8.0 mL/s (12.0 -> 8.0).
    cmd.mode = LiveLeasePumpMode::PRESSURE;
    cmd.pressureTargetBar = 15.0f; // above 10.5 hard cap
    cmd.flowTargetMlS = 12.0f;     // above 8.0 hard cap
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 2.0f, 3.0f, 1250u, false, true));
    TEST_ASSERT_TRUE(lease.resolve(1300u, LiveLeasePumpMode::FLOW, 2.0f, 3.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::PRESSURE), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.75f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.00f, outQ);

    // 4. Subsequent ticks ramp smoothly and clamp strictly to [0.5, 10.5] bar and [0.4, 8.0] mL/s.
    for (uint32_t t = 1500u; t <= 4500u; t += 250u) {
        TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 2.0f, 3.0f, t, false, true));
    }
    TEST_ASSERT_TRUE(lease.resolve(4600u, LiveLeasePumpMode::FLOW, 2.0f, 3.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::PRESSURE), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.5f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f, outQ);

    // 5. Yield-stop clamp enforces [15, 85] g and handles NaN safely.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 15.0f, lease.clampFullEnvelopeYieldStopG(5.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 85.0f, lease.clampFullEnvelopeYieldStopG(120.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 36.0f, lease.clampFullEnvelopeYieldStopG(std::numeric_limits<float>::quiet_NaN()));

    // 6. Non-finite target rejected in full-envelope mode.
    cmd.pressureTargetBar = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 2.0f, 3.0f, 4700u, false, true));

    // 7. 500 ms deadman expiry reverts cleanly back to the untouched base fallback curve and resets slew history.
    TEST_ASSERT_FALSE(lease.resolve(4500u + 501u, LiveLeasePumpMode::PRESSURE, 6.0f, 2.5f, outMode, outP, outQ));
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_FALSE(lease.isFullEnvelopeActive());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::PRESSURE), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.5f, outQ);

    // 8. 750 ms off-board LAN MQTT lease duration stays alive at 700 ms and expires cleanly at 751 ms.
    cmd.pressureTargetBar = 6.5f;
    cmd.flowTargetMlS = 3.0f;
    cmd.leaseDurationMs = 750u;
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 6.0f, 2.5f, 10000u, false, true));
    TEST_ASSERT_TRUE(lease.resolve(10700u, LiveLeasePumpMode::PRESSURE, 6.0f, 2.5f, outMode, outP, outQ));
    TEST_ASSERT_FALSE(lease.resolve(10751u, LiveLeasePumpMode::PRESSURE, 6.0f, 2.5f, outMode, outP, outQ));
    TEST_ASSERT_FALSE(lease.isActive());
}

static void test_live_lease_standard_mixed_lever_profile_mode_alignment() {
    // Verify resolveStandardProfileLeaseMode keeps full-envelope switching on [RL] Adaptive Espresso,
    // aligns dual-limit actor commands to the active phase's mode on mixed Flow+Pressure standard
    // profiles (e.g., Sir Lancelot's Lever), and never actuates SIMPLE soak/pause phases.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(LiveLeasePumpMode::FLOW),
        static_cast<uint8_t>(
            resolveStandardProfileLeaseMode(LiveLeasePumpMode::FLOW, LiveLeasePumpMode::PRESSURE, true)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(LiveLeasePumpMode::PRESSURE),
        static_cast<uint8_t>(
            resolveStandardProfileLeaseMode(LiveLeasePumpMode::FLOW, LiveLeasePumpMode::PRESSURE, false)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(LiveLeasePumpMode::FLOW),
        static_cast<uint8_t>(
            resolveStandardProfileLeaseMode(LiveLeasePumpMode::PRESSURE, LiveLeasePumpMode::FLOW, false)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(LiveLeasePumpMode::SIMPLE),
        static_cast<uint8_t>(
            resolveStandardProfileLeaseMode(LiveLeasePumpMode::PRESSURE, LiveLeasePumpMode::SIMPLE, false)));

    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.pressureTargetBar = 7.2f;
    cmd.flowTargetMlS = 3.0f;
    cmd.leaseDurationMs = 500u;
    cmd.shadowOnly = false;
    cmd.fullEnvelopeMode = false;

    // Phase 1 (Flow fill, base = 4.0 ml/s): Actor proposes PRESSURE mode, aligned to FLOW -> accepted inside +/-1.2 ml/s!
    cmd.mode = resolveStandardProfileLeaseMode(LiveLeasePumpMode::PRESSURE, LiveLeasePumpMode::FLOW, false);
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::FLOW, 2.0f, 4.0f, 1000u, false, false));
    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;
    TEST_ASSERT_TRUE(lease.resolve(1100u, LiveLeasePumpMode::FLOW, 2.0f, 4.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::FLOW), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f, outQ);

    // Phase 2 (SIMPLE soak/pause): aligned to SIMPLE -> cleanly rejected, base pump untouched!
    lease.clear();
    cmd.mode = resolveStandardProfileLeaseMode(LiveLeasePumpMode::PRESSURE, LiveLeasePumpMode::SIMPLE, false);
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::SIMPLE, 0.0f, 0.0f, 5000u, false, false));
    TEST_ASSERT_FALSE(lease.isActive());

    // Phase 3 (Pressure decline, base = 8.5 bar): Actor proposes FLOW mode, aligned to PRESSURE -> accepted & slew-clamped!
    cmd.mode = resolveStandardProfileLeaseMode(LiveLeasePumpMode::FLOW, LiveLeasePumpMode::PRESSURE, false);
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.5f, 4.0f, 8000u, false, false));
    TEST_ASSERT_TRUE(lease.resolve(8100u, LiveLeasePumpMode::PRESSURE, 8.5f, 4.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::PRESSURE), static_cast<uint8_t>(outMode));
    // First 250ms tick slew from 8.5 bar toward 7.2 bar: max step = 3.0 * 0.25 = 0.75 -> 7.75 bar!
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 7.75f, outP);
}

// ---------------------------------------------------------------------------
// Group C — AutoTuning::Router On-Board vs Off-Board Boundary Isolation
// ---------------------------------------------------------------------------

static void test_router_onboard_and_offboard_isolation() {
    FakeTransport fakeTransport;
    AutoTuning::OptimizerConfiguration cfg;
    cfg.autoTuningEnabled = true;
    cfg.localOptimizationEnabled = true;
    cfg.optimizationPaused = false;
    cfg.beanContextSelected = true;

    // 1. OnBoard mode: must NEVER route off-board MQTT transport.
    cfg.providerMode = AutoTuning::ProviderMode::OnBoard;
    AutoTuning::Router onBoardRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(onBoardRouter.routeOffBoardTransport());
    TEST_ASSERT_FALSE(onBoardRouter.acceptOffBoardStatus());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    TEST_ASSERT_TRUE(onBoardRouter.providerAvailable());
    TEST_ASSERT_TRUE(onBoardRouter.useOnBoardOptimizer());
    TEST_ASSERT_TRUE(onBoardRouter.acceptOptimizerStatus());
    TEST_ASSERT_TRUE(onBoardRouter.optimizationActive());
    TEST_ASSERT_TRUE(onBoardRouter.acceptActionableRecommendations());
    // Critical MQTTPlugin isolation invariant: in on_board mode, acceptActionableRecommendations() is true
    // while routeOffBoardTransport() is false, so MQTTPlugin must gate on BOTH!
    TEST_ASSERT_FALSE(onBoardRouter.routeOffBoardTransport() && onBoardRouter.acceptActionableRecommendations());
    TEST_ASSERT_EQUAL_STRING("ready", onBoardRouter.providerStatus());
#else
    TEST_ASSERT_FALSE(onBoardRouter.providerAvailable());
    TEST_ASSERT_FALSE(onBoardRouter.useOnBoardOptimizer());
    TEST_ASSERT_FALSE(onBoardRouter.acceptOptimizerStatus());
    TEST_ASSERT_FALSE(onBoardRouter.optimizationActive());
    TEST_ASSERT_EQUAL_STRING("unavailable", onBoardRouter.providerStatus());
#endif

    // 2. OffBoard mode: unaffected regardless of GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL.
    cfg.providerMode = AutoTuning::ProviderMode::OffBoard;
    AutoTuning::Router offBoardRouter(cfg, &fakeTransport);
    TEST_ASSERT_TRUE(offBoardRouter.providerAvailable());
    TEST_ASSERT_TRUE(offBoardRouter.routeOffBoardTransport());
    TEST_ASSERT_FALSE(offBoardRouter.useOnBoardOptimizer());
    TEST_ASSERT_TRUE(offBoardRouter.acceptOffBoardStatus());
    TEST_ASSERT_TRUE(offBoardRouter.acceptOptimizerStatus());
    TEST_ASSERT_TRUE(offBoardRouter.optimizationActive());

    // 3. Live Assist (No Learning): Dial-In OFF, Live Assist ON, no bean selected ->
    //    freezes CPBO and suppresses taste prompts (tasteLearningActive == false) while Live Assist stays available.
    cfg.providerMode = AutoTuning::ProviderMode::OnBoard;
    cfg.localOptimizationEnabled = false;
    cfg.optimizationPaused = true;
    cfg.beanContextSelected = false;
    cfg.liveAssistEnabled = true;
    AutoTuning::Router liveNoLearningRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(liveNoLearningRouter.optimizationActive());
    TEST_ASSERT_FALSE(liveNoLearningRouter.acceptActionableRecommendations());
    TEST_ASSERT_FALSE(liveNoLearningRouter.tasteLearningActive());
    TEST_ASSERT_FALSE(liveNoLearningRouter.acceptPreferenceFeedback());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    TEST_ASSERT_TRUE(liveNoLearningRouter.useOnBoardOptimizer());
    TEST_ASSERT_TRUE(liveNoLearningRouter.liveAssistOnlyActive());
#else
    TEST_ASSERT_FALSE(liveNoLearningRouter.useOnBoardOptimizer());
    TEST_ASSERT_FALSE(liveNoLearningRouter.liveAssistOnlyActive());
#endif

    // 3b. Manual dial-in with bean selected, Learn Taste OFF -> still No Learning (zero prompts, zero CPBO).
    cfg.beanContextSelected = true;
    cfg.tasteLearningEnabled = false;
    AutoTuning::Router manualDialInNoLearnRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(manualDialInNoLearnRouter.optimizationActive());
    TEST_ASSERT_FALSE(manualDialInNoLearnRouter.acceptActionableRecommendations());
    TEST_ASSERT_FALSE(manualDialInNoLearnRouter.tasteLearningActive());
    TEST_ASSERT_FALSE(manualDialInNoLearnRouter.acceptPreferenceFeedback());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    TEST_ASSERT_TRUE(manualDialInNoLearnRouter.useOnBoardOptimizer());
    TEST_ASSERT_TRUE(manualDialInNoLearnRouter.liveAssistOnlyActive());
#endif

    // 3c. Live Assist + Learn Taste ON (manual fine-tuning or Stage 2 after Dial-In) ->
    //     CPBO recommendations stay OFF (acceptActionableRecommendations == false),
    //     while pairwise taste comparisons turn ON (acceptPreferenceFeedback == true) to update Actor H_bean!
    cfg.tasteLearningEnabled = true;
    AutoTuning::Router liveTasteLearnRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(liveTasteLearnRouter.optimizationActive());
    TEST_ASSERT_FALSE(liveTasteLearnRouter.acceptActionableRecommendations());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    TEST_ASSERT_TRUE(liveTasteLearnRouter.useOnBoardOptimizer());
    TEST_ASSERT_TRUE(liveTasteLearnRouter.liveAssistOnlyActive());
    TEST_ASSERT_TRUE(liveTasteLearnRouter.tasteLearningActive());
    TEST_ASSERT_TRUE(liveTasteLearnRouter.acceptPreferenceFeedback());
#else
    TEST_ASSERT_FALSE(liveTasteLearnRouter.tasteLearningActive());
    TEST_ASSERT_FALSE(liveTasteLearnRouter.acceptPreferenceFeedback());
#endif

    // 3d. Dial-In Only (CPBO-only): Dial-In ON, Live Assist OFF, bean selected ->
    //     both optimizationActive and tasteLearningActive are ON, liveAssistOnlyActive is FALSE.
    cfg.localOptimizationEnabled = true;
    cfg.optimizationPaused = false;
    cfg.liveAssistEnabled = false;
    cfg.tasteLearningEnabled = false;
    AutoTuning::Router dialInOnlyRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(dialInOnlyRouter.liveAssistOnlyActive());
#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL)
    TEST_ASSERT_TRUE(dialInOnlyRouter.optimizationActive());
    TEST_ASSERT_TRUE(dialInOnlyRouter.acceptActionableRecommendations());
    TEST_ASSERT_TRUE(dialInOnlyRouter.tasteLearningActive());
    TEST_ASSERT_TRUE(dialInOnlyRouter.acceptPreferenceFeedback());
#endif

    // 3e. Off-board Live Assist parity (works regardless of GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL —
    //     unlocking 4 Hz Live Assist + Stage 2 Learn Taste for display-headless & 8 MB boards!).
    cfg.providerMode = AutoTuning::ProviderMode::OffBoard;
    cfg.autoTuningEnabled = true;
    cfg.localOptimizationEnabled = false;
    cfg.optimizationPaused = true;
    cfg.beanContextSelected = false;
    cfg.liveAssistEnabled = true;
    cfg.tasteLearningEnabled = false;
    AutoTuning::Router offBoardLiveNoBean(cfg, &fakeTransport);
    TEST_ASSERT_TRUE(offBoardLiveNoBean.routeOffBoardTransport());
    TEST_ASSERT_TRUE(offBoardLiveNoBean.liveAssistOnlyActive());
    TEST_ASSERT_FALSE(offBoardLiveNoBean.optimizationActive());
    TEST_ASSERT_FALSE(offBoardLiveNoBean.acceptActionableRecommendations());
    TEST_ASSERT_FALSE(offBoardLiveNoBean.tasteLearningActive());
    TEST_ASSERT_FALSE(offBoardLiveNoBean.acceptPreferenceFeedback());

    // Off-board Manual Dial-In (bean selected, Learn Taste OFF -> zero prompts, zero CPBO).
    cfg.beanContextSelected = true;
    cfg.tasteLearningEnabled = false;
    AutoTuning::Router offBoardManualNoLearn(cfg, &fakeTransport);
    TEST_ASSERT_TRUE(offBoardManualNoLearn.liveAssistOnlyActive());
    TEST_ASSERT_FALSE(offBoardManualNoLearn.tasteLearningActive());
    TEST_ASSERT_FALSE(offBoardManualNoLearn.acceptPreferenceFeedback());

    // Off-board Stage 2 (Dial-In OFF, Live Assist ON, Learn Taste ON, bean selected -> taste prompts ON, CPBO OFF).
    cfg.tasteLearningEnabled = true;
    AutoTuning::Router offBoardStage2(cfg, &fakeTransport);
    TEST_ASSERT_TRUE(offBoardStage2.routeOffBoardTransport());
    TEST_ASSERT_TRUE(offBoardStage2.liveAssistOnlyActive());
    TEST_ASSERT_FALSE(offBoardStage2.optimizationActive());
    TEST_ASSERT_FALSE(offBoardStage2.acceptActionableRecommendations());
    TEST_ASSERT_TRUE(offBoardStage2.tasteLearningActive());
    TEST_ASSERT_TRUE(offBoardStage2.acceptPreferenceFeedback());

    // Off-board unconfigured transport disables off-board Live Assist cleanly.
    FakeTransport unconfiguredTransport;
    unconfiguredTransport.cfg = false;
    unconfiguredTransport.conn = false;
    AutoTuning::Router offBoardUnconfigured(cfg, &unconfiguredTransport);
    TEST_ASSERT_FALSE(offBoardUnconfigured.routeOffBoardTransport());
    TEST_ASSERT_FALSE(offBoardUnconfigured.liveAssistOnlyActive());
    TEST_ASSERT_FALSE(offBoardUnconfigured.tasteLearningActive());

    // 4. Master Auto Tuning disabled turns off BOTH outer CPBO and on-board/off-board inner loop.
    cfg.providerMode = AutoTuning::ProviderMode::OnBoard;
    cfg.autoTuningEnabled = false;
    cfg.liveAssistEnabled = true;
    AutoTuning::Router disabledRouter(cfg, &fakeTransport);
    TEST_ASSERT_FALSE(disabledRouter.useOnBoardOptimizer());
    TEST_ASSERT_FALSE(disabledRouter.optimizationActive());
    TEST_ASSERT_FALSE(disabledRouter.tasteLearningActive());
    TEST_ASSERT_FALSE(disabledRouter.acceptPreferenceFeedback());

    // 5. OnBoardRuntimeTelemetry defaults: Live Assist OFF (shadowModeOnly=true), shadow logging ON.
    AutoTuning::OnBoardRuntimeTelemetry defaultTele;
    TEST_ASSERT_TRUE(defaultTele.shadowModeOnly);
    TEST_ASSERT_TRUE(defaultTele.shadowLoggingEnabled);
}

// ---------------------------------------------------------------------------
// Group D — OnBoardStateCodec Binary Persistence & Zero-Trust Validation
// ---------------------------------------------------------------------------

static void test_onboard_state_codec_roundtrip_and_zero_trust_corruption() {
    OnBoardStateCodec::PersistedState src;
    src.activeContextKey = "bean_eth|grinder_df64|espressorl_adaptive";
    src.optimizationRunId = "obrun_0123456789abcdef";
    src.activeBeanContextId = "bean_eth";
    src.activeGrinderContextId = "grinder_df64";
    src.activeProfileId = "espressorl_adaptive";
    src.activeProfileLabel = "[RL] Adaptive Espresso";
    src.activeRawProfileHash = "abcdef0123456789";
    src.controlMode = static_cast<std::uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D);
    src.tasteGoalMode = 1u;
    src.tasteGoalTargets[0] = 3u; // Fruity High
    src.tasteGoalTargets[8] = 1u; // Sour Low
    src.hasLastShotRecipe = true;
    src.lastShotHydraulicGrindSteps = -2.5f;
    src.lastShotDoseG = 18.0f;
    src.trustCenter = {0.42, 0.58, 0.50};
    src.trustLength = 0.25;
    src.trustSuccesses = 2;
    src.trustFailures = 1;
    src.trustConverged = false;
    src.trustLastAction = 1u;
    src.hasBestPoint = true;
    src.bestPointIndex = 1u;
    src.localShotCount = 3;
    src.lastShotId = "shot_003";
    src.lastShotAt = 1794214206;
    src.lastShotTimeS = 31.5f;
    src.lastShotBeverageOutG = 38.2f;
    src.lastShotTargetYieldG = 38.0f;
    src.lastRecommendationId = "obrec_002";
    src.lastRecommendationAt = 1794214215;

    for (int p = 0; p < 3; ++p) {
        OnBoardStateCodec::PersistedPoint pt;
        pt.shotId = "shot_00" + std::to_string(p + 1);
        pt.grindSteps = -1.0 * p;
        pt.doseG = 18.0;
        pt.targetYieldG = 38.0;
        pt.beverageOutG = 37.5 + 0.3 * p;
        pt.normX = {0.4 + 0.1 * p, 0.5, 0.5};
        for (std::size_t k = 0; k < OnBoardStateCodec::PHI0_DIM; ++k) {
            pt.phi0[k] = 0.1 * static_cast<double>(k + p);
        }
        pt.hasObservedConductance = true;
        pt.observedConductance = 0.55 + 0.25 * p;
        pt.hasRewardFeatures = true;
        for (std::size_t k = 0; k < OnBoardStateCodec::REWARD_FEAT_DIM; ++k) {
            pt.rewardFeatures[k] = -0.5f + 0.05f * static_cast<float>(k + p);
        }
        pt.recipeConfirmedForCpbo = (p < 2); // Point 2 simulates a Stage-2 manual/unconfirmed shot
        pt.hasA3Embedding = (p > 0);
        if (pt.hasA3Embedding) {
            for (std::size_t k = 0; k < OnBoardStateCodec::A3_EMB_DIM; ++k) {
                pt.a3BaseEmb[k] = 0.25f * static_cast<float>(p) - 0.03f * static_cast<float>(k);
            }
            for (std::size_t k = 0; k < OnBoardStateCodec::A3_PHYS_DIM; ++k) {
                pt.a3Phys8d[k] = 0.1f * static_cast<float>(k + p);
            }
        }
        pt.timestampS = 1794214000 + static_cast<std::int64_t>(p) * 86400;
        pt.hasObservedLogG0 = (p > 0);
        pt.observedLogG0 = -0.35 + 0.25 * static_cast<double>(p);
        pt.realizedPeakPressureBar = 9.0f - 1.5f * static_cast<float>(p);
        pt.realizedFlowModeFrac = (p == 2) ? 0.85f : 0.05f;
        pt.shotTimeS = 26.5f + 2.0f * static_cast<float>(p);
        pt.timedOut = (p == 1);
        pt.hasAppliedTargetRatio = (p == 2);
        pt.appliedTargetRatio = 3.15f;
        pt.hasAppliedMaxPressureBar = (p == 2);
        pt.appliedMaxPressureBar = 10.2f;
        src.points.push_back(pt);
    }
    src.hasActiveUnifiedIntent = true;
    src.unifiedIntentRatio = 3.15f;
    src.unifiedIntentMaxPressureBar = 3.4f;
    src.unifiedIntentFlowModeBias = 0.80f;
    src.unifiedIntentTemperatureC = 89.0f;
    src.unifiedYieldMinMult = 0.88f;
    src.unifiedYieldMaxMult = 1.12f;
    src.unifiedLastAxis = 1u;
    src.unifiedLastHwMoveLost = false;
    src.unifiedPendingPostUnlock = true;
    src.unifiedPendingUnlockDirection = -1;
    src.unifiedPostUnlockEuboRemaining = 2;
    src.unifiedShotsSinceIncumbentChange = 1;
    src.unifiedRequestedIntents.push_back({3.14f, 6.35f});
    src.unifiedRequestedIntents.push_back({2.95f, 3.78f});
    src.comparisons.push_back({1u, 0u, 0u, false}); // Stage 1 CPBO Dial-In comparison (excluded from H_bean)
    src.comparisons.push_back({2u, 1u, 1u, true});  // Stage 2 Actor fine-tuning comparison (included in H_bean)
    src.hasLatestRecommendation = true;
    src.latestRecommendation.recommendationId = "obrec_002";
    src.latestRecommendation.sourceShotId = "shot_003";
    src.latestRecommendation.comparisonAnchorShotId = "shot_002";
    src.latestRecommendation.reason = "on_board_neubay_2d_pibo";
    src.latestRecommendation.createdAt = 1794214215;
    src.latestRecommendation.updatedAt = 1794214216;
    src.latestRecommendation.mode = 0u;
    src.latestRecommendation.status = 0u;
    src.latestRecommendation.grindDeltaStepsFromCurrent = 1.5f;
    src.latestRecommendation.projectedRelativeStepFromReference = -0.5f;
    src.latestRecommendation.nextDoseG = 18.0f;
    src.latestRecommendation.targetYieldG = 38.0f;
    src.latestRecommendation.targetRatio = 38.0f / 18.0f;
    src.latestRecommendation.confidence = 0.68f;
    src.latestRecommendation.preferenceFeedbackRequired = true;

    std::vector<std::uint8_t> bytes;
    TEST_ASSERT_TRUE(OnBoardStateCodec::encode(src, bytes));
    TEST_ASSERT_TRUE(bytes.size() > OnBoardStateCodec::HEADER_SIZE && bytes.size() < 8192u);

    OnBoardStateCodec::PersistedState dst;
    TEST_ASSERT_TRUE(OnBoardStateCodec::decode(bytes.data(), bytes.size(), dst));
    TEST_ASSERT_EQUAL_STRING(src.activeContextKey.c_str(), dst.activeContextKey.c_str());
    TEST_ASSERT_EQUAL_STRING(src.activeProfileLabel.c_str(), dst.activeProfileLabel.c_str());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D), dst.controlMode);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.58, dst.trustCenter[1]);
    TEST_ASSERT_EQUAL_UINT8(1u, dst.tasteGoalMode);
    TEST_ASSERT_EQUAL_UINT8(3u, dst.tasteGoalTargets[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.5f, dst.lastShotHydraulicGrindSteps);
    TEST_ASSERT_EQUAL_UINT32(3u, static_cast<uint32_t>(dst.points.size()));
    TEST_ASSERT_TRUE(dst.points[2].hasObservedConductance);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.05, dst.points[2].observedConductance);
    TEST_ASSERT_TRUE(dst.points[2].hasRewardFeatures);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, src.points[2].rewardFeatures[21], dst.points[2].rewardFeatures[21]);
    TEST_ASSERT_TRUE(dst.points[0].recipeConfirmedForCpbo);
    TEST_ASSERT_FALSE(dst.points[2].recipeConfirmedForCpbo);
    TEST_ASSERT_FALSE(dst.points[0].hasA3Embedding);
    TEST_ASSERT_TRUE(dst.points[2].hasA3Embedding);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, src.points[2].a3BaseEmb[31], dst.points[2].a3BaseEmb[31]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, src.points[2].a3Phys8d[7], dst.points[2].a3Phys8d[7]);
    TEST_ASSERT_EQUAL_INT64(1794214000, dst.points[0].timestampS);
    TEST_ASSERT_FALSE(dst.points[0].hasObservedLogG0);
    TEST_ASSERT_EQUAL_INT64(1794214000 + 2 * 86400, dst.points[2].timestampS);
    TEST_ASSERT_TRUE(dst.points[2].hasObservedLogG0);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.15, dst.points[2].observedLogG0);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(dst.comparisons.size()));
    TEST_ASSERT_FALSE(dst.comparisons[0].forActorHistory);
    TEST_ASSERT_TRUE(dst.comparisons[1].forActorHistory);
    TEST_ASSERT_EQUAL_UINT16(1u, dst.bestPointIndex);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.25, dst.trustLength);
    TEST_ASSERT_TRUE(dst.hasLatestRecommendation);
    TEST_ASSERT_EQUAL_STRING("obrec_002", dst.latestRecommendation.recommendationId.c_str());
    TEST_ASSERT_EQUAL_STRING("on_board_neubay_2d_pibo", dst.latestRecommendation.reason.c_str());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, dst.latestRecommendation.grindDeltaStepsFromCurrent);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 18.0f, dst.latestRecommendation.nextDoseG);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.68f, dst.latestRecommendation.confidence);
    TEST_ASSERT_TRUE(dst.latestRecommendation.preferenceFeedbackRequired);
    // V8/V9 realized + applied extraction metrics & unified Stackelberg intent/memory round-trip
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f, dst.points[2].realizedPeakPressureBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.85f, dst.points[2].realizedFlowModeFrac);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 30.5f, dst.points[2].shotTimeS);
    TEST_ASSERT_TRUE(dst.points[1].timedOut);
    TEST_ASSERT_FALSE(dst.points[2].timedOut);
    TEST_ASSERT_FALSE(dst.points[0].hasAppliedMaxPressureBar);
    TEST_ASSERT_TRUE(dst.points[2].hasAppliedTargetRatio);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.15f, dst.points[2].appliedTargetRatio);
    TEST_ASSERT_TRUE(dst.points[2].hasAppliedMaxPressureBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.2f, dst.points[2].appliedMaxPressureBar);
    TEST_ASSERT_TRUE(dst.hasActiveUnifiedIntent);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.15f, dst.unifiedIntentRatio);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.4f, dst.unifiedIntentMaxPressureBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.88f, dst.unifiedYieldMinMult);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.12f, dst.unifiedYieldMaxMult);
    TEST_ASSERT_TRUE(dst.unifiedPendingPostUnlock);
    TEST_ASSERT_EQUAL_INT8(-1, dst.unifiedPendingUnlockDirection);
    TEST_ASSERT_EQUAL_INT32(2, dst.unifiedPostUnlockEuboRemaining);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(dst.unifiedRequestedIntents.size()));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.78f, dst.unifiedRequestedIntents[1][1]);

    // 1. Single bit flip inside payload must fail CRC32 cleanly.
    auto badCrc = bytes;
    badCrc[OnBoardStateCodec::HEADER_SIZE + 5] ^= 0x01u;
    TEST_ASSERT_FALSE(OnBoardStateCodec::decode(badCrc.data(), badCrc.size(), dst));
    TEST_ASSERT_TRUE(dst.points.empty());

    // 2. Truncated buffer and stale V4 version header must be rejected.
    TEST_ASSERT_FALSE(OnBoardStateCodec::decode(bytes.data(), bytes.size() - 4, dst));
    auto staleV4 = bytes;
    const std::uint16_t v4Ver = 4u;
    std::memcpy(staleV4.data() + 4, &v4Ver, sizeof(v4Ver));
    TEST_ASSERT_FALSE(OnBoardStateCodec::decode(staleV4.data(), staleV4.size(), dst));

    // 3. Bad magic must be rejected.
    auto badMagic = bytes;
    badMagic[0] ^= 0xFFu;
    TEST_ASSERT_FALSE(OnBoardStateCodec::decode(badMagic.data(), badMagic.size(), dst));

    // 4. Out-of-bounds bestPointIndex / mode / conductance / NaN reward features / self-comparison rejected at encode time.
    OnBoardStateCodec::PersistedState badState = src;
    badState.bestPointIndex = 99u;
    std::vector<std::uint8_t> tmp;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.controlMode = 2u; // only 0 (NeubayRL2D) and 1 (StaticProfile3D) allowed
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[0].observedConductance = -0.5;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[0].rewardFeatures[5] = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[2].a3BaseEmb[7] = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[2].a3Phys8d[3] = std::numeric_limits<float>::infinity();
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[2].observedLogG0 = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[2].observedLogG0 = -5.0; // outside physical [-3.0, 3.5] bounds
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.comparisons.push_back({0u, 0u, 0u, false}); // self-comparison invalid
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));

    // 5. Zero-trust rejection of invalid recommendation fields.
    badState = src;
    badState.latestRecommendation.recommendationId = "";
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.latestRecommendation.mode = 2u;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.latestRecommendation.status = 9u;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.latestRecommendation.grindDeltaStepsFromCurrent = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.latestRecommendation.nextDoseG = 0.0f;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.latestRecommendation.confidence = 1.5f;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.unifiedIntentRatio = 9.0f;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.unifiedLastAxis = 3u;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.unifiedPendingUnlockDirection = 2;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));
    badState = src;
    badState.points[2].appliedMaxPressureBar = 25.0f;
    TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badState, tmp));

    // 6. Invalid boolean flag (hasActiveUnifiedIntent = 2) with valid CRC must be rejected on decode.
    {
        OnBoardStateCodec::PersistedState noRecSrc = src;
        noRecSrc.hasLatestRecommendation = false;
        noRecSrc.hasActiveUnifiedIntent = false;
        noRecSrc.unifiedRequestedIntents.clear();
        std::vector<std::uint8_t> badFlagBytes;
        TEST_ASSERT_TRUE(OnBoardStateCodec::encode(noRecSrc, badFlagBytes));
        // V9 tail (with 0 requested intents) is 39 bytes: [hasUnified(1), 6*float(24), axis(1), lost(1), pend(1), euboRem(4), sinceInc(4), reqCnt(2), unlockDir(1)].
        badFlagBytes[badFlagBytes.size() - 39u] = 2u;
        const std::uint32_t payloadLen =
            static_cast<std::uint32_t>(badFlagBytes.size() - OnBoardStateCodec::HEADER_SIZE);
        const std::uint32_t crc =
            OnBoardStateCodec::crc32(badFlagBytes.data() + OnBoardStateCodec::HEADER_SIZE, payloadLen);
        std::memcpy(badFlagBytes.data() + 12, &crc, sizeof(crc));
        TEST_ASSERT_FALSE(OnBoardStateCodec::decode(badFlagBytes.data(), badFlagBytes.size(), dst));
    }

    // 7. Backward compatibility: valid V5, V6, V7, V8, & V9 binary states WITH points decode cleanly under V10 codec!
    {
        OnBoardStateCodec::PersistedState onePt = src;
        onePt.points.resize(1);
        onePt.points[0].hasA3Embedding = false;
        onePt.points[0].flowCapSaturatedFrac = 0.68f;
        onePt.comparisons.clear();
        onePt.bestPointIndex = 0u;
        onePt.hasLatestRecommendation = false;
        onePt.hasActiveUnifiedIntent = false;
        onePt.unifiedRequestedIntents.clear();
        std::vector<std::uint8_t> v10Bytes;
        TEST_ASSERT_TRUE(OnBoardStateCodec::encode(onePt, v10Bytes));
        OnBoardStateCodec::PersistedState v10Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v10Bytes.data(), v10Bytes.size(), v10Dst));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.68f, v10Dst.points[0].flowCapSaturatedFrac);

        // Zero-trust invalid flowCapSaturatedFrac rejected on encode.
        auto badCap = onePt;
        badCap.points[0].flowCapSaturatedFrac = 1.25f;
        std::vector<std::uint8_t> tmpBad;
        TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badCap, tmpBad));
        badCap.points[0].flowCapSaturatedFrac = std::numeric_limits<float>::quiet_NaN();
        TEST_ASSERT_FALSE(OnBoardStateCodec::encode(badCap, tmpBad));

        auto reheader = [](std::vector<std::uint8_t> b, std::uint16_t ver) {
            const std::uint32_t plen = static_cast<std::uint32_t>(b.size() - OnBoardStateCodec::HEADER_SIZE);
            const std::uint32_t crc = OnBoardStateCodec::crc32(b.data() + OnBoardStateCodec::HEADER_SIZE, plen);
            std::memcpy(b.data() + 4, &ver, sizeof(ver));
            std::memcpy(b.data() + 8, &plen, sizeof(plen));
            std::memcpy(b.data() + 12, &crc, sizeof(crc));
            return b;
        };
        // Strip 4-byte V10 point suffix [flowCapSaturatedFrac(4)] immediately before [cmpCount(2), hasRec(1), v8Tail(38), v9Dir(1)] -> exact V9!
        std::vector<std::uint8_t> v9Bytes = v10Bytes;
        v9Bytes.erase(v9Bytes.end() - 46, v9Bytes.end() - 42);
        v9Bytes = reheader(v9Bytes, 9u);
        OnBoardStateCodec::PersistedState v9Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v9Bytes.data(), v9Bytes.size(), v9Dst));
        TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(v9Dst.points.size()));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, v9Dst.points[0].flowCapSaturatedFrac);

        // Strip 1-byte V9 unlockDir tail AND 10-byte V9 point suffix [hasAppR(1), appR(4), hasAppP(1), appP(4)]
        // immediately before [cmpCount(2), hasRec(1), v8Tail(38)] to produce an exact legacy V8 buffer!
        std::vector<std::uint8_t> v8Bytes = v9Bytes;
        v8Bytes.resize(v8Bytes.size() - 1u); // drop 1-byte V9 unlockDir tail
        v8Bytes.erase(v8Bytes.end() - 51, v8Bytes.end() - 41); // drop 10-byte V9 point suffix before [cmpCount(2), hasRec(1), v8Tail(38)]
        v8Bytes = reheader(v8Bytes, 8u);
        OnBoardStateCodec::PersistedState v8Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v8Bytes.data(), v8Bytes.size(), v8Dst));
        TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(v8Dst.points.size()));
        TEST_ASSERT_FALSE(v8Dst.points[0].hasAppliedMaxPressureBar);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, v8Dst.points[0].flowCapSaturatedFrac);
        TEST_ASSERT_EQUAL_INT8(0, v8Dst.unifiedPendingUnlockDirection);

        // Strip the 38-byte V8 state tail AND the 13-byte V8 point suffix [peakP(4), flowFrac(4), shotTime(4), timedOut(1)]
        // immediately before [cmpCount(2), hasRec(1)] to produce an exact legacy V7 buffer!
        std::vector<std::uint8_t> v7Bytes = v8Bytes;
        v7Bytes.resize(v7Bytes.size() - 38u); // drop V8 unified tail
        v7Bytes.erase(v7Bytes.end() - 16, v7Bytes.end() - 3); // drop 13-byte V8 point suffix before [cmpCount(2), hasRec(1)]
        v7Bytes = reheader(v7Bytes, 7u);
        OnBoardStateCodec::PersistedState v7Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v7Bytes.data(), v7Bytes.size(), v7Dst));
        TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(v7Dst.points.size()));
        TEST_ASSERT_FALSE(v7Dst.hasActiveUnifiedIntent);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.0f, v7Dst.points[0].realizedPeakPressureBar);

        auto makeLegacyFromV7 = [&](std::size_t removeCount, std::uint16_t legacyVer) {
            std::vector<std::uint8_t> b = v7Bytes;
            b.erase(b.end() - static_cast<std::ptrdiff_t>(3u + removeCount), b.end() - 3);
            return reheader(b, legacyVer);
        };

        const auto v6Bytes = makeLegacyFromV7(17u, 6u);
        OnBoardStateCodec::PersistedState v6Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v6Bytes.data(), v6Bytes.size(), v6Dst));
        TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(v6Dst.points.size()));
        TEST_ASSERT_EQUAL_STRING("shot_001", v6Dst.points[0].shotId.c_str());
        TEST_ASSERT_FALSE(v6Dst.points[0].hasObservedLogG0);
        TEST_ASSERT_EQUAL_INT64(0, v6Dst.points[0].timestampS);

        const auto v5Bytes = makeLegacyFromV7(18u, 5u);
        OnBoardStateCodec::PersistedState v5Dst;
        TEST_ASSERT_TRUE(OnBoardStateCodec::decode(v5Bytes.data(), v5Bytes.size(), v5Dst));
        TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(v5Dst.points.size()));
        TEST_ASSERT_EQUAL_STRING("shot_001", v5Dst.points[0].shotId.c_str());
        TEST_ASSERT_FALSE(v5Dst.points[0].hasA3Embedding);
        TEST_ASSERT_FALSE(v5Dst.points[0].hasObservedLogG0);
        TEST_ASSERT_TRUE(v5Dst.points[0].hasRewardFeatures);
    }
}

static void test_event_set_overwrites_in_place_without_shadowing() {
    Event ev;
    ev.id = "rl:preference";
    ev.setInt("decision_persisted", 0);
    ev.setInt("decision_persisted", 1);
    TEST_ASSERT_EQUAL_INT(1, ev.getInt("decision_persisted"));
    TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(ev.data.size()));

    ev.setInt64("timestamp", 100);
    ev.setInt64("timestamp", 1794214200);
    TEST_ASSERT_EQUAL_INT64(1794214200, ev.getInt64("timestamp"));

    ev.setFloat("value", 1.25f);
    ev.setFloat("value", 9.5f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.5f, ev.getFloat("value"));

    ev.setString("error", "stale_error");
    ev.setString("error", "");
    TEST_ASSERT_EQUAL_STRING("", ev.getString("error").c_str());

    int a = 1, b = 2;
    ev.setPointer("ctx", &a);
    ev.setPointer("ctx", &b);
    TEST_ASSERT_EQUAL_PTR(&b, ev.getPointer<int>("ctx"));
    TEST_ASSERT_EQUAL_UINT32(5u, static_cast<uint32_t>(ev.data.size()));
}

static void test_grinder_rebase_and_intended_position_staging_zero_trust() {
    AutoTuning::RecipeDomain domain;
    domain.grindRadiusSteps = 10.0f;
    domain.doseMinG = 18.0f;
    domain.doseMaxG = 22.0f;
    domain.targetOutputMinG = 27.0f;
    domain.targetOutputMaxG = 60.0f;

    // 1. Live Mokkom 64 initial exploration scenario (higher_is_coarser, absRef=25, currentAbs=24, rel=-1 -> probe rel=-2 / abs=23).
    AutoTuning::GrinderSnapshot mokkom;
    mokkom.contextId = "grinder_mokkom_64";
    mokkom.calibrationMode = "absolute_display_calibrated";
    mokkom.adjustmentMode = "stepless";
    mokkom.stepDirection = "higher_is_coarser";
    mokkom.referenceLabel = "Initial setting";
    mokkom.micronsPerStep = 15.0f;
    mokkom.currentAbsoluteStep = 24.0f;
    mokkom.absoluteReferenceStep = 25.0f;
    mokkom.relativeStepsFromReference = -1.0f;
    mokkom.observed = true; // Even if caller passed observed=true, staging must force observed=false!

    AutoTuning::Recommendation rec;
    rec.projectedRelativeStepFromReference = -2.0f;
    rec.grindDeltaStepsFromCurrent = 0.0f; // stale / un-rebased before apply
    std::string reason;
    TEST_ASSERT_TRUE(AutoTuning::rebaseRecommendationGrind(rec, mokkom, domain, reason));
    TEST_ASSERT_EQUAL_STRING("", reason.c_str());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, rec.grindDeltaStepsFromCurrent);
    TEST_ASSERT_TRUE(rec.currentAbsoluteStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 24.0f, *rec.currentAbsoluteStep);
    TEST_ASSERT_TRUE(rec.absoluteReferenceStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 25.0f, *rec.absoluteReferenceStep);
    TEST_ASSERT_TRUE(rec.projectedAbsoluteStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 23.0f, *rec.projectedAbsoluteStep);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 15.0f, rec.grindDeltaMicronsFromCurrent);          // -1 * 15 * -1 = +15 um finer
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 30.0f, rec.projectedRelativeMicronsFromReference); // -2 * 15 * -1 = +30 um finer

    AutoTuning::GrinderSnapshot staged;
    TEST_ASSERT_TRUE(AutoTuning::computeIntendedGrinderPosition(rec, mokkom, staged));
    TEST_ASSERT_FALSE(staged.observed); // Zero-trust follow-through: staging never marks physical movement observed!
    TEST_ASSERT_TRUE(staged.relativeStepsFromReference.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, *staged.relativeStepsFromReference);
    TEST_ASSERT_TRUE(staged.currentAbsoluteStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 23.0f, *staged.currentAbsoluteStep);
    TEST_ASSERT_TRUE(staged.absoluteReferenceStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 25.0f, *staged.absoluteReferenceStep);
    TEST_ASSERT_EQUAL_STRING("absolute_display_calibrated", staged.calibrationMode.c_str());

    // 2. No-op when grinder is already at the intended position and delta is zero.
    AutoTuning::Recommendation alreadyThere = rec;
    alreadyThere.grindDeltaStepsFromCurrent = 0.0f;
    TEST_ASSERT_FALSE(AutoTuning::computeIntendedGrinderPosition(alreadyThere, staged, staged));
    TEST_ASSERT_FALSE(staged.observed);

    // 3. Restore-best case: grinder moved to rel=-2 (abs=23), best shot was at rel=-1 (abs=24).
    AutoTuning::GrinderSnapshot movedGrinder = mokkom;
    movedGrinder.currentAbsoluteStep = 23.0f;
    movedGrinder.relativeStepsFromReference = -2.0f;
    AutoTuning::Recommendation restoreRec;
    restoreRec.projectedRelativeStepFromReference = -1.0f;
    restoreRec.grindDeltaStepsFromCurrent = 0.0f;
    TEST_ASSERT_TRUE(AutoTuning::rebaseRecommendationGrind(restoreRec, movedGrinder, domain, reason));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, restoreRec.grindDeltaStepsFromCurrent);
    TEST_ASSERT_TRUE(restoreRec.projectedAbsoluteStep.has_value());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 24.0f, *restoreRec.projectedAbsoluteStep);
    AutoTuning::GrinderSnapshot restoredStaged;
    TEST_ASSERT_TRUE(AutoTuning::computeIntendedGrinderPosition(restoreRec, movedGrinder, restoredStaged));
    TEST_ASSERT_FALSE(restoredStaged.observed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, *restoredStaged.relativeStepsFromReference);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 24.0f, *restoredStaged.currentAbsoluteStep);

    // 4. Relative-only calibrated grinder (higher_is_finer, no absolute step).
    AutoTuning::GrinderSnapshot relOnly;
    relOnly.stepDirection = "higher_is_finer";
    relOnly.micronsPerStep = 10.0f;
    relOnly.relativeStepsFromReference = 0.5f;
    AutoTuning::Recommendation relRec;
    relRec.projectedRelativeStepFromReference = 1.5f;
    TEST_ASSERT_TRUE(AutoTuning::rebaseRecommendationGrind(relRec, relOnly, domain, reason));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, relRec.grindDeltaStepsFromCurrent);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, relRec.grindDeltaMicronsFromCurrent);
    TEST_ASSERT_FALSE(relRec.projectedAbsoluteStep.has_value());
    AutoTuning::GrinderSnapshot relStaged;
    TEST_ASSERT_TRUE(AutoTuning::computeIntendedGrinderPosition(relRec, relOnly, relStaged));
    TEST_ASSERT_FALSE(relStaged.observed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, *relStaged.relativeStepsFromReference);
    TEST_ASSERT_FALSE(relStaged.currentAbsoluteStep.has_value());
    TEST_ASSERT_EQUAL_STRING("relative_calibrated", relStaged.calibrationMode.c_str());

    // 5. Boundary & invalid-input rejections (out-of-domain, NaN, Inf, missing active position).
    AutoTuning::Recommendation outOfDomain = rec;
    outOfDomain.projectedRelativeStepFromReference = 10.5f; // > grindRadiusSteps (10.0)
    TEST_ASSERT_FALSE(AutoTuning::rebaseRecommendationGrind(outOfDomain, mokkom, domain, reason));

    AutoTuning::Recommendation nanRec = rec;
    nanRec.projectedRelativeStepFromReference = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(AutoTuning::rebaseRecommendationGrind(nanRec, mokkom, domain, reason));
    TEST_ASSERT_FALSE(AutoTuning::computeIntendedGrinderPosition(nanRec, mokkom, staged));

    AutoTuning::Recommendation hugeRec = rec;
    hugeRec.projectedRelativeStepFromReference = 15000.0f;
    TEST_ASSERT_FALSE(AutoTuning::computeIntendedGrinderPosition(hugeRec, mokkom, staged));

    AutoTuning::GrinderSnapshot unpositioned;
    TEST_ASSERT_FALSE(AutoTuning::rebaseRecommendationGrind(rec, unpositioned, domain, reason));
    TEST_ASSERT_EQUAL_STRING("active grinder position is unavailable", reason.c_str());
    // Unpositioned grinder still stages relativeStepsFromReference cleanly with observed=false.
    AutoTuning::GrinderSnapshot unposStaged;
    TEST_ASSERT_TRUE(AutoTuning::computeIntendedGrinderPosition(rec, unpositioned, unposStaged));
    TEST_ASSERT_FALSE(unposStaged.observed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, *unposStaged.relativeStepsFromReference);
}

// ---------------------------------------------------------------------------
// Group E: 2-Mode On-Board Optimization (NeubayRL2D & StaticProfile3D)
// ---------------------------------------------------------------------------

static void test_onboard_optimization_modes_2d_only(void) {
    // 1. 3D CPBO removed: all valid keys & legacy bytes map cleanly to 2D [grind, dose] (yield always locked).
    OnBoardOpt::ControlMode parsed = OnBoardOpt::ControlMode::StaticProfile3D;
    TEST_ASSERT_TRUE(OnBoardOpt::parseControlModeKey("neubay_rl_2d", parsed));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<uint8_t>(parsed));
    TEST_ASSERT_TRUE(OnBoardOpt::modeLocksYieldToActor(parsed));
    TEST_ASSERT_TRUE(OnBoardOpt::parseControlModeKey("stackelberg_2d", parsed));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<uint8_t>(parsed));
    TEST_ASSERT_TRUE(OnBoardOpt::parseControlModeKey("static_profile_3d", parsed));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<uint8_t>(parsed));
    TEST_ASSERT_TRUE(OnBoardOpt::modeLocksYieldToActor(OnBoardOpt::ControlMode::StaticProfile3D));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<uint8_t>(OnBoardOpt::controlModeFromByte(1u)));
    TEST_ASSERT_EQUAL_STRING("neubay_rl_2d", OnBoardOpt::controlModeKey(OnBoardOpt::ControlMode::StaticProfile3D));
    TEST_ASSERT_TRUE(OnBoardOpt::parseControlModeKey("recipe_only", parsed));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D),
                            static_cast<uint8_t>(parsed));
    TEST_ASSERT_FALSE(OnBoardOpt::parseControlModeKey("spline_only", parsed));
    TEST_ASSERT_FALSE(OnBoardOpt::parseControlModeKey("joint_6d", parsed));
    TEST_ASSERT_FALSE(OnBoardOpt::parseControlModeKey("", parsed));

    // Automatic mode derivation ALWAYS resolves to 2D [grind, dose] whether Live Assist is ON or OFF.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D),
                            static_cast<uint8_t>(OnBoardOpt::deriveEffectiveControlMode(true, false)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D),
                            static_cast<uint8_t>(OnBoardOpt::deriveEffectiveControlMode(true, true)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D),
                            static_cast<uint8_t>(OnBoardOpt::deriveEffectiveControlMode(false, false)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(OnBoardOpt::ControlMode::NeubayRL2D),
                            static_cast<uint8_t>(OnBoardOpt::deriveEffectiveControlMode(false, true)));
}

static void test_canonical_machine_id_and_recommendation_context_matching(void) {
    TEST_ASSERT_EQUAL_STRING("gaggimate:AA_BB_CC_DD_EE_FF",
                             AutoTuning::canonicalMachineIdFromMac("AA:BB:CC:DD:EE:FF").c_str());
    TEST_ASSERT_EQUAL_STRING("esp32s3_onboard", AutoTuning::canonicalMachineIdFromMac("").c_str());
    TEST_ASSERT_EQUAL_STRING("custom_fallback", AutoTuning::canonicalMachineIdFromMac("", "custom_fallback").c_str());

    const AutoTuning::TasteGoal goal = AutoTuning::TasteGoal::balanced();
    AutoTuning::TasteGoal customGoal = goal;
    customGoal.mode = AutoTuning::TasteGoalMode::Custom;
    customGoal.targets[static_cast<std::size_t>(AutoTuning::TasteAttribute::Sweet)] = AutoTuning::TasteLevel::High;

    // Reproduce the Shot-1 apply failure: AutoTuningCapture stamps "gaggimate:AA_BB_..." on the shot/recommendation.
    AutoTuning::Recommendation rec;
    rec.machineId = "gaggimate:AA_BB_CC_DD_EE_FF";
    rec.beanContextId = "bean_ethiopia";
    rec.grinderContextId = "grinder_mokkom";
    rec.profileId = "espressorl_adaptive";
    rec.tasteGoal = goal;

    // Raw colon-separated MAC must NOT match (what previously caused apply refusal on Shot 1).
    TEST_ASSERT_FALSE(AutoTuning::recommendationContextMatches(rec, "AA:BB:CC:DD:EE:FF", "bean_ethiopia",
                                                               "grinder_mokkom", "espressorl_adaptive", goal));

    // Canonicalized MAC matches across capture -> on-board apply -> WebUI saved recommendation.
    const std::string canonical = AutoTuning::canonicalMachineIdFromMac("AA:BB:CC:DD:EE:FF");
    TEST_ASSERT_TRUE(AutoTuning::recommendationContextMatches(rec, canonical, "bean_ethiopia", "grinder_mokkom",
                                                              "espressorl_adaptive", goal));

    // Zero-trust: any changed or empty context field still fails cleanly.
    TEST_ASSERT_FALSE(AutoTuning::recommendationContextMatches(rec, canonical, "bean_other", "grinder_mokkom",
                                                               "espressorl_adaptive", goal));
    TEST_ASSERT_FALSE(AutoTuning::recommendationContextMatches(rec, canonical, "bean_ethiopia", "grinder_mokkom",
                                                               "", goal));
    TEST_ASSERT_FALSE(AutoTuning::recommendationContextMatches(rec, canonical, "bean_ethiopia", "grinder_mokkom",
                                                               "espressorl_adaptive", customGoal));
}

static void test_pumped_water_tracker_protects_descale_from_stale_pre_tare_samples(void) {
    // Previous cycle left controller cumulative water_pumped at 350 mL (>= Descale Phase 0 300 mL target).
    PumpedWaterTracker tracker(350.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.totalPumped());

    // In-flight pre-tare SensorData samples arrive before controller processes comms.tare().
    tracker.update(350.0f);
    tracker.update(350.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.phasePumped());
    TEST_ASSERT_TRUE(tracker.phasePumped() < 300.0f);

    // Controller processes tare() and resets _pumpedWater to 0, then begins pumping.
    tracker.update(0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.phasePumped());
    tracker.update(1.5f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, tracker.phasePumped());
    tracker.update(150.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 150.0f, tracker.phasePumped());
    tracker.update(300.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 300.0f, tracker.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 300.0f, tracker.totalPumped());

    // Transition into Wait phases and then Phase 4 ("300ml Steam Flush"): phasePumped resets, totalPumped continues.
    tracker.onPhaseChange();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, tracker.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 300.0f, tracker.totalPumped());
    tracker.update(450.0f);
    tracker.update(600.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 300.0f, tracker.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 600.0f, tracker.totalPumped());

    // Zero-trust invalid telemetry rejection (NaN, Inf, negative).
    tracker.update(std::numeric_limits<float>::quiet_NaN());
    tracker.update(std::numeric_limits<float>::infinity());
    tracker.update(-25.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 300.0f, tracker.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 600.0f, tracker.totalPumped());

    // Immediate post-tare sample (tare completed before first update after non-zero baseline).
    PumpedWaterTracker fastTare(350.0f);
    fastTare.update(4.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.2f, fastTare.phasePumped());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.2f, fastTare.totalPumped());

    // Negative / NaN initial baseline is sanitized to 0.
    PumpedWaterTracker badInit(-12.0f);
    badInit.update(10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, badInit.phasePumped());
}

static void test_live_lease_yield_stop_persistence_ratio_replacement_and_phase_carryover() {
    LiveBrewLease lease;
    LiveBrewLeaseCommand cmd;
    cmd.mode = LiveLeasePumpMode::PRESSURE;
    cmd.pressureTargetBar = 8.5f;
    cmd.flowTargetMlS = 4.5f;
    cmd.leaseDurationMs = 500u;
    cmd.shadowOnly = false;
    cmd.fullEnvelopeMode = true;
    cmd.hasYieldStopTarget = true;
    cmd.yieldStopTargetG = 53.0f;

    // 1. Standard profile (allowFullEnvelope=false) rejects full-envelope yield stop.
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1000u, false, false));
    float yOut = 0.0f;
    TEST_ASSERT_FALSE(lease.peekYieldStop(1050u, yOut));
    TEST_ASSERT_FALSE(lease.resolveYieldStop(1050u, yOut));

    // 2. Shadow mode never activates or exposes a leased yield stop.
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1000u, true, true));
    TEST_ASSERT_FALSE(lease.hasLeasedYieldStop());
    TEST_ASSERT_FALSE(lease.peekYieldStop(1050u, yOut));

    // 3. Live full-envelope lease persists yield stop, clamps [15, 85], and rejects NaN/Inf.
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1000u, false, true));
    TEST_ASSERT_TRUE(lease.hasLeasedYieldStop());
    TEST_ASSERT_TRUE(lease.isFullEnvelopeUnexpired(1400u));
    TEST_ASSERT_TRUE(lease.peekYieldStop(1400u, yOut));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 53.0f, yOut);

    cmd.yieldStopTargetG = 140.0f; // clamps to 85g hard ceiling
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1250u, false, true));
    TEST_ASSERT_TRUE(lease.resolveYieldStop(1300u, yOut));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 85.0f, yOut);

    cmd.yieldStopTargetG = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1350u, false, true));
    // Previous valid leased yield stop remains intact until expiry.
    TEST_ASSERT_TRUE(lease.peekYieldStop(1400u, yOut));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 85.0f, yOut);

    cmd.yieldStopTargetG = std::numeric_limits<float>::infinity();
    TEST_ASSERT_FALSE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, 1400u, false, true));

    // 4. Replace TARGET_TYPE_VOLUMETRIC / TARGET_TYPE_RATIO cleanly while keeping non-volumetric targets.
    enum class MockType { VOL, RATIO, PRESS, PUMPED };
    enum class MockOp { LTE, GTE };
    struct MockTarget {
        MockType type;
        MockOp operator_;
        float value;
    };

    // Case A: Ratio + Pressure + duplicate Volumetric -> collapsed to single VOL >= 53.0g + untouched PRESS.
    std::vector<MockTarget> ratioPhase = {
        {MockType::PRESS, MockOp::GTE, 9.0f},
        {MockType::RATIO, MockOp::GTE, 2.0f},
        {MockType::VOL, MockOp::GTE, 43.0f},
    };
    replaceVolumetricOrRatioTargets(ratioPhase, MockType::VOL, MockType::RATIO, MockOp::GTE, 53.0f);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(ratioPhase.size()));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MockType::PRESS), static_cast<int>(ratioPhase[0].type));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.0f, ratioPhase[0].value);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MockType::VOL), static_cast<int>(ratioPhase[1].type));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(MockOp::GTE), static_cast<int>(ratioPhase[1].operator_));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 53.0f, ratioPhase[1].value);

    // Case B: Empty phase (Pre-Wet / Ramp) -> appends VOL >= 53.0g.
    std::vector<MockTarget> preWetTargets;
    replaceVolumetricOrRatioTargets(preWetTargets, MockType::VOL, MockType::RATIO, MockOp::GTE, 53.0f);
    TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(preWetTargets.size()));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 53.0f, preWetTargets[0].value);

    // 5. Phase-transition carry-over: Extract -> Tail at w=43.2g with stale Tail fallback=43.0g and live leased=53.0g.
    cmd.yieldStopTargetG = 53.0f;
    const uint32_t nearWrap = 0xFFFFFF9Cu;
    TEST_ASSERT_TRUE(lease.submit(cmd, LiveLeasePumpMode::PRESSURE, 8.0f, 4.0f, nearWrap, false, true));

    std::vector<MockTarget> tailBaseTargets = {{MockType::VOL, MockOp::GTE, 43.0f}};
    std::vector<MockTarget> currentTargets = tailBaseTargets;
    const uint32_t transitionTime = nearWrap + 200u; // 200 ms elapsed across wraparound (unexpired)
    TEST_ASSERT_TRUE(lease.isFullEnvelopeUnexpired(transitionTime));
    TEST_ASSERT_TRUE(lease.resolveYieldStop(transitionTime, yOut));
    replaceVolumetricOrRatioTargets(currentTargets, MockType::VOL, MockType::RATIO, MockOp::GTE, yOut);
    // Shot at 43.2g MUST NOT stop prematurely against Tail's stale 43.0g fallback!
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 53.0f, currentTargets[0].value);
    TEST_ASSERT_FALSE(43.2f >= currentTargets[0].value);
    TEST_ASSERT_TRUE(53.1f >= currentTargets[0].value);

    // 6. Wrap-safe deadman expiry clears leasedYieldStopG so caller cleanly restores basePhaseTargets (43.0g).
    const uint32_t expiredTime = nearWrap + 501u;
    const uint32_t prevExpired = lease.diagnostics().expiredCount;
    TEST_ASSERT_FALSE(lease.peekYieldStop(expiredTime, yOut));
    TEST_ASSERT_EQUAL_UINT32(prevExpired, lease.diagnostics().expiredCount); // peek must not mutate expiry counter
    TEST_ASSERT_FALSE(lease.resolveYieldStop(expiredTime, yOut));
    TEST_ASSERT_EQUAL_UINT32(prevExpired + 1u, lease.diagnostics().expiredCount);
    TEST_ASSERT_FALSE(lease.isActive());
    TEST_ASSERT_FALSE(lease.hasLeasedYieldStop());
    currentTargets = tailBaseTargets;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 43.0f, currentTargets[0].value);
}

static void test_volumetric_rate_calculator_responsive_window_wraparound_and_invalid_inputs() {
    // Post-stop settle constant must stay 4000 ms while responsive brew rate window is 1250 ms.
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 4000.0, PREDICTIVE_TIME);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1250.0, BREW_PREDICTIVE_RATE_WINDOW_MS);

    // 1. Step-change responsiveness: flow ramps from 1.0 g/s to 3.0 g/s at t = 4000 ms.
    // After 1.25 s at 3.0 g/s (t = 5250 ms), the 1250 ms window fully tracks 3.0 g/s,
    // whereas the old 4000 ms window still severely lags behind.
    VolumetricRateCalculator fastCalc(BREW_PREDICTIVE_RATE_WINDOW_MS);
    VolumetricRateCalculator slowCalc(PREDICTIVE_TIME);
    double w = 0.0;
    for (unsigned long t = 1000UL; t <= 5300UL; t += 100UL) {
        if (t > 1000UL) {
            const double rateGPerS = (t <= 4000UL) ? 1.0 : 3.0;
            w += rateGPerS * 0.1;
        }
        fastCalc.addMeasurementAt(w, t);
        slowCalc.addMeasurementAt(w, t);
    }
    const double fastRateGPerS = fastCalc.getRate(5300UL) * 1000.0;
    const double slowRateGPerS = slowCalc.getRate(5300UL) * 1000.0;
    TEST_ASSERT_DOUBLE_WITHIN(0.05, 3.0, fastRateGPerS);
    TEST_ASSERT_TRUE(slowRateGPerS < 2.0); // old 4s window lags >1 g/s behind!

    // 2. Wrap-safe millis() rollover across 0xFFFFFFFFUL -> 0 at steady 2.0 g/s.
    VolumetricRateCalculator wrapCalc(BREW_PREDICTIVE_RATE_WINDOW_MS);
    const unsigned long startWrap = 0xFFFFFF00UL;
    double wWrap = 10.0;
    for (unsigned long step = 0; step <= 10UL; ++step) {
        const unsigned long ts = startWrap + step * 100UL;
        if (step > 0) {
            wWrap += 0.2; // 2.0 g/s
        }
        wrapCalc.addMeasurementAt(wWrap, ts);
    }
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 2.0, wrapCalc.getRate(startWrap + 1000UL) * 1000.0);

    // 3. Invalid-input zero-trust: NaN/Inf ignored, flat/decreasing weights return 0.0, single sample returns 0.0.
    VolumetricRateCalculator badCalc(BREW_PREDICTIVE_RATE_WINDOW_MS);
    badCalc.addMeasurementAt(std::numeric_limits<double>::quiet_NaN(), 100UL);
    badCalc.addMeasurementAt(std::numeric_limits<double>::infinity(), 200UL);
    badCalc.addMeasurementAt(5.0, 300UL);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, badCalc.getRate(300UL));
    badCalc.addMeasurementAt(4.0, 400UL); // decreasing weight -> clamped to 0.0
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, badCalc.getRate(400UL));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, badCalc.getOvershootAdjustMillis(36.0, std::numeric_limits<double>::quiet_NaN()));
}

static void test_scale_vibration_and_cup_removal_guard_plus_flow_resume_ceiling() {
    // 1. Pump startup negative scale vibration (-4.7 g .. -1.2 g .. 0.0 g .. 2.8 g) must NEVER skip RL ticks.
    float maxWeightG = 0.0f;
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(-1.2f, maxWeightG));
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(-4.7f, maxWeightG));
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(-19.5f, maxWeightG));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, maxWeightG);
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(2.5f, maxWeightG));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.5f, maxWeightG);
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(-1.5f, maxWeightG)); // Still < 3 g threshold

    // 2. Non-finite weights leave maxWeightG untouched and do not trip cup removal.
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(std::numeric_limits<float>::quiet_NaN(), maxWeightG));
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(std::numeric_limits<float>::infinity(), maxWeightG));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.5f, maxWeightG);

    // 3. Severe pre-flow cup removal off tared scale (< -20 g) triggers guard cleanly.
    float preFlowMax = 0.0f;
    TEST_ASSERT_TRUE(shouldSkipLiveSampleForCupRemoval(-85.0f, preFlowMax));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, preFlowMax);

    // 4. Once beverage accumulates (>= 3 g), normal +/-1.5 g jitter stays alive while true cup lift skips.
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(15.0f, maxWeightG));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 15.0f, maxWeightG);
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(13.5f, maxWeightG)); // 1.5 g vibration jitter OK
    TEST_ASSERT_TRUE(shouldSkipLiveSampleForCupRemoval(12.5f, maxWeightG));  // > 2.0 g drop -> cup removed
    TEST_ASSERT_TRUE(shouldSkipLiveSampleForCupRemoval(0.0f, maxWeightG));   // cup lifted off scale
    TEST_ASSERT_TRUE(shouldSkipLiveSampleForCupRemoval(-120.0f, maxWeightG));

    // 5. Corrupted negative/NaN maxLiveWeightG self-heals.
    float badMax = -5.0f;
    TEST_ASSERT_FALSE(shouldSkipLiveSampleForCupRemoval(-2.0f, badMax));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, badMax);

    // 6. Full-envelope FLOW lease start & post-expiry resume must hold open bounded ceiling (10.2 bar)
    //    immediately without slewing upward from basePressureBar (0.9 bar), while hard-clamping >10.5 bar.
    LiveBrewLease lease;
    LiveBrewLeaseCommand flowCmd;
    flowCmd.mode = LiveLeasePumpMode::FLOW;
    flowCmd.pressureTargetBar = 10.2f;
    flowCmd.flowTargetMlS = 2.2f;
    flowCmd.leaseDurationMs = 500u;
    flowCmd.shadowOnly = false;
    flowCmd.fullEnvelopeMode = true;

    TEST_ASSERT_TRUE(lease.submit(flowCmd, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, 1000u, false, true));
    LiveLeasePumpMode outMode = LiveLeasePumpMode::SIMPLE;
    float outP = 0.0f, outQ = 0.0f;
    TEST_ASSERT_TRUE(lease.resolve(1100u, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, outMode, outP, outQ));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LiveLeasePumpMode::FLOW), static_cast<uint8_t>(outMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.2f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.2f, outQ);

    // Over-limit pressure ceiling in FLOW mode is still hard-clamped to 10.5 bar.
    flowCmd.pressureTargetBar = 14.0f;
    TEST_ASSERT_TRUE(lease.submit(flowCmd, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, 1250u, false, true));
    TEST_ASSERT_TRUE(lease.resolve(1300u, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.5f, outP);

    // Expire lease cleanly, then resume in FLOW mode: pressure cap must NOT pinch down to 0.9 + 0.75 = 1.65 bar.
    TEST_ASSERT_FALSE(lease.resolve(1800u, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, outMode, outP, outQ));
    flowCmd.pressureTargetBar = 10.2f;
    flowCmd.flowTargetMlS = 6.0f;
    TEST_ASSERT_TRUE(lease.submit(flowCmd, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, 2500u, false, true));
    TEST_ASSERT_TRUE(lease.resolve(2600u, LiveLeasePumpMode::PRESSURE, 0.9f, 2.0f, outMode, outP, outQ));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.2f, outP);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f, outQ); // Active flow slews fresh from base 2.0 + 1.0 = 3.0 mL/s!
}

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_live_lease_shadow_mode_never_actuates);
    RUN_TEST(test_live_lease_corridor_slew_and_deadman_expiry);
    RUN_TEST(test_live_lease_uint32_wraparound_and_invalid_inputs);
    RUN_TEST(test_live_lease_full_envelope_adaptive_mode_and_deadman_fallback);
    RUN_TEST(test_live_lease_standard_mixed_lever_profile_mode_alignment);
    RUN_TEST(test_router_onboard_and_offboard_isolation);
    RUN_TEST(test_onboard_state_codec_roundtrip_and_zero_trust_corruption);
    RUN_TEST(test_event_set_overwrites_in_place_without_shadowing);
    RUN_TEST(test_grinder_rebase_and_intended_position_staging_zero_trust);
    RUN_TEST(test_onboard_optimization_modes_2d_only);
    RUN_TEST(test_canonical_machine_id_and_recommendation_context_matching);
    RUN_TEST(test_pumped_water_tracker_protects_descale_from_stale_pre_tare_samples);
    RUN_TEST(test_live_lease_yield_stop_persistence_ratio_replacement_and_phase_carryover);
    RUN_TEST(test_volumetric_rate_calculator_responsive_window_wraparound_and_invalid_inputs);
    RUN_TEST(test_scale_vibration_and_cup_removal_guard_plus_flow_resume_ceiling);
    return UNITY_END();
}
