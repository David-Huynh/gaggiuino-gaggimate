// Unit & parity tests for portable C++17 lib/EspressoRLCore.
// Host-side, zero ESP32/Arduino/WiFi runtime.
//
// Groups:
//   A — HydraulicControlEnvelope, Darcy Targets, Kalman Hydraulics & Per-Shot Step Caps
//   B — Level 1 Trust Region Dynamics & Local Preference Override on Candidate A
//   C — RFC 8032 Ed25519 Verification & Signing Parity
//   D — Shared Helpers, 2D Stackelberg Outer BO Pipeline, Shot-1 Exploration, TIE & Grinder Slopes

#include <unity.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

// Direct-include EspressoRLCore pure-STL TUs (standard PlatformIO native Unity pattern).
#include "CpboHydraulicPrior.cpp"
#include "Ed25519Verify.cpp"
#include "EmbeddedCpbo.cpp"
#include "FollowerValueSurface.cpp"
#include "HydraulicControl.h"
#include "NeubayActorRuntime.cpp"
#include "PuckHydraulicsKalman.cpp"
#include "StackelbergOuterOptimizer.cpp"
#include "OnBoardCpboPipeline.cpp"
#include "OnBoardOptimizationMode.h"
#include "OnBoardStateCodec.h"
#include "PreferenceH3Encoder.cpp"
#include "SequenceRbRLEncoder.cpp"

using namespace EspressoRL;

// ---------------------------------------------------------------------------
// Group A — HydraulicControlEnvelope, Darcy Targets, Kalman & Per-Shot Step Caps
// ---------------------------------------------------------------------------

static void test_control_envelope_corridor_slew_and_invalid_inputs() {
    HydraulicControlEnvelope env;
    // Corridor around base=8.0 is [5.5, 10.5]; slew from prev=8.0 at dt=0.25s is +/-0.75 -> [7.25, 8.75].
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.75f, env.clampPressureTarget(12.0f, 8.0f, 8.0f, 0.25f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 7.25f, env.clampPressureTarget(1.0f, 8.0f, 8.0f, 0.25f));
    // Corridor around base=2.0 flow is [0.8, 3.2]; slew from prev=2.0 at dt=0.25s is +/-1.0 -> [1.0, 3.0].
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, env.clampFlowTarget(10.0f, 2.0f, 2.0f, 0.25f));
    // NaN proposed target safely falls back to clamped base target.
    TEST_ASSERT_FLOAT_WITHIN(
        1e-5f, 8.0f, env.clampPressureTarget(std::numeric_limits<float>::quiet_NaN(), 8.0f, 8.0f, 0.25f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, env.clampFlowTarget(2.5f, 2.0f, 2.0f, 0.0f));
}

static void test_kalman_hydraulics_darcy_channeling_and_step_cap() {
    // 1. Canonical Darcy puck conductance ordering: SOUP > Turbo > Classic; invalid inputs <= 0.
    const double gClassic = computeShotConductance(1.3, 9.0);
    const double gTurbo = computeShotConductance(3.0, 6.0);
    const double gSoup = computeShotConductance(4.0, 2.0);
    TEST_ASSERT_TRUE(gClassic > 0.0 && gTurbo > gClassic && gSoup > gTurbo);
    TEST_ASSERT_TRUE(computeShotConductance(0.0, 9.0) <= 0.0);
    TEST_ASSERT_TRUE(computeShotConductance(-1.0, 9.0) <= 0.0);
    TEST_ASSERT_TRUE(computeShotConductance(std::numeric_limits<double>::quiet_NaN(), 9.0) <= 0.0);

    // 2. Profile-derived conductance targets: SOUP (high G), Classic (low G), Open Adaptive (uninformative).
    const BrewStylePrior soupStyle = BrewStylePrior::soup();
    const ProfileHydraulicTarget tSoup = deriveProfileHydraulicTarget(soupStyle, 18.0);
    TEST_ASSERT_TRUE(tSoup.isInformative);
    TEST_ASSERT_TRUE(tSoup.targetConductance > 1.5);

    const BrewStylePrior classicStyle = BrewStylePrior::classic9Bar();
    const ProfileHydraulicTarget tClassic = deriveProfileHydraulicTarget(classicStyle, 18.0);
    TEST_ASSERT_TRUE(tClassic.isInformative);
    TEST_ASSERT_TRUE(tClassic.targetConductance < 0.70);
    TEST_ASSERT_TRUE(tSoup.targetConductance > tClassic.targetConductance * 2.5);

    const BrewStylePrior openStyle = BrewStylePrior::openAdaptive();
    const ProfileHydraulicTarget tOpen = deriveProfileHydraulicTarget(openStyle, 18.0);
    TEST_ASSERT_FALSE(tOpen.isInformative);

    // 3. Time-Aware Robust Kalman Filter: strict positive monotonicity under channeling inversion + Huber outlier gate.
    PuckHydraulicsKalmanFilter kf(true, GrinderHydraulicsPrior{}, KalmanHydraulicsConfig{}, true, 0.0);
    HydraulicsUpdateDiagnostics d1{}, d2{}, d3{}, d4{};
    TEST_ASSERT_TRUE(kf.update({0.0, 18.0, -0.50, 1700000000.0}, d1));
    TEST_ASSERT_FALSE(d1.isPrepOutlier);
    TEST_ASSERT_FALSE(kf.slopeCalibrated());

    // Second distinct grind (+4 coarser -> higher log_g0): calibrates slope cleanly.
    TEST_ASSERT_TRUE(kf.update({4.0, 18.0, +0.10, 1700000600.0}, d2));
    TEST_ASSERT_TRUE(kf.slopeCalibrated());
    TEST_ASSERT_TRUE(kf.betaG() > 0.10);

    // Single sudden channeling outlier at same grind (+1.2 log_g0 jump) is Huber-flagged & downweighted.
    TEST_ASSERT_TRUE(kf.update({4.0, 18.0, +1.30, 1700001200.0}, d3));
    TEST_ASSERT_TRUE(d3.isPrepOutlier);
    TEST_ASSERT_TRUE(d3.huberWeight < 0.5);

    // Pathological inversion never produces negative grinder slope.
    TEST_ASSERT_TRUE(kf.update({8.0, 18.0, -0.90, 1700001800.0}, d4));
    TEST_ASSERT_TRUE(kf.betaG() >= KALMAN_DEFAULT_BETA_G_MIN);

    // 4. Per-shot physical step caps: +/- 4 steps uncalibrated, +/- 8 steps calibrated on wide +/- 25 step domain.
    std::vector<double> lo = {0.0, 0.0, 0.0};
    std::vector<double> hi = {1.0, 1.0, 1.0};
    const std::vector<double> anchor = {0.5, 0.5, 0.5};
    PerShotStepCapConfig capCfg{};
    applyPerShotStepCap(lo, hi, anchor, /*grindSpanSteps=*/50.0, /*doseSpanG=*/4.0, capCfg,
                        /*grinderSlopeCalibrated=*/false);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.42, lo[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.58, hi[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.25, lo[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.75, hi[1]);

    lo = {0.0, 0.0, 0.0};
    hi = {1.0, 1.0, 1.0};
    applyPerShotStepCap(lo, hi, anchor, 50.0, 4.0, capCfg, /*grinderSlopeCalibrated=*/true);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.34, lo[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.66, hi[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.00, lo[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.00, hi[1]);
}

// ---------------------------------------------------------------------------
// Group B — Level 1 Trust Region Dynamics & Local Preference Override
// ---------------------------------------------------------------------------

static void test_level1_trust_region_6d_dynamics() {
    TrustRegionConfig cfg;
    Level1TrustRegionState st;
    st.center = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    st.length = 0.2;

    const std::vector<double> nextCenter = {0.55, 0.52, 0.48, 0.60, 0.50, 0.45};
    // 3 consecutive improvements -> EXPANDED (length doubles to 0.4).
    for (int i = 0; i < 3; ++i) {
        Level1TrustRegionState next;
        TEST_ASSERT_TRUE(updateLevel1TrustRegion(st, PreferenceLabel::NEW_BETTER, nextCenter, cfg, next));
        st = next;
    }
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrustRegionAction::EXPANDED), static_cast<int>(st.lastAction));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.4, st.length);

    // 2 consecutive non-improvements -> CONTRACTED (length halves to 0.2).
    for (int i = 0; i < 2; ++i) {
        Level1TrustRegionState next;
        TEST_ASSERT_TRUE(updateLevel1TrustRegion(st, PreferenceLabel::ANCHOR_BETTER, nextCenter, cfg, next));
        st = next;
    }
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrustRegionAction::CONTRACTED), static_cast<int>(st.lastAction));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.2, st.length);

    // Anisotropic lengthscale-shaped bounds in [0, 1]^6.
    const std::vector<double> ls = {0.2, 2.0, 1.0, 0.5, 1.0, 4.0};
    std::vector<double> lo, hi;
    TEST_ASSERT_TRUE(computeLevel1TrustRegionBounds(st, ls, cfg, lo, hi));
    TEST_ASSERT_EQUAL_UINT32(6u, static_cast<std::uint32_t>(lo.size()));
    for (std::size_t d = 0; d < 6; ++d) {
        TEST_ASSERT_TRUE(lo[d] >= 0.0 && hi[d] <= 1.0 && lo[d] < hi[d]);
    }
    TEST_ASSERT_TRUE((hi[5] - lo[5]) > (hi[0] - lo[0]));

    // Contraction down to minimumLength triggers CONVERGED and rejects further updates.
    st.length = cfg.minimumLength * 1.5;
    st.failureCount = 1;
    st.successCount = 0;
    Level1TrustRegionState conv;
    TEST_ASSERT_TRUE(updateLevel1TrustRegion(st, PreferenceLabel::TIE, nextCenter, cfg, conv));
    TEST_ASSERT_TRUE(conv.locallyConverged);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(TrustRegionAction::CONVERGED), static_cast<int>(conv.lastAction));
    Level1TrustRegionState rejected;
    TEST_ASSERT_FALSE(updateLevel1TrustRegion(conv, PreferenceLabel::NEW_BETTER, nextCenter, cfg, rejected));
}

static void test_local_preferences_always_override_prior(void) {
    // Classic 9-bar Darcy prior prefers logG0 ~= -0.60 (finer, grind=0.0).
    // If local human taste comparisons strongly prefer the coarser/turbo region (grind=+5.0, logG0=+0.20),
    // Candidate A's Newton-Laplace residual GP MUST produce a positive residual and move toward the user's preferred region!
    const BrewStylePrior classicStyle = BrewStylePrior::classic9Bar();
    const std::array<StackelbergShotPoint, 3> pts = {{
        {0.0, 18.0, 36.0, 1700000000.0, true, -0.55},  // near Classic Darcy prior optimum
        {+3.0, 18.0, 36.0, 1700000600.0, true, -0.10}, // coarser
        {+5.0, 18.0, 36.0, 1700001200.0, true, +0.20}, // coarser still (strong user favorite)
    }};
    const std::array<ComparisonPair, 4> localOverrides = {{
        {1u, 0u, PreferenceLabel::NEW_BETTER},
        {2u, 1u, PreferenceLabel::NEW_BETTER},
        {2u, 0u, PreferenceLabel::NEW_BETTER},
        {2u, 0u, PreferenceLabel::NEW_BETTER},
    }};
    StackelbergStepConfig cfg;
    cfg.grindMin = -12.0;
    cfg.grindMax = 12.0;
    cfg.higherIsCoarser = true;

    StackelbergStepResult res;
    TEST_ASSERT_TRUE(runStackelberg2dBoStep(pts.data(), pts.size(), localOverrides.data(), localOverrides.size(), 2u,
                                            cfg, &classicStyle, nullptr, GrinderHydraulicsPrior{},
                                            KalmanHydraulicsConfig{}, true, 1700001800.0, res));
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_TRUE(res.residualMean > 0.25);
    TEST_ASSERT_TRUE(res.nextGrindStep > 2.5); // stays in user's preferred coarser region rather than collapsing to 0.0!
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 36.0, res.nextTargetYieldG);
}

// ---------------------------------------------------------------------------
// Group C — RFC 8032 Ed25519 Verification & Signing Parity
// ---------------------------------------------------------------------------

static bool hexDecodeBytes(const char *hex, std::uint8_t *out, std::size_t outLen) {
    auto val = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
        if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
        return -1;
    };
    for (std::size_t i = 0; i < outLen; ++i) {
        const int hi = val(hex[2 * i]);
        const int lo = val(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}

static void test_ed25519_rfc8032_verification() {
    std::uint8_t pub1[32], sig1[64], pub2[32], sig2[64], pub3[32], sig3[64];
    TEST_ASSERT_TRUE(hexDecodeBytes("d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a", pub1, 32));
    TEST_ASSERT_TRUE(hexDecodeBytes(
        "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
        "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b",
        sig1, 64));
    TEST_ASSERT_TRUE(ed25519Verify(pub1, nullptr, 0, sig1));

    std::uint8_t badSig1[64];
    std::memcpy(badSig1, sig1, 64);
    badSig1[0] ^= 0x01u;
    TEST_ASSERT_FALSE(ed25519Verify(pub1, nullptr, 0, badSig1));
    std::memcpy(badSig1, sig1, 64);
    badSig1[63] |= 0x20u; // forces S >= L
    TEST_ASSERT_FALSE(ed25519Verify(pub1, nullptr, 0, badSig1));

    TEST_ASSERT_TRUE(hexDecodeBytes("3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c", pub2, 32));
    TEST_ASSERT_TRUE(hexDecodeBytes(
        "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
        "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00",
        sig2, 64));
    const std::uint8_t msg2[1] = {0x72u};
    const std::uint8_t badMsg2[1] = {0x73u};
    TEST_ASSERT_TRUE(ed25519Verify(pub2, msg2, 1, sig2));
    TEST_ASSERT_FALSE(ed25519Verify(pub2, badMsg2, 1, sig2));

    TEST_ASSERT_TRUE(hexDecodeBytes("fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025", pub3, 32));
    TEST_ASSERT_TRUE(hexDecodeBytes(
        "6291d657deec24024827e69c3abe01a30ce548a284743a445e3680d7db5ac3ac"
        "18ff9b538d16f290ae67f760984dc6594a7c15e9716ed28dc027beceea1ec40a",
        sig3, 64));
    const std::uint8_t msg3[2] = {0xafu, 0x82u};
    TEST_ASSERT_TRUE(ed25519Verify(pub3, msg3, 2, sig3));
    TEST_ASSERT_FALSE(ed25519Verify(pub1, msg3, 2, sig3));
}

static bool hexToBytes(const char *hex, std::size_t hexLen, std::uint8_t *out, std::size_t outLen) {
    if (hex == nullptr || out == nullptr || hexLen != outLen * 2u) {
        return false;
    }
    auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    for (std::size_t i = 0; i < outLen; ++i) {
        const int hi = nibble(hex[2u * i]);
        const int lo = nibble(hex[2u * i + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}

static std::string bytesToHexLower(const std::uint8_t *bytes, std::size_t len) {
    static constexpr char HEX[] = "0123456789abcdef";
    std::string out;
    out.reserve(len * 2u);
    for (std::size_t i = 0; i < len; ++i) {
        out.push_back(HEX[(bytes[i] >> 4) & 0x0Fu]);
        out.push_back(HEX[bytes[i] & 0x0Fu]);
    }
    return out;
}

static void test_ed25519_sign_and_derive_rfc8032_and_python_parity() {
    struct RfcVector {
        const char *seedHex;
        const char *pubHex;
        const char *msgHex;
        const char *sigHex;
    };
    static constexpr RfcVector VECTORS[] = {
        {"9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60",
         "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a",
         "",
         "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
         "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b"},
        {"4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb",
         "3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c",
         "72",
         "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
         "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00"},
        {"c5aa8df43f9f837bedb7442f31dcb7b166d38535076f094b85ce3a2e0b4458f7",
         "fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025",
         "af82",
         "6291d657deec24024827e69c3abe01a30ce548a284743a445e3680d7db5ac3ac"
         "18ff9b538d16f290ae67f760984dc6594a7c15e9716ed28dc027beceea1ec40a"},
    };

    for (const auto &v : VECTORS) {
        std::uint8_t seed[ED25519_SEED_BYTES]{};
        std::uint8_t derivedPub[ED25519_PUBLIC_KEY_BYTES]{};
        std::uint8_t sig[ED25519_SIGNATURE_BYTES]{};
        TEST_ASSERT_TRUE(hexToBytes(v.seedHex, std::strlen(v.seedHex), seed, sizeof(seed)));
        TEST_ASSERT_TRUE(ed25519DerivePublicKey(seed, derivedPub));
        TEST_ASSERT_EQUAL_STRING(v.pubHex, bytesToHexLower(derivedPub, sizeof(derivedPub)).c_str());

        const std::size_t msgLen = std::strlen(v.msgHex) / 2u;
        std::vector<std::uint8_t> msg(msgLen);
        if (msgLen > 0) {
            TEST_ASSERT_TRUE(hexToBytes(v.msgHex, std::strlen(v.msgHex), msg.data(), msgLen));
        }
        TEST_ASSERT_TRUE(ed25519Sign(seed, msgLen > 0 ? msg.data() : nullptr, msgLen, sig));
        TEST_ASSERT_EQUAL_STRING(v.sigHex, bytesToHexLower(sig, sizeof(sig)).c_str());
        TEST_ASSERT_TRUE(ed25519Verify(derivedPub, msgLen > 0 ? msg.data() : nullptr, msgLen, sig));

        sig[0] ^= 0x01u;
        TEST_ASSERT_FALSE(ed25519Verify(derivedPub, msgLen > 0 ? msg.data() : nullptr, msgLen, sig));
    }

    std::uint8_t seed1[ED25519_SEED_BYTES]{};
    std::uint8_t pub1[ED25519_PUBLIC_KEY_BYTES]{};
    std::uint8_t ingestSig[ED25519_SIGNATURE_BYTES]{};
    TEST_ASSERT_TRUE(hexToBytes(VECTORS[0].seedHex, 64u, seed1, sizeof(seed1)));
    TEST_ASSERT_TRUE(ed25519DerivePublicKey(seed1, pub1));
    const std::string ingestMsg = "1740001234.{\"event_type\":\"comparison_record\"}";
    TEST_ASSERT_TRUE(ed25519Sign(seed1, reinterpret_cast<const std::uint8_t *>(ingestMsg.data()), ingestMsg.size(),
                                 ingestSig));
    TEST_ASSERT_EQUAL_STRING(
        "bcfe263ec519f7713c436459dfdaed1027eef08d716b058bd0da01c965986517"
        "9bbf98b8cc4613dfac631321ba24acfa1ed73eb41dd1a879b1953ad35d0e0f00",
        bytesToHexLower(ingestSig, sizeof(ingestSig)).c_str());
    TEST_ASSERT_TRUE(
        ed25519Verify(pub1, reinterpret_cast<const std::uint8_t *>(ingestMsg.data()), ingestMsg.size(), ingestSig));

    TEST_ASSERT_FALSE(ed25519DerivePublicKey(nullptr, pub1));
    TEST_ASSERT_FALSE(ed25519DerivePublicKey(seed1, nullptr));
    TEST_ASSERT_FALSE(ed25519Sign(nullptr, reinterpret_cast<const std::uint8_t *>(ingestMsg.data()), ingestMsg.size(),
                                  ingestSig));
    TEST_ASSERT_FALSE(ed25519Sign(seed1, nullptr, 5u, ingestSig));
}

// ---------------------------------------------------------------------------
// Group D — Shared Helpers, 2D Stackelberg Pipeline, Shot-1 Exploration & Grinder Slopes
// ---------------------------------------------------------------------------

static void test_shared_cpbo_helpers_and_basket_domain(void) {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.8f, selectBeverageFlowGS(1.8f, 0.2f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.9f, selectBeverageFlowGS(0.02f, 0.9f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, selectBeverageFlowGS(std::numeric_limits<float>::quiet_NaN(),
                                                              std::numeric_limits<float>::quiet_NaN()));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -3.5f, canonicalFinerGrindSteps(3.5f, true));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, +3.5f, canonicalFinerGrindSteps(3.5f, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, canonicalFinerGrindSteps(std::numeric_limits<float>::quiet_NaN(), true));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 18.2, quantizeStep(18.17, 14.0, 22.0, 0.1));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 22.0, quantizeStep(99.0, 14.0, 22.0, 0.1));
    TEST_ASSERT_EQUAL_STRING("", makeDeterministicRunId("").c_str());
    TEST_ASSERT_TRUE(makeDeterministicRunId("bean|grinder|prof").rfind("obrun_", 0) == 0);

    const CpboRecipeDomain d18 = CpboRecipeDomain::forBasket(18.0);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 25.0, d18.grindRadiusSteps);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 16.0, d18.doseMinG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 20.0, d18.doseMaxG);
    const CpboRecipeDomain dBad = CpboRecipeDomain::forBasket(std::numeric_limits<double>::quiet_NaN());
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 16.0, dBad.doseMinG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 20.0, dBad.doseMaxG);
}

static void test_onboard_cpbo_pipeline_end_to_end_modes_bounds_and_cancellation(void) {
    const CpboRecipeDomain domain = CpboRecipeDomain::forBasket(18.0, 2.0, 25.0);

    // 1. Invalid inputs rejected cleanly.
    CpboStepInput badIn;
    CpboStepResult out;
    TEST_ASSERT_FALSE(runOnBoardCpboStep(badIn, out));

    // 2. Even when legacy StaticProfile3D enum is passed, outer BO strictly enforces 2D [grind, dose]
    //    (locking yield == anchor.targetYieldG), per-shot step cap, and quantization.
    std::vector<CpboObservedPoint> pts3(3);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, 0.0, false, 18.0, 36.0,
                                            35.8, pts3[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, +2.0, false, 18.5, 38.0,
                                            38.1, pts3[1]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, -2.0, false, 17.5, 34.0,
                                            34.0, pts3[2]));
    const std::array<ComparisonPair, 2> comps = {{{1u, 0u, PreferenceLabel::NEW_BETTER},
                                                  {2u, 1u, PreferenceLabel::ANCHOR_BETTER}}};

    CpboStepInput inStatic;
    inStatic.mode = OnBoardOpt::ControlMode::StaticProfile3D;
    inStatic.domain = domain;
    inStatic.higherIsCoarser = false;
    inStatic.points = pts3.data();
    inStatic.pointCount = pts3.size();
    inStatic.comparisons = comps.data();
    inStatic.comparisonCount = comps.size();
    inStatic.anchorIndex = 1u;
    inStatic.trustRegion.center = {pts3[1].normX[0], pts3[1].normX[1], pts3[1].normX[2]};
    inStatic.trustRegion.length = 0.45;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(inStatic, out));
    TEST_ASSERT_TRUE(out.valid && !out.cancelled);
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps && out.nextGrindRel <= domain.grindRadiusSteps);
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG && out.nextDoseG <= domain.doseMaxG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 38.0, out.nextYieldG); // 3D yield search removed -> strictly locked to anchor!
    TEST_ASSERT_TRUE(std::fabs(out.nextGrindDeltaFromAnchor) <= 8.0 + 1e-6);
    TEST_ASSERT_TRUE(out.confidence >= 0.0 && out.confidence <= 1.0);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextGrindRel * 2.0) / 2.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextDoseG * 10.0) / 10.0, out.nextDoseG);

    // 3. NeubayRL2D with SOUP Darcy fallback strictly locks yield == anchor.targetYieldG and pushes coarser.
    const BrewStylePrior soupStyle = BrewStylePrior::soup();

    std::vector<CpboObservedPoint> pts2(2);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, 0.0, true, 18.0, 54.0, 53.5,
                                            pts2[0]));
    pts2[0].hasObservedConductance = true;
    pts2[0].observedConductance = 0.55;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, +4.0, true, 18.0, 54.0, 54.0,
                                            pts2[1]));
    pts2[1].hasObservedConductance = true;
    pts2[1].observedConductance = 0.90;

    const std::array<ComparisonPair, 1> comps2 = {{{1u, 0u, PreferenceLabel::NEW_BETTER}}};
    CpboStepInput in2d = inStatic;
    in2d.mode = OnBoardOpt::ControlMode::NeubayRL2D;
    in2d.higherIsCoarser = true;
    in2d.points = pts2.data();
    in2d.pointCount = pts2.size();
    in2d.comparisons = comps2.data();
    in2d.comparisonCount = comps2.size();
    in2d.anchorIndex = 1u;
    in2d.trustRegion.center = {pts2[1].normX[0], pts2[1].normX[1], pts2[1].normX[2]};
    in2d.trustRegion.length = 0.60;
    in2d.stylePrior = &soupStyle;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(in2d, out));
    TEST_ASSERT_TRUE(out.valid && out.usedHydraulicPrior);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 54.0, out.nextYieldG);
    TEST_ASSERT_TRUE(out.nextGrindRel > 4.0);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromAnchor <= 8.0 + 1e-6);

    // 4. Cooperative cancellation aborts immediately without emitting a recommendation.
    auto abortNow = [](void *) -> bool { return false; };
    TEST_ASSERT_FALSE(runOnBoardCpboStep(inStatic, out, abortNow, nullptr));
    TEST_ASSERT_TRUE(out.cancelled && !out.valid);
}

static void test_propose_initial_cpbo_exploration_modes_hydraulic_prior_and_bounds(void) {
    const CpboRecipeDomain domain = CpboRecipeDomain::forBasket(18.0, 2.0, 25.0);

    CpboObservedPoint shot1;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, 0.0, false, 18.0, 36.0, 36.2,
                                            shot1));

    // 1. Open Adaptive / no hydraulic telemetry -> deterministic +1.0 step finer 2D probe.
    InitialCpboExplorationInput in;
    in.mode = OnBoardOpt::ControlMode::NeubayRL2D;
    in.domain = domain;
    in.baselinePoint = shot1;
    in.higherIsCoarser = false;
    InitialCpboExplorationResult out;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(out.usedHydraulicPrior);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 18.0, out.nextDoseG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 36.0, out.nextYieldG);

    // 2. Higher-is-coarser without prior -> deterministic -1.0 step probe.
    in.higherIsCoarser = true;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindDeltaFromBaseline);

    // 3. Domain-edge boundary: baseline already at +25.0 -> steps back inside domain (+24.0).
    CpboObservedPoint edgeShot;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, 25.0, false, 18.0, 36.0,
                                            36.0, edgeShot));
    in.mode = OnBoardOpt::ControlMode::StaticProfile3D;
    in.higherIsCoarser = false;
    in.baselinePoint = edgeShot;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 24.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 36.0, out.nextYieldG);

    // 4. Shot-1 SOUP on choked shot (G = 0.55) moves COARSER up to +/-4.0 cap!
    const BrewStylePrior soupStyle = BrewStylePrior::soup();
    CpboObservedPoint chokedSoup;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, 0.0, true, 18.0, 54.0, 53.0,
                                            chokedSoup));
    chokedSoup.hasObservedConductance = true;
    chokedSoup.observedConductance = 0.55;

    in.mode = OnBoardOpt::ControlMode::NeubayRL2D;
    in.baselinePoint = chokedSoup;
    in.higherIsCoarser = true;
    in.stylePrior = &soupStyle;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedHydraulicPrior);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline > 1.5);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline <= 4.0 + 1e-9);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 54.0, out.nextYieldG);

    // Same SOUP scenario on higher_is_finer grinder -> moves NEGATIVE (coarser)!
    in.higherIsCoarser = false;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedHydraulicPrior);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline < -1.5);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline >= -4.0 - 1e-9);

    // 5. Classic 9-bar style on gushing shot (G = 2.3) moves FINER!
    const BrewStylePrior classicStyle = BrewStylePrior::classic9Bar();
    CpboObservedPoint gushingClassic;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, 0.0, true, 18.0, 36.0, 36.0,
                                            gushingClassic));
    gushingClassic.hasObservedConductance = true;
    gushingClassic.observedConductance = 2.3;
    in.baselinePoint = gushingClassic;
    in.higherIsCoarser = true;
    in.stylePrior = &classicStyle;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedHydraulicPrior);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline < -1.5);
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline >= -4.0 - 1e-9);

    // 6. Zero-trust rejection of invalid inputs & out-of-envelope baseline jumps.
    InitialCpboExplorationInput bad = in;
    bad.domain.doseMaxG = bad.domain.doseMinG;
    TEST_ASSERT_FALSE(proposeInitialCpboExploration(bad, out));
    TEST_ASSERT_FALSE(out.valid);

    bad = in;
    bad.baselinePoint.grindSteps = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_FALSE(proposeInitialCpboExploration(bad, out));

    bad = in;
    bad.baselinePoint.doseG = 0.0;
    TEST_ASSERT_FALSE(proposeInitialCpboExploration(bad, out));

    bad = in;
    bad.baselinePoint.grindSteps = 75.0;
    TEST_ASSERT_FALSE(proposeInitialCpboExploration(bad, out));
}

static void test_cpbo_identical_points_tie_2d_lock() {
    CpboRecipeDomain domain;
    domain.grindRadiusSteps = 10.0;
    domain.doseMinG = 14.0;
    domain.doseMaxG = 24.0;
    domain.targetOutputMinG = 20.0;
    domain.targetOutputMaxG = 70.0;
    domain.grindResolutionSteps = 0.5;
    domain.doseResolutionG = 0.5;
    domain.yieldResolutionG = 1.0;

    CpboObservedPoint pts[2];
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, -1.0, false, 20.8, 48.4,
                                            47.5, pts[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::StaticProfile3D, domain, -1.0, false, 20.8, 48.4,
                                            47.5, pts[1]));
    ComparisonPair cmp{1u, 0u, PreferenceLabel::TIE};
    Level1TrustRegionState tr;
    tr.center.assign(pts[0].normX.begin(), pts[0].normX.begin() + 3);
    tr.length = 0.20;
    Level1TrustRegionState nextTr;
    std::vector<double> newCenter(pts[1].normX.begin(), pts[1].normX.begin() + 3);
    TEST_ASSERT_TRUE(updateLevel1TrustRegion(tr, PreferenceLabel::TIE, newCenter, TrustRegionConfig{}, nextTr));

    CpboStepInput in;
    in.mode = OnBoardOpt::ControlMode::StaticProfile3D;
    in.domain = domain;
    in.higherIsCoarser = false;
    in.points = pts;
    in.pointCount = 2;
    in.comparisons = &cmp;
    in.comparisonCount = 1;
    in.anchorIndex = 0;
    in.trustRegion = nextTr;

    CpboStepResult out;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(in, out));
    TEST_ASSERT_TRUE(out.valid && !out.cancelled);
    TEST_ASSERT_TRUE(std::isfinite(out.nextGrindRel) && std::isfinite(out.nextDoseG) && std::isfinite(out.nextYieldG));
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps - 1e-9 &&
                     out.nextGrindRel <= domain.grindRadiusSteps + 1e-9);
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG - 1e-9 && out.nextDoseG <= domain.doseMaxG + 1e-9);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 48.4, out.nextYieldG); // strictly 2D [grind, dose] yield lock!
    TEST_ASSERT_TRUE(out.confidence >= 0.0 && out.confidence <= 1.0);
    const bool moved = (std::fabs(out.nextGrindDeltaFromAnchor) > 1e-6) ||
                       (std::fabs(out.nextDoseG - pts[0].doseG) > 1e-6);
    TEST_ASSERT_TRUE(moved);
}

static void test_widened_grinder_slopes_and_blank_microns_prior(void) {
    // 1. priorSlopeFromMicrons maps thread pitch across 2 orders of magnitude.
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.014, priorSlopeFromMicrons(1.0));   // Zerno Z1 / Ditting 1 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.147, priorSlopeFromMicrons(10.5));  // Niche Zero 10.5 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.700, priorSlopeFromMicrons(50.0));  // Weber EG-1 50 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.400, priorSlopeFromMicrons(100.0)); // Lagom P64 / Varia VS3 100 um dial

    // 2. Blank (0), negative, NaN, and Inf safely fall back to DEFAULT_MONOTONIC_GRINDER_SLOPE.
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE, priorSlopeFromMicrons(0.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE, priorSlopeFromMicrons(-10.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE,
                              priorSlopeFromMicrons(std::numeric_limits<double>::quiet_NaN()));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE,
                              priorSlopeFromMicrons(std::numeric_limits<double>::infinity()));

    // 3. Kalman bounds [0.003, 4.00] accurately fit both coarse 100 um dials (~2.2) and fine 1 um dials (~0.014).
    const GrinderHydraulicsPrior coarsePrior = GrinderHydraulicsPrior::fromMicronsPerStep(100.0);
    PuckHydraulicsKalmanFilter kfCoarse(true, coarsePrior, KalmanHydraulicsConfig{}, true, 0.0);
    HydraulicsUpdateDiagnostics d{};
    TEST_ASSERT_TRUE(kfCoarse.update({0.0, 18.0, std::log(0.25), 1700000000.0}, d));
    TEST_ASSERT_TRUE(kfCoarse.update({0.5, 18.0, std::log(0.25) + 0.5 * 2.2, 1700000600.0}, d));
    TEST_ASSERT_TRUE(kfCoarse.update({1.0, 18.0, std::log(0.25) + 1.0 * 2.2, 1700001200.0}, d));
    TEST_ASSERT_GREATER_THAN_DOUBLE(1.8, kfCoarse.betaG());
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(KALMAN_DEFAULT_BETA_G_MAX, kfCoarse.betaG());

    const GrinderHydraulicsPrior finePrior = GrinderHydraulicsPrior::fromMicronsPerStep(1.0);
    PuckHydraulicsKalmanFilter kfFine(true, finePrior, KalmanHydraulicsConfig{}, true, 0.0);
    TEST_ASSERT_TRUE(kfFine.update({0.0, 18.0, std::log(0.30), 1700000000.0}, d));
    TEST_ASSERT_TRUE(kfFine.update({20.0, 18.0, std::log(0.30) + 20.0 * 0.014, 1700000600.0}, d));
    TEST_ASSERT_TRUE(kfFine.update({40.0, 18.0, std::log(0.30) + 40.0 * 0.014, 1700001200.0}, d));
    TEST_ASSERT_DOUBLE_WITHIN(0.005, 0.014, kfFine.betaG());
    TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(KALMAN_DEFAULT_BETA_G_MIN, kfFine.betaG());
}

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    // Group A — HydraulicControlEnvelope, Darcy Targets, Kalman Hydraulics & Per-Shot Step Caps
    RUN_TEST(test_control_envelope_corridor_slew_and_invalid_inputs);
    RUN_TEST(test_kalman_hydraulics_darcy_channeling_and_step_cap);
    // Group B — Level 1 Trust Region Dynamics & Local Preference Override
    RUN_TEST(test_level1_trust_region_6d_dynamics);
    RUN_TEST(test_local_preferences_always_override_prior);
    // Group C — RFC 8032 Ed25519 Verification & Signing Parity
    RUN_TEST(test_ed25519_rfc8032_verification);
    RUN_TEST(test_ed25519_sign_and_derive_rfc8032_and_python_parity);
    // Group D — Shared Helpers, 2D Stackelberg Pipeline, Shot-1 Exploration & Grinder Slopes
    RUN_TEST(test_shared_cpbo_helpers_and_basket_domain);
    RUN_TEST(test_onboard_cpbo_pipeline_end_to_end_modes_bounds_and_cancellation);
    RUN_TEST(test_propose_initial_cpbo_exploration_modes_hydraulic_prior_and_bounds);
    RUN_TEST(test_cpbo_identical_points_tie_2d_lock);
    RUN_TEST(test_widened_grinder_slopes_and_blank_microns_prior);
    return UNITY_END();
}
