// Unit & golden-parity tests for portable C++17 lib/EspressoRLCore.
// Host-side, zero ESP32/Arduino/WiFi runtime — pio test -e native -f test_espressorl_core.
//
// Groups:
//   A — HydraulicWorldModel (float32 Givens QR, VFE Nyström, Matérn-3/2 KF, compliance ODE)
//   B — Level 1 SplineTrajectoryBasis, HydraulicControlEnvelope, and CEM GP-MPC closed-loop rescue
//   C — EmbeddedCpbo (Gauss-Hermite VI, Envelope-Theorem grads, Golden Fixture v1 parity, MES, Trust Region)

#include <unity.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

// Direct-include EspressoRLCore pure-STL TUs (standard PlatformIO native Unity pattern).
#include "CemGpMpc.cpp"
#include "CommunityUploadCrypto.cpp"
#include "Ed25519Verify.cpp"
#include "EmbeddedCpbo.cpp"
#include "HydraulicWorldModel.cpp"
#include "OnBoardCpboPipeline.cpp"
#include "OnBoardOptimizationMode.h"
#include "OnBoardStateCodec.h"
#include "TrajectoryPrior.cpp"

using namespace EspressoRL;

namespace {

double pearsonCorr(const std::vector<double> &a, const std::vector<double> &b) {
    const std::size_t n = std::min(a.size(), b.size());
    if (n < 2) {
        return 0.0;
    }
    double ma = 0.0, mb = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        ma += a[i];
        mb += b[i];
    }
    ma /= static_cast<double>(n);
    mb /= static_cast<double>(n);
    double num = 0.0, da2 = 0.0, db2 = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double da = a[i] - ma;
        const double db = b[i] - mb;
        num += da * db;
        da2 += da * da;
        db2 += db * db;
    }
    if (da2 <= 1e-18 || db2 <= 1e-18) {
        return 0.0;
    }
    return num / std::sqrt(da2 * db2);
}

// Embedded numeric arrays from espressorl/tests/fixtures/cpbo_embedded_golden_v1.json
constexpr std::size_t kGoldenN = 11;
constexpr std::size_t kGoldenQ = 16;
constexpr std::size_t kGoldenRawDim = 3;
constexpr std::size_t kGoldenPhysDim = 9;
constexpr std::size_t kGoldenStride = kGoldenRawDim + kGoldenPhysDim;
constexpr std::size_t kGoldenC = 9;

constexpr double kGoldenTrainInputs[kGoldenN * kGoldenStride] = {
    0.5, 0.5, 0.5454545454545454, 0.0, 0.09090909090909091, 0.07174538479980835, 0.0, 0.0, 0.0, -0.007752830297166914,
    0.007752830461385854, -0.014003560709291275,
    0.18499999999999994, 0.8250000000000002, 0.6363636363636364, 0.5473684210526318, 0.2727272727272727,
    0.07511371272468208, -0.6300000000000001, 0.6300000012692106, 0.534751277226781, -0.5883869166797839,
    0.5883869437991015, -0.5240710694185344,
    0.44500000000000006, 0.9000000000000004, 0.9121212121212121, 0.6736842105263164, 0.8242424242424243,
    0.4481872186259625, -0.10999999999999988, 0.11000000008605856, 0.6535156219997044, -0.08816936901021269,
    0.08816937138492753, -0.018314876850460484,
    0.855, 0.9000000000000004, 0.7242424242424242, 0.6736842105263164, 0.4484848484848484, 0.17360611630570877, 0.71,
    -0.7099999978095022, 0.6535156219997044, 0.693625964426808, -0.6936258964721165, 0.6603501514373051,
    0.725, 0.9000000000000004, 0.15757575757575767, 0.6736842105263164, -0.6848484848484847, -0.6545659181118301,
    0.44999999999999996, -0.4499999993308899, 0.6535156219997044, 0.4457396527054987, -0.44573963798047145,
    0.30210027808469664,
    0.725, 0.9000000000000004, 1.0, 0.6736842105263164, 1.0, 0.5766203148725325, 0.44999999999999996,
    -0.4499999993308899, 0.6535156219997044, 0.4457396527054987, -0.44573963798047145, 0.48221787293041246,
    0.8049999999999999, 0.9000000000000004, 0.4696969696969697, 0.6736842105263164, -0.06060606060606061,
    -0.19840699006366694, 0.6099999999999999, -0.6099999985253783, 0.6535156219997044, 0.5982850780360003,
    -0.5982850371129278, 0.5213332867278021,
    0.8049999999999999, 0.9749999999999996, 0.8606060606060606, 0.7999999999999994, 0.7212121212121211,
    0.33928905718874314, 0.6099999999999999, -0.6099999985253783, 0.7706417855716182, 0.6026686372039923,
    -0.6026685952478678, 0.6020385416168017,
    0.845, 1.0, 0.4272727272727273, 0.8421052631578947, -0.14545454545454536, -0.29350384690830605, 0.69,
    -0.6899999979673777, 0.8093275574011723, 0.6803891988276538, -0.6803891352462064, 0.5864062577014829,
    0.85, 1.0, 0.49696969696969695, 0.8421052631578947, -0.0060606060606061465, -0.19349512870251287, 0.7,
    -0.6999999978894001, 0.8093275574011723, 0.6899232873183317, -0.6899232206090868, 0.6108466506471968,
    0.78, 0.9749999999999996, 0.6909090909090908, 0.7999999999999994, 0.38181818181818167, 0.09467769957600294, 0.56,
    -0.5599999988187098, 0.7706417855716182, 0.5549981925904947, -0.5549981609315081, 0.5277881961722465,
};

constexpr double kGoldenQueryInputs[kGoldenQ * kGoldenStride] = {
    0.8049999999999999, 0.9749999999999996, 0.8606060606060606, 0.7999999999999994, 0.7212121212121211,
    0.33928905718874314, 0.6099999999999999, -0.6099999985253783, 0.7706417855716182, 0.6026686372039923,
    -0.6026685952478678, 0.6020385416168017,
    0.74, 0.9500000000000002, 0.5696969696969696, 0.7578947368421055, 0.1393939393939392, -0.070867765413878, 0.48,
    -0.47999999920820746, 0.7317789615380779, 0.4772710011323203, -0.4772709823535428, 0.4327752888145058,
    0.1050000000000001, 0.07500000000000018, 0.11818181818181814, -0.7157894736842102, -0.7636363636363637,
    -0.46536487299110546, -0.7899999999999998, 0.7900000018076342, -0.7543113375446994, -0.7891767632735913,
    0.7891768027614587, -0.8343828212783949,
    0.35, 0.5999999999999996, 0.9878787878787879, 0.16842105263157836, 0.9757575757575758, 0.7141713794124701,
    -0.30000000000000004, 0.30000000039145547, 0.16815425186079067, -0.28748219306249423, 0.28748220364461585,
    -0.18741458966114785,
    1.0, 0.47499999999999964, 0.4484848484848484, -0.04210526315789533, -0.10303030303030321, -0.07126467870399691, 1.0,
    -0.9999999945112588, -0.042564060195240956, 0.944063050165746, -0.9440628443967162, 0.8314039594843443,
    0.835, 0.6500000000000004, 0.24848484848484856, 0.25263157894736904, -0.5030303030303028, -0.4460287514577069,
    0.6699999999999999, -0.6699999981176823, 0.250998930722092, 0.6404250365989667, -0.6404249849547775,
    0.5051671930924194,
    0.44000000000000006, 0.27500000000000036, 0.6909090909090908, -0.37894736842105203, 0.38181818181818167,
    0.4135689458878993, -0.11999999999999988, 0.12000000009748024, -0.3909826668761837, -0.1367948105775775,
    0.13679481464388654, -0.1021819292557319,
    0.19499999999999995, 0.7999999999999998, 0.32727272727272716, 0.5052631578947365, -0.3454545454545456,
    -0.3749711620669219, -0.6100000000000001, 0.6100000012063008, 0.4947911459320254, -0.5708142829714319,
    0.5708143090444829, -0.5772046768284491,
    0.58, 0.17499999999999982, 0.8606060606060606, -0.5473684210526318, 0.7212121212121211, 0.7533904845912122,
    0.15999999999999992, -0.15999999997577538, -0.5707039199468525, 0.12343346392126439, -0.12343346528749405,
    0.16563079307098175,
    0.52, 0.5, 0.2666666666666666, 0.0, -0.46666666666666684, -0.368292975305682, 0.040000000000000036,
    -0.040000000011798265, 0.0, 0.030383529013925884, -0.03038352959337011, -0.04546580657503348,
    0.135, 0.375, 0.7969696969696969, -0.21052631578947367, 0.5939393939393938, 0.5341045312874612, -0.73,
    0.7300000015988338, -0.2149864761212743, -0.7117874722607875, 0.7117875069040606, -0.6061331714768696,
    0.38, 0.9249999999999998, 0.16060606060606053, 0.7157894736842102, -0.6787878787878789, -0.656729259634496, -0.24,
    0.24000000027603727, 0.6927374572257371, -0.21064462307928025, 0.21064463012812631, -0.29472810659088683,
    0.775, 0.04999999999999982, 0.6545454545454545, -0.7578947368421055, 0.3090909090909092, 0.4738349040075248, 0.55,
    -0.5499999988726094, -0.8008402880956375, 0.48664987760087836, -0.48664985749517164, 0.4584889748132205,
    0.9349999999999999, 0.8250000000000002, 0.9151515151515153, 0.5473684210526318, 0.8303030303030304,
    0.48829527150917995, 0.8699999999999999, -0.8699999962447689, 0.534751277226781, 0.8417265021621049,
    -0.8417263675917804, 0.8289860838849844,
    0.2849999999999999, 0.20000000000000018, 0.3939393939393939, -0.5052631578947365, -0.21212121212121213,
    -0.04528609395165184, -0.43000000000000016, 0.43000000069273486, -0.5254157473733351, -0.4373828860050919,
    0.4373829044069355, -0.43932593411633847,
    0.04499999999999993, 0.75, 0.5242424242424242, 0.42105263157894735, 0.04848484848484831, -0.06263485974586407,
    -0.9100000000000001, 0.9100000022468118, 0.4143022757220028, -0.8598493565694393, 0.8598494005450174,
    -0.7944887647986544,
};

constexpr ComparisonPair kGoldenComparisons[kGoldenC] = {
    {1, 0, PreferenceLabel::ANCHOR_BETTER}, {2, 0, PreferenceLabel::NEW_BETTER},
    {3, 2, PreferenceLabel::NEW_BETTER},    {4, 3, PreferenceLabel::ANCHOR_BETTER},
    {5, 3, PreferenceLabel::ANCHOR_BETTER}, {6, 3, PreferenceLabel::NEW_BETTER},
    {7, 6, PreferenceLabel::NEW_BETTER},    {8, 7, PreferenceLabel::ANCHOR_BETTER},
    {9, 7, PreferenceLabel::ANCHOR_BETTER},
};

constexpr double kGoldenElbo = -5.77919201746338;
constexpr double kGoldenPosteriorMean[kGoldenQ] = {
    0.353608425120597,   0.19560476034472454, -0.4366672716596069, -0.024787457793593367,
    0.33049965547002186, 0.14445562848580065, -0.037229700625672615, -0.34202432810673344,
    0.15309393306160707, -0.10834214208862211, -0.25779926573557865, -0.2536141555405144,
    0.2544086161137465,  0.4583481651165542,  -0.2622840712095481, -0.382022977720638,
};
constexpr double kGoldenPosteriorVar[kGoldenQ] = {
    0.9456102963272661, 0.959268762230045,  0.9210792708888194, 0.9478121021327738,
    0.901576739798615,  0.9243478904101962, 0.9715078806700782, 0.9389735632358609,
    0.9691943821368697, 0.9619139139129899, 0.9214268279740219, 0.952485484902876,
    0.9538656315344299, 0.917147629485804,  0.9535681547724429, 0.9115016227438537,
};
constexpr double kGoldenMesAcq[kGoldenQ - 1] = {
    -0.029845142975076788, -0.09629784302080568,  -0.08259967362224974,  0.014342540549339922,
    -0.026797714038835796, -0.09381264065672112,  -0.10385211931192545,  -0.04718464500657171,
    -0.09720734882720072,  -0.10009970376451488,  -0.102280902619793,    -0.013655347816636576,
    -0.026160166628121373, -0.10528894384872084,  -0.09818451076862572,
};

struct CancelAfterCalls {
    int maxCalls = 0;
    int count = 0;
};

bool cancelCallback(void *ctx) {
    auto *st = static_cast<CancelAfterCalls *>(ctx);
    st->count += 1;
    return st->count <= st->maxCalls;
}

} // namespace

// ---------------------------------------------------------------------------
// Group A — HydraulicWorldModel Tests
// ---------------------------------------------------------------------------

static void test_givens_qr_stability_and_forgetting() {
    SquareRootBayesianLinearF32 qr(4, 0.95f);
    const std::array<float, 4> trueW{0.4f, -0.25f, 0.15f, -0.1f};
    std::uint32_t rng = 42u;
    auto nextF = [&]() -> float {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<float>((rng >> 8) & 0xffffu) / 32768.0f - 1.0f;
    };

    for (int shot = 0; shot < 6; ++shot) {
        if (shot > 0) {
            qr.applyShotForgetting(0.95f);
        }
        for (int i = 0; i < 100; ++i) {
            std::array<float, 4> phi{nextF(), nextF(), nextF(), nextF()};
            float y = 0.0f;
            for (std::size_t d = 0; d < 4; ++d) {
                y += phi[d] * trueW[d];
            }
            qr.updateRow(phi.data(), y, 4.0f);
        }
        qr.solveWeights();
    }

    const std::array<float, 4> probe{0.5f, -0.5f, 0.25f, 0.75f};
    float mean = 0.0f, var = 0.0f;
    qr.predict(probe.data(), mean, var);
    const float expected = 0.5f * 0.4f + (-0.5f) * (-0.25f) + 0.25f * 0.15f + 0.75f * (-0.1f);
    TEST_ASSERT_TRUE(std::isfinite(mean));
    TEST_ASSERT_TRUE(std::isfinite(var) && var > 0.0f && var < 0.05f);
    TEST_ASSERT_FLOAT_WITHIN(0.03f, expected, mean);
}

static void test_vfe_nystrom_ood_variance_and_duplicate_anchors() {
    ResidualGPConfig cfg;
    cfg.basisSize = 32;
    FixedBasisVfeNystromGP gp(cfg);

    // Feed heavily duplicated points near V=20, P=6 with positive residual +0.35.
    std::vector<FeatureVec4> zRows;
    std::vector<float> yVals;
    for (int i = 0; i < 80; ++i) {
        zRows.push_back(buildHydraulicFeature(20.0f + 0.05f * static_cast<float>(i % 4), 6.0f, 0.0f, 18.0f));
        yVals.push_back(0.35f);
    }
    gp.refreshFromHistory(zRows.data(), yVals.data(), zRows.size(), 0.25f);

    TEST_ASSERT_EQUAL_UINT32(0u, gp.choleskyFallbackCount());
    // Pivoted Cholesky prunes collinear scaffold/duplicate points for high conditioning.
    TEST_ASSERT_TRUE(gp.basisSize() >= 4 && gp.basisSize() <= 32);

    float inMean = 0.0f, inVar = 0.0f;
    gp.predict(buildHydraulicFeature(20.0f, 6.0f, 0.0f, 18.0f), inMean, inVar);
    TEST_ASSERT_TRUE(std::isfinite(inMean) && std::isfinite(inVar));
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.35f, inMean);
    TEST_ASSERT_TRUE(inVar < 0.08f);

    // Far out-of-distribution grind/dose must restore near-prior variance (VFE guarantee).
    float oodMean = 0.0f, oodVar = 0.0f;
    gp.predict(buildHydraulicFeature(30.0f, 6.0f, 25.0f, 24.0f), oodMean, oodVar);
    TEST_ASSERT_TRUE(std::isfinite(oodMean) && std::isfinite(oodVar));
    TEST_ASSERT_TRUE(oodVar > 0.85f * cfg.signalVariance);
    TEST_ASSERT_TRUE(oodVar > inVar);
}

static void test_matern32_kf_psd_and_channeling_ramp() {
    Matern32FilterConfig cfg;
    Matern32StateSpaceFilter kf(cfg);

    float peakRate = 0.0f;
    for (int step = 0; step < 20; ++step) {
        kf.predict(0.25f);
        const float y = 0.04f * static_cast<float>(step);
        kf.update(y, 1e-4f); // tiny noise stress-tests Joseph PSD preservation
        TEST_ASSERT_TRUE(std::isfinite(kf.offset()) && std::isfinite(kf.rate()));
        TEST_ASSERT_TRUE(kf.cov00() > 0.0f && kf.cov11() > 0.0f);
        TEST_ASSERT_TRUE(kf.cov00() * kf.cov11() >= kf.cov01() * kf.cov01());
        peakRate = std::max(peakRate, kf.rate());
    }
    TEST_ASSERT_TRUE(kf.offset() > 0.50f);
    TEST_ASSERT_TRUE(peakRate > 0.05f);
    TEST_ASSERT_TRUE(kf.rate() > 0.0f);

    // NaN observation must be ignored cleanly.
    const float prevOffset = kf.offset();
    kf.update(std::numeric_limits<float>::quiet_NaN());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, prevOffset, kf.offset());
}

static void test_unified_ode_pressure_and_flow_modes() {
    CombinedHydraulicPredictor pred;
    HydraulicState st;
    st.elapsedS = 8.0f;
    st.pressureBar = 6.0f;
    st.pumpFlowMlS = 2.0f;
    st.beverageFlowGS = 1.6f;
    st.waterPumpedMl = 18.0f;
    st.weightG = 4.0f;

    std::array<PumpMode, 16> pModes{};
    pModes.fill(PumpMode::PRESSURE);
    std::array<float, 16> pTargets{};
    std::array<float, 16> qTargets{};
    for (std::size_t i = 0; i < 16; ++i) {
        pTargets[i] = 8.0f - 0.12f * static_cast<float>(i);
        qTargets[i] = 1.8f;
    }

    RolloutOutput pOut{};
    pred.rollout(st, pModes.data(), pTargets.data(), qTargets.data(), 16, 0.0f, 18.0f, true, pOut);
    TEST_ASSERT_EQUAL_UINT32(16u, static_cast<std::uint32_t>(pOut.steps));
    for (std::size_t i = 0; i < 16; ++i) {
        TEST_ASSERT_TRUE(std::isfinite(pOut.pressureBar[i]) && pOut.pressureBar[i] > 0.0f);
        TEST_ASSERT_TRUE(std::isfinite(pOut.beverageFlowGS[i]) && pOut.beverageFlowGS[i] > 0.0f);
        TEST_ASSERT_TRUE(pOut.pressureStdBar[i] > 0.0f && pOut.beverageFlowStdGS[i] > 0.0f);
        if (i > 0) {
            TEST_ASSERT_TRUE(pOut.weightG[i] >= pOut.weightG[i - 1]);
        }
    }

    std::array<PumpMode, 16> qModes{};
    qModes.fill(PumpMode::FLOW);
    RolloutOutput qOut{};
    pred.rollout(st, qModes.data(), pTargets.data(), qTargets.data(), 16, 0.0f, 18.0f, true, qOut);
    TEST_ASSERT_EQUAL_UINT32(16u, static_cast<std::uint32_t>(qOut.steps));
    TEST_ASSERT_TRUE(qOut.weightG[15] > st.weightG + 2.0f);
    TEST_ASSERT_TRUE(qOut.pressureStdBar[15] > 0.0f);
}

static void test_unified_ode_secondary_flow_and_pressure_caps() {
    CombinedHydraulicPredictor pred;
    HydraulicState st;
    st.elapsedS = 10.0f;
    st.pressureBar = 4.0f;
    st.pumpFlowMlS = 2.0f;
    st.beverageFlowGS = 1.6f;
    st.waterPumpedMl = 20.0f;
    st.weightG = 5.0f;

    // 1. Pressure mode + secondary flow cap (e.g., Dark & Steady Phase 4: pressure=9, flow=3 cap)
    // vs uncapped (flow=0, e.g., Extractamundo Dos!). Use coarse puck (relGrind = -20 -> ell = +0.25).
    std::array<PumpMode, 16> pModes{};
    pModes.fill(PumpMode::PRESSURE);
    std::array<float, 16> pTargets{}, qUncapped{}, qCapped{};
    pTargets.fill(9.0f);
    qUncapped.fill(0.0f);
    qCapped.fill(3.0f);

    RolloutOutput pFree{}, pLim{};
    pred.rollout(st, pModes.data(), pTargets.data(), qUncapped.data(), 16, -20.0f, 18.0f, false, pFree);
    pred.rollout(st, pModes.data(), pTargets.data(), qCapped.data(), 16, -20.0f, 18.0f, false, pLim);
    TEST_ASSERT_TRUE(pFree.beverageFlowGS[15] > 3.2f);
    TEST_ASSERT_TRUE(pLim.beverageFlowGS[15] < pFree.beverageFlowGS[15] - 0.8f);
    TEST_ASSERT_TRUE(pLim.pressureBar[15] < pFree.pressureBar[15] - 2.0f);

    // 2. Flow mode + secondary pressure cap (e.g., Dark & Steady "Fill": flow=4, pressure=4 cap)
    // vs uncapped (pressure=0, e.g., Sir Lancelot's Lever "Bloom"). Use fine puck (relGrind = +15 -> ell = -0.975).
    std::array<PumpMode, 16> qModes{};
    qModes.fill(PumpMode::FLOW);
    std::array<float, 16> qTargets{}, pUncapped{}, pCapped{};
    qTargets.fill(4.0f);
    pUncapped.fill(0.0f);
    pCapped.fill(4.0f);

    RolloutOutput qFree{}, qLim{};
    pred.rollout(st, qModes.data(), pUncapped.data(), qTargets.data(), 16, 15.0f, 18.0f, false, qFree);
    pred.rollout(st, qModes.data(), pCapped.data(), qTargets.data(), 16, 15.0f, 18.0f, false, qLim);
    TEST_ASSERT_TRUE(qFree.pressureBar[15] > 8.0f);
    TEST_ASSERT_TRUE(qLim.pressureBar[15] <= 4.3f);
    TEST_ASSERT_TRUE(qLim.pressureBar[15] < qFree.pressureBar[15] - 3.5f);
}

// ---------------------------------------------------------------------------
// Group B — Level 1 Spline Basis, Safety Envelope & CEM GP-MPC
// ---------------------------------------------------------------------------

static void test_spline_basis_partition_of_unity_and_clamping() {
    for (std::size_t k : {std::size_t{3}, std::size_t{4}}) {
        SplineTrajectoryBasis basis{k, 1.0f};
        for (float s : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
            const auto w = basis.basisWeights(s);
            float sum = 0.0f;
            for (std::size_t i = 0; i < k; ++i) {
                TEST_ASSERT_TRUE(w[i] >= 0.0f);
                sum += w[i];
            }
            TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, sum);
        }
    }

    SplineTrajectoryBasis b3{3, 0.8f};
    const float validDelta[3] = {0.5f, 0.0f, -0.5f};
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, b3.offsetAt(0.0f, validDelta, 3));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, b3.offsetAt(0.5f, validDelta, 3));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, b3.offsetAt(1.0f, validDelta, 3));

    const float badDelta[3] = {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f};
    TEST_ASSERT_FALSE(b3.validDelta(badDelta, 3));
    TEST_ASSERT_FALSE(b3.validDelta(validDelta, 2));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b3.offsetAt(0.5f, badDelta, 3));
}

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

static void test_mpc_activation_guard_and_zero_trust_fallbacks() {
    CombinedHydraulicPredictor pred;
    HydraulicControlEnvelope env;
    SplineTrajectoryBasis basis{3, 1.0f};
    CemGpMpcController mpc(pred, env, basis);

    std::array<PumpMode, 16> modes{};
    modes.fill(PumpMode::PRESSURE);
    std::array<float, 16> baseP{}, baseQ{}, refQ{};
    baseP.fill(7.0f);
    baseQ.fill(2.0f);
    refQ.fill(1.8f);
    const float zeroDelta[3] = {0.0f, 0.0f, 0.0f};

    // Pre-infusion / low weight -> must wait and hold base profile.
    HydraulicState st;
    st.pressureBar = 1.0f;
    st.weightG = 0.1f;
    auto cmdWait = mpc.computeCommand(st, modes.data(), baseP.data(), baseQ.data(), refQ.data(), 16, zeroDelta, 3, 0.0f,
                                      18.0f, 36.0f, false);
    TEST_ASSERT_TRUE(cmdWait.fallbackUsed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 7.0f, cmdWait.pressureTargetBar);

    // NaN state -> zero-trust fallback.
    st.pressureBar = std::numeric_limits<float>::quiet_NaN();
    st.weightG = 5.0f;
    auto cmdNan = mpc.computeCommand(st, modes.data(), baseP.data(), baseQ.data(), refQ.data(), 16, zeroDelta, 3, 0.0f,
                                     18.0f, 36.0f, true);
    TEST_ASSERT_TRUE(cmdNan.fallbackUsed);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 7.0f, cmdNan.pressureTargetBar);

    // Unsupported SIMPLE mode -> safe fallback.
    st.pressureBar = 6.0f;
    modes.fill(PumpMode::SIMPLE);
    auto cmdSimple = mpc.computeCommand(st, modes.data(), baseP.data(), baseQ.data(), refQ.data(), 16, zeroDelta, 3,
                                        0.0f, 18.0f, 36.0f, true);
    TEST_ASSERT_TRUE(cmdSimple.fallbackUsed);
}

static void test_mpc_closed_loop_channeling_rescue_pressure_and_flow() {
    auto runClosedLoop = [](PumpMode mode, const float *deltaTheta, double &outBaseRmse, double &outMpcRmse,
                            int &outViolations) {
        HydraulicPhysicsConfig phys;
        CombinedHydraulicPredictor pred(phys);
        HydraulicControlEnvelope env;
        SplineTrajectoryBasis basis{3, 0.8f};
        CemGpMpcConfig mpcCfg;
        mpcCfg.candidateCount = 24;
        mpcCfg.cemIterations = 2;
        CemGpMpcController mpc(pred, env, basis, mpcCfg);

        const std::size_t totalSteps = 80;
        const std::size_t horizon = mpcCfg.horizonSteps;
        std::vector<PumpMode> modes(totalSteps + horizon, mode);
        std::vector<float> baseP(totalSteps + horizon, 0.0f);
        std::vector<float> baseQ(totalSteps + horizon, 0.0f);
        std::vector<float> refQ(totalSteps + horizon, 1.8f);
        for (std::size_t t = 0; t < totalSteps + horizon; ++t) {
            baseP[t] = std::max(4.5f, 8.5f - 0.045f * static_cast<float>(t));
            baseQ[t] = 2.65f;
        }

        auto simShot = [&](bool useMpc, double &rmseOut, int &violOut) {
            pred.resetShot();
            mpc.resetShot();
            float p = 5.5f, qIn = 2.0f, vIn = 12.0f, w = 2.0f;
            float prevCmd = (mode == PumpMode::PRESSURE) ? baseP[0] : baseQ[0];
            double sqErr = 0.0;
            int nEval = 0;
            violOut = 0;

            for (std::size_t t = 0; t < totalSteps; ++t) {
                const float dt = phys.dtS;
                // Sudden mid-shot channeling surge after tick 20 (+0.55 log conductance).
                const float channelSurge =
                    (t >= 20) ? (0.55f * std::min(1.0f, static_cast<float>(t - 20) / 8.0f)) : 0.0f;
                const float trueEll = physicsPriorLogConductance(0.0f, 18.0f, phys) + channelSurge;
                const float kBev = std::exp(trueEll);
                const float qBev = kBev * std::sqrt(std::max(p, 0.05f));

                pred.observeTick(p, qBev, vIn, 0.0f, 18.0f, true);

                HydraulicState st;
                st.elapsedS = static_cast<float>(t) * dt;
                st.pressureBar = p;
                st.pumpFlowMlS = qIn;
                st.beverageFlowGS = qBev;
                st.waterPumpedMl = vIn;
                st.weightG = w;
                st.pumpMode = mode;
                st.liveOffset = pred.liveFilter().offset();
                st.liveRate = pred.liveFilter().rate();
                st.liveCov00 = pred.liveFilter().cov00();
                st.liveCov01 = pred.liveFilter().cov01();
                st.liveCov11 = pred.liveFilter().cov11();

                float pCmd = baseP[t];
                float qCmd = baseQ[t];
                if (useMpc) {
                    auto cmd = mpc.computeCommand(st, modes.data() + t, baseP.data() + t, baseQ.data() + t,
                                                  refQ.data() + t, horizon, deltaTheta, 3, 0.0f, 18.0f, 36.0f, true);
                    pCmd = cmd.pressureTargetBar;
                    qCmd = cmd.flowTargetMlS;
                    const float activeVal = (mode == PumpMode::PRESSURE) ? pCmd : qCmd;
                    const float baseVal = (mode == PumpMode::PRESSURE) ? baseP[t] : baseQ[t];
                    const float maxDelta =
                        (mode == PumpMode::PRESSURE) ? env.maxBasePressureDeltaBar : env.maxBaseFlowDeltaMlS;
                    const float maxSlew =
                        ((mode == PumpMode::PRESSURE) ? env.maxPressureSlewBarS : env.maxFlowSlewMlS2) * dt;
                    if (std::fabs(activeVal - baseVal) > maxDelta + 1e-4f ||
                        (t > 0 && std::fabs(activeVal - prevCmd) > maxSlew + 1e-4f)) {
                        ++violOut;
                    }
                    prevCmd = activeVal;
                }

                // Target beverage flow for RMSE evaluation
                const float progress = std::clamp(w / 36.0f, 0.0f, 1.0f);
                const float desiredQ = basis.warpTarget(refQ[t], progress, deltaTheta, 3, 0.2f, env.maxPredictedFlowGS);
                if (t >= 20) {
                    const double err = static_cast<double>(qBev - desiredQ);
                    sqErr += err * err;
                    ++nEval;
                }

                // Advance plant 1 tick using unified compliance ODE.
                const float dtSub = dt / static_cast<float>(phys.substeps);
                for (int sub = 0; sub < phys.substeps; ++sub) {
                    const float cEff = effectiveCompliance(vIn, phys);
                    const float qB = kBev * std::sqrt(std::max(p, 0.05f));
                    const float qPuckEq = qB / pred.bevToPumpRatio();
                    const float qMax = std::max(0.5f, phys.pumpQ0MlS - phys.pumpSlopeMlSPerBar * p);
                    if (mode == PumpMode::FLOW) {
                        qIn += (phys.flowTrackAlpha / static_cast<float>(phys.substeps)) * (qCmd - qIn);
                        qIn = std::clamp(qIn, 0.0f, qMax);
                    } else {
                        qIn = std::clamp(qPuckEq + cEff * (pCmd - p) / phys.pressureTrackTauS, 0.0f, qMax);
                    }
                    p = std::clamp(p + ((qIn - qPuckEq) / cEff) * dtSub, 0.05f, 15.0f);
                    vIn += qIn * dtSub;
                    w += kBev * std::sqrt(std::max(p, 0.05f)) * dtSub;
                }
            }
            rmseOut = std::sqrt(sqErr / static_cast<double>(std::max(nEval, 1)));
        };

        int dummyViol = 0;
        simShot(false, outBaseRmse, dummyViol);
        simShot(true, outMpcRmse, outViolations);
    };

    // 1. Pressure-lever Assist-Only (delta_theta = 0)
    const float zeroDelta[3] = {0.0f, 0.0f, 0.0f};
    double baseRmse = 0.0, mpcRmse = 0.0;
    int viol = 0;
    runClosedLoop(PumpMode::PRESSURE, zeroDelta, baseRmse, mpcRmse, viol);
    TEST_ASSERT_EQUAL_INT(0, viol);
    TEST_ASSERT_TRUE(mpcRmse < baseRmse * 0.75);

    // 2. Pressure-lever 3-knot Level 1 spline
    const float splineDelta[3] = {0.15f, -0.10f, -0.20f};
    runClosedLoop(PumpMode::PRESSURE, splineDelta, baseRmse, mpcRmse, viol);
    TEST_ASSERT_EQUAL_INT(0, viol);
    TEST_ASSERT_TRUE(mpcRmse < baseRmse * 0.80);

    // 3. Flow-lever Assist-Only
    runClosedLoop(PumpMode::FLOW, zeroDelta, baseRmse, mpcRmse, viol);
    TEST_ASSERT_EQUAL_INT(0, viol);
    TEST_ASSERT_TRUE(mpcRmse < baseRmse * 0.85);
}

static void test_nominal_reference_tracks_cremina_and_turbo_without_fighting() {
    CombinedHydraulicPredictor pred;
    HydraulicControlEnvelope env;
    SplineTrajectoryBasis basis{3, 1.0f};
    CemGpMpcConfig cfg;
    cfg.candidateCount = 24;
    cfg.cemIterations = 2;
    CemGpMpcController mpc(pred, env, basis, cfg);

    const float zeroDelta[3] = {0.0f, 0.0f, 0.0f};
    std::array<PumpMode, 16> modes{};
    modes.fill(PumpMode::PRESSURE);
    std::array<float, 16> baseP{}, baseQ{}, nomRef{};
    baseQ.fill(0.0f); // Uncapped pressure profile

    // 1. Cremina lever machine ramp-down (9 -> 3 bar over 50s -> ~0.48 bar drop over 4s), fine puck (-0.60 offset).
    for (std::size_t i = 0; i < 16; ++i) {
        baseP[i] = 7.5f - 0.03f * static_cast<float>(i);
    }
    HydraulicState stCremina;
    stCremina.elapsedS = 22.0f;
    stCremina.pressureBar = 7.5f;
    stCremina.pumpFlowMlS = 1.2f;
    stCremina.beverageFlowGS = 0.95f;
    stCremina.waterPumpedMl = 30.0f;
    stCremina.weightG = 14.0f;
    stCremina.pumpMode = PumpMode::PRESSURE;
    stCremina.liveOffset = -0.60f; // Healthy fine Cremina puck matching baseline
    stCremina.liveRate = 0.0f;

    pred.predictNominalReferenceFlow(stCremina, modes.data(), baseP.data(), baseQ.data(), 16, 0.0f, 18.0f, -0.60f,
                                     nomRef.data());
    TEST_ASSERT_TRUE(nomRef[0] > 0.55f && nomRef[0] < 1.25f);
    // When Cremina pressure declines from 8.5 -> 3.5 bar over 4s, nominal reference declines smoothly with it.
    std::array<float, 16> steepDeclineP{}, steepRef{};
    for (std::size_t i = 0; i < 16; ++i) {
        steepDeclineP[i] = 8.5f - 0.30f * static_cast<float>(i);
    }
    pred.predictNominalReferenceFlow(stCremina, modes.data(), steepDeclineP.data(), baseQ.data(), 16, 0.0f, 18.0f,
                                     0.0f, steepRef.data());
    TEST_ASSERT_TRUE(steepRef[15] < steepRef[0] - 0.25f);

    mpc.resetShot();
    auto cmdHealthy = mpc.computeCommand(stCremina, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16,
                                         zeroDelta, 3, 0.0f, 18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmdHealthy.fallbackUsed);
    TEST_ASSERT_FLOAT_WITHIN(0.20f, baseP[0], cmdHealthy.pressureTargetBar); // Zero fighting on healthy Cremina!

    // 2. Sudden mid-shot channeling surge on Cremina (+0.65 jump above baseline): MPC rescues by dropping pressure!
    HydraulicState stChannel = stCremina;
    stChannel.liveOffset = 0.05f;
    stChannel.liveRate = 0.12f;
    stChannel.beverageFlowGS = 1.85f;
    mpc.resetShot();
    auto cmdRescue = mpc.computeCommand(stChannel, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16,
                                        zeroDelta, 3, 0.0f, 18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmdRescue.fallbackUsed);
    TEST_ASSERT_TRUE(cmdRescue.pressureTargetBar < baseP[0] - 0.35f);

    // 3. Extractamundo Dos! 6 bar turbo (coarse puck, +0.45 offset): MPC does NOT throttle healthy turbo down!
    baseP.fill(6.0f);
    HydraulicState stTurbo;
    stTurbo.elapsedS = 14.0f;
    stTurbo.pressureBar = 6.0f;
    stTurbo.pumpFlowMlS = 3.1f;
    stTurbo.beverageFlowGS = 2.45f;
    stTurbo.waterPumpedMl = 35.0f;
    stTurbo.weightG = 16.0f;
    stTurbo.pumpMode = PumpMode::PRESSURE;
    stTurbo.liveOffset = 0.45f;
    stTurbo.liveRate = 0.0f;
    pred.predictNominalReferenceFlow(stTurbo, modes.data(), baseP.data(), baseQ.data(), 16, 0.0f, 18.0f, 0.45f,
                                     nomRef.data());
    TEST_ASSERT_TRUE(nomRef[0] > 2.1f);
    mpc.resetShot();
    auto cmdTurbo = mpc.computeCommand(stTurbo, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16, zeroDelta,
                                       3, 0.0f, 18.0f, 42.0f, true);
    TEST_ASSERT_FALSE(cmdTurbo.fallbackUsed);
    TEST_ASSERT_FLOAT_WITHIN(0.30f, 6.0f, cmdTurbo.pressureTargetBar);
}

static void test_mpc_mode_switch_preserves_future_phase_secondary_caps() {
    CombinedHydraulicPredictor pred;
    HydraulicControlEnvelope env;
    SplineTrajectoryBasis basis{3, 1.0f};
    CemGpMpcConfig cfg;
    cfg.candidateCount = 24;
    cfg.cemIterations = 2;
    CemGpMpcController mpc(pred, env, basis, cfg);

    // Horizon transitions mid-window from PRESSURE (8 bar, uncapped flow=0) -> FLOW (1.8 ml/s, uncapped pressure=0).
    std::array<PumpMode, 16> modes{};
    std::array<float, 16> baseP{}, baseQ{}, nomRef{};
    for (std::size_t i = 0; i < 16; ++i) {
        if (i < 6) {
            modes[i] = PumpMode::PRESSURE;
            baseP[i] = 8.0f;
            baseQ[i] = 0.0f;
        } else {
            modes[i] = PumpMode::FLOW;
            baseP[i] = 0.0f; // Uncapped pressure in future FLOW phase
            baseQ[i] = 1.8f;
        }
    }
    HydraulicState st;
    st.elapsedS = 10.0f;
    st.pressureBar = 7.8f;
    st.pumpFlowMlS = 2.0f;
    st.beverageFlowGS = 1.6f;
    st.waterPumpedMl = 22.0f;
    st.weightG = 6.0f;
    st.pumpMode = PumpMode::PRESSURE;

    pred.predictNominalReferenceFlow(st, modes.data(), baseP.data(), baseQ.data(), 16, 0.0f, 18.0f, 0.0f,
                                     nomRef.data());
    const float zeroDelta[3] = {0.0f, 0.0f, 0.0f};
    auto cmd = mpc.computeCommand(st, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16, zeroDelta, 3, 0.0f,
                                  18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmd.fallbackUsed);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(PumpMode::PRESSURE), static_cast<uint8_t>(cmd.pumpMode));
    TEST_ASSERT_TRUE(std::isfinite(cmd.pressureTargetBar));
    TEST_ASSERT_FLOAT_WITHIN(0.35f, 8.0f, cmd.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, cmd.flowTargetMlS);
}

static void test_nominal_baseline_policy_prevents_inner_outer_fighting() {
    NominalBaselinePolicy policy;

    // 1. Recipe changed (e.g. CPBO requested 3 steps finer): latches early-brew conductance (~-0.45)
    //    so inner MPC does NOT fight the new grind, while still catching a later channeling surge (+0.25)!
    policy.resetShot(/*hasCrossShotHistory=*/true, /*grindConfirmedPreShot=*/true,
                     /*recipeChangedSinceLastShot=*/true, /*assistOnlyMode=*/false);
    TEST_ASSERT_TRUE(policy.useEarlyBrewLatch);
    for (int t = 0; t < 5; ++t) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.45f, policy.updateAndResolve(true, -0.45f));
        TEST_ASSERT_FALSE(policy.latched);
    }
    // Tick 6 latches the steady baseline at -0.45.
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.45f, policy.updateAndResolve(true, -0.45f));
    TEST_ASSERT_TRUE(policy.latched);
    // Mid-shot channeling surge jumps liveOffset to +0.25: baseline stays anchored at -0.45 so MPC rescues!
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.45f, policy.updateAndResolve(true, 0.25f));

    // Verify end-to-end with CemGpMpcController: latched baseline holds base pressure when steady,
    // and drops pressure sharply when channeling hits!
    CombinedHydraulicPredictor pred;
    HydraulicControlEnvelope env;
    SplineTrajectoryBasis basis{3, 1.0f};
    CemGpMpcConfig cfg;
    cfg.candidateCount = 24;
    cfg.cemIterations = 2;
    CemGpMpcController mpc(pred, env, basis, cfg);

    std::array<PumpMode, 16> modes{};
    modes.fill(PumpMode::PRESSURE);
    std::array<float, 16> baseP{}, baseQ{}, nomRef{};
    baseP.fill(8.5f);
    baseQ.fill(0.0f);
    const float zeroDelta[3] = {0.0f, 0.0f, 0.0f};

    HydraulicState stFiner;
    stFiner.elapsedS = 12.0f;
    stFiner.pressureBar = 8.5f;
    stFiner.pumpFlowMlS = 1.4f;
    stFiner.beverageFlowGS = 1.1f;
    stFiner.waterPumpedMl = 24.0f;
    stFiner.weightG = 8.0f;
    stFiner.pumpMode = PumpMode::PRESSURE;
    stFiner.liveOffset = -0.45f; // Finer grind than previous shot
    stFiner.liveRate = 0.0f;

    const float baseOff = policy.updateAndResolve(true, stFiner.liveOffset);
    pred.predictNominalReferenceFlow(stFiner, modes.data(), baseP.data(), baseQ.data(), 16, 0.0f, 18.0f, baseOff,
                                     nomRef.data());
    auto cmdFiner = mpc.computeCommand(stFiner, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16, zeroDelta,
                                       3, 0.0f, 18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmdFiner.fallbackUsed);
    TEST_ASSERT_FLOAT_WITHIN(0.25f, 8.5f, cmdFiner.pressureTargetBar); // Does NOT fight CPBO's finer grind!

    HydraulicState stSurge = stFiner;
    stSurge.liveOffset = 0.25f;
    stSurge.liveRate = 0.10f;
    mpc.resetShot();
    auto cmdSurge = mpc.computeCommand(stSurge, modes.data(), baseP.data(), baseQ.data(), nomRef.data(), 16, zeroDelta,
                                       3, 0.0f, 18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmdSurge.fallbackUsed);
    TEST_ASSERT_TRUE(cmdSurge.pressureTargetBar < 8.15f); // Still rescues channeling!

    // 2. Confirmed unchanged recipe + cross-shot VFE history + 6D Spline MPC (assistOnly == false):
    //    uses 0.0f immediately (full cross-shot nominal tracking from tick 1).
    policy.resetShot(/*hasCrossShotHistory=*/true, /*grindConfirmedPreShot=*/true,
                     /*recipeChangedSinceLastShot=*/false, /*assistOnlyMode=*/false);
    TEST_ASSERT_FALSE(policy.useEarlyBrewLatch);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, policy.updateAndResolve(true, -0.45f));

    // 3. Invalid NaN / extreme offset safely clamped.
    policy.resetShot(false, false, true, true);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, policy.updateAndResolve(true, std::numeric_limits<float>::quiet_NaN()));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.9f, policy.updateAndResolve(true, 5.0f));
}

// ---------------------------------------------------------------------------
// Group C — EmbeddedCpbo Math, Gradients, Golden Parity & Trust Region
// ---------------------------------------------------------------------------

static void test_scalar_math_ndtr_logndtr_ndtri_tails() {
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.5, ndtr(0.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, std::log(0.5), logNdtr(0.0));

    // Extreme negative tail: logNdtr(-40.0) ~= -0.5*1600 - 0.5*log(2pi) - log(40) ~= -804.6085
    const double lp40 = logNdtr(-40.0);
    TEST_ASSERT_TRUE(std::isfinite(lp40));
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, -804.6085, lp40);

    // Roundtrip ndtri(ndtr(x)) == x across [-5.5, 2.5] to 1e-11 and +5.0 to 1e-9
    // (at x=+5.0, 1 - Phi(5.0) ~= 2.87e-7 loses ~22 bits of IEEE-754 mantissa in p itself).
    for (double x : {-5.5, -3.0, -1.25, 0.0, 0.75, 2.5}) {
        const double p = ndtr(x);
        TEST_ASSERT_DOUBLE_WITHIN(1e-11, x, ndtri(p));
    }
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 5.0, ndtri(ndtr(5.0)));

    // JND probabilities sum to 1 and obey exact sign symmetry.
    const auto pPos = jndProbabilities(0.35, 0.15, 0.20);
    const auto pNeg = jndProbabilities(-0.35, 0.15, 0.20);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, pPos[0] + pPos[1] + pPos[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, pPos[0], pNeg[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, pPos[1], pNeg[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, pPos[2], pNeg[0]);
}

static void test_phi0_and_robust_scaler() {
    PhysicsProxyConfig cfg;
    const auto f = computePhi0(0.5, 18.0, 36.0, cfg);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 18.0, f[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 36.0, f[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 2.0, f[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.5, f[3]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-8, -1.5, f[4]); // log(exp(-3 * 0.5))

    // Robust scaler IQR & MAD fallback on constant-IQR column.
    const double rows[4 * 2] = {1.0, 5.0, 2.0, 5.0, 3.0, 5.0, 4.0, 5.0};
    EmbeddedRobustScaler scaler;
    TEST_ASSERT_TRUE(scaler.fit(rows, 4, 2, 1e-6));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 2.5, scaler.median[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.5, scaler.scale[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1e-6, scaler.scale[1]);

    double out[2] = {0.0, 0.0};
    const double probe[2] = {4.0, 5.0};
    TEST_ASSERT_TRUE(scaler.transformRow(probe, out));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, out[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0.0, out[1]);
}

static void test_envelope_theorem_analytic_gradients_vs_fd() {
    PreferenceGPConfig cfg;
    cfg.maxInnerIters = 50;
    const std::size_t nParams = kGoldenRawDim + kGoldenPhysDim + 2 + 1;
    std::vector<double> theta(nParams, -0.3);
    theta[0] = 0.2;
    theta[1] = 0.5;
    theta[kGoldenRawDim + kGoldenPhysDim] = 0.7;
    theta[kGoldenRawDim + kGoldenPhysDim + 1] = -0.7;
    theta[nParams - 1] = -1.2;

    double f0 = 0.0;
    std::vector<double> analyticGrad;
    TEST_ASSERT_TRUE(evaluatePreferenceGpObjectiveAndGrad(kGoldenTrainInputs, kGoldenN, kGoldenRawDim, kGoldenPhysDim,
                                                          0, kGoldenComparisons, kGoldenC, cfg, theta, f0,
                                                          analyticGrad));

    const double eps = 1e-5;
    for (std::size_t k = 0; k < nParams; ++k) {
        std::vector<double> tp = theta, tm = theta;
        tp[k] += eps;
        tm[k] -= eps;
        double fp = 0.0, fm = 0.0;
        std::vector<double> gp, gm;
        TEST_ASSERT_TRUE(evaluatePreferenceGpObjectiveAndGrad(kGoldenTrainInputs, kGoldenN, kGoldenRawDim,
                                                              kGoldenPhysDim, 0, kGoldenComparisons, kGoldenC, cfg, tp,
                                                              fp, gp));
        TEST_ASSERT_TRUE(evaluatePreferenceGpObjectiveAndGrad(kGoldenTrainInputs, kGoldenN, kGoldenRawDim,
                                                              kGoldenPhysDim, 0, kGoldenComparisons, kGoldenC, cfg, tm,
                                                              fm, gm));
        const double fd = (fp - fm) / (2.0 * eps);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, fd, analyticGrad[k]);
    }

    // Also verify trace-kernel (uncertain RBF) analytic gradients when traceDim == 2.
    constexpr std::size_t tN = 5;
    constexpr std::size_t tRaw = 2, tPhys = 2, tTrace = 2;
    constexpr std::size_t tStride = tRaw + tPhys + 2 * tTrace;
    const double tData[tN * tStride] = {
        0.1, 0.2, -0.5, 0.3, 0.0, 0.2, 0.05, 0.08,
        0.8, 0.4,  0.4, -0.2, 0.6, -0.1, 0.12, 0.04,
        0.3, 0.9, -0.1, 0.7, -0.4, 0.5, 0.09, 0.11,
        0.6, 0.7,  0.2, 0.1, 0.2, 0.3, 0.03, 0.06,
        0.9, 0.1,  0.8, -0.6, 0.9, -0.5, 0.15, 0.10,
    };
    const ComparisonPair tPairs[3] = {
        {1, 0, PreferenceLabel::NEW_BETTER},
        {2, 1, PreferenceLabel::TIE},
        {4, 3, PreferenceLabel::ANCHOR_BETTER},
    };
    std::vector<double> tTheta(tRaw + tPhys + tTrace + 3 + 1, -0.15);
    tTheta[tRaw + tPhys + tTrace] = 0.4;
    tTheta[tRaw + tPhys + tTrace + 1] = 0.0;
    tTheta[tRaw + tPhys + tTrace + 2] = -0.3;
    tTheta.back() = -1.0;

    double tf0 = 0.0;
    std::vector<double> tGrad;
    TEST_ASSERT_TRUE(
        evaluatePreferenceGpObjectiveAndGrad(tData, tN, tRaw, tPhys, tTrace, tPairs, 3, cfg, tTheta, tf0, tGrad));
    for (std::size_t k = 0; k < tTheta.size(); ++k) {
        std::vector<double> tp = tTheta, tm = tTheta;
        tp[k] += eps;
        tm[k] -= eps;
        double fp = 0.0, fm = 0.0;
        std::vector<double> gp, gm;
        TEST_ASSERT_TRUE(
            evaluatePreferenceGpObjectiveAndGrad(tData, tN, tRaw, tPhys, tTrace, tPairs, 3, cfg, tp, fp, gp));
        TEST_ASSERT_TRUE(
            evaluatePreferenceGpObjectiveAndGrad(tData, tN, tRaw, tPhys, tTrace, tPairs, 3, cfg, tm, fm, gm));
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, (fp - fm) / (2.0 * eps), tGrad[k]);
    }
}

static void test_cpbo_golden_fixture_v1_exact_parity() {
    PreferenceGPConfig gpCfg;
    EmbeddedPreferenceGPModel model;
    TEST_ASSERT_TRUE(fitEmbeddedPreferenceGP(kGoldenTrainInputs, kGoldenN, kGoldenRawDim, kGoldenPhysDim, 0,
                                             kGoldenComparisons, kGoldenC, gpCfg, model));
    TEST_ASSERT_TRUE(model.valid);
    TEST_ASSERT_FALSE(model.cancelled);
    TEST_ASSERT_TRUE(std::isfinite(model.elbo));
    TEST_ASSERT_TRUE(std::isfinite(model.gamma) && model.gamma >= 0.0);

    // ELBO must match SciPy L-BFGS-B golden reference tightly.
    TEST_ASSERT_DOUBLE_WITHIN(0.03, kGoldenElbo, model.elbo);

    // Predict on all 16 golden query points.
    std::vector<double> postMean, postCov;
    TEST_ASSERT_TRUE(model.predict(kGoldenQueryInputs, kGoldenQ, postMean, postCov));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(kGoldenQ), static_cast<std::uint32_t>(postMean.size()));

    const std::vector<double> refMean(kGoldenPosteriorMean, kGoldenPosteriorMean + kGoldenQ);
    const double meanCorr = pearsonCorr(postMean, refMean);
    TEST_ASSERT_TRUE(meanCorr > 0.995);

    double maxMeanDiff = 0.0;
    double maxVarDiff = 0.0;
    for (std::size_t i = 0; i < kGoldenQ; ++i) {
        maxMeanDiff = std::max(maxMeanDiff, std::fabs(postMean[i] - kGoldenPosteriorMean[i]));
        const double varI = postCov[i * kGoldenQ + i];
        TEST_ASSERT_TRUE(std::isfinite(varI) && varI > 0.0);
        maxVarDiff = std::max(maxVarDiff, std::fabs(varI - kGoldenPosteriorVar[i]));
    }
    TEST_ASSERT_TRUE(maxMeanDiff < 0.05);
    TEST_ASSERT_TRUE(maxVarDiff < 0.05);

    // Evaluate MES with candidates 1..15 against anchor 0 (matching golden fixture).
    std::array<std::size_t, kGoldenQ - 1> candIdx{};
    for (std::size_t i = 0; i < kGoldenQ - 1; ++i) {
        candIdx[i] = i + 1;
    }
    MESConfig mesCfg;
    EmbeddedMESResult mes;
    TEST_ASSERT_TRUE(evaluateEmbeddedCpboMes(postMean.data(), postCov.data(), kGoldenQ, candIdx.data(), candIdx.size(),
                                             nullptr, 0, 0, model.gamma, model.sigmaPref, mesCfg, 17ULL, mes));
    TEST_ASSERT_TRUE(mes.valid);
    TEST_ASSERT_FALSE(mes.cancelled);

    // Exact same winning candidate index as Python/PyTorch golden fixture (candidate 4).
    TEST_ASSERT_EQUAL_UINT32(4u, static_cast<std::uint32_t>(mes.candidateIndex));
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.014342540549339922, mes.acquisitionValue);
    TEST_ASSERT_DOUBLE_WITHIN(0.03, 0.47287927408493013, mes.outcomeProbabilities[0]);
    TEST_ASSERT_DOUBLE_WITHIN(0.03, 0.0007748648508204004, mes.outcomeProbabilities[1]);
    TEST_ASSERT_DOUBLE_WITHIN(0.03, 0.5263458610642495, mes.outcomeProbabilities[2]);

    const std::vector<double> refAcq(kGoldenMesAcq, kGoldenMesAcq + (kGoldenQ - 1));
    const double acqCorr = pearsonCorr(mes.allAcquisitionValues, refAcq);
    TEST_ASSERT_TRUE(acqCorr > 0.99);
    TEST_ASSERT_TRUE(mes.quadratureEvaluations > 100u);
}

static void test_mes_quadrature_and_robert_gibbs_far_tail() {
    std::array<double, 3> probs{};
    bool usedGibbs = true;

    // Moderate correlated case -> deterministic 24x20 Gauss-Legendre quadrature.
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.2, -0.1, 0.9, 0.45, 0.85, 0.8, 0.8, 0.15, 0.20, 42ULL,
                                                           256, 64, 2, probs, usedGibbs));
    TEST_ASSERT_FALSE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, probs[0] + probs[1] + probs[2]);
    TEST_ASSERT_TRUE(probs[0] > probs[2]);

    // Deep lower tail (alpha = -6.0) -> Robert-Gibbs fallback.
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.0, 0.0, 1.0, 0.3, 1.0, -6.0, 1.0, 0.10, 0.20, 42ULL, 256,
                                                           64, 2, probs, usedGibbs));
    TEST_ASSERT_TRUE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, probs[0] + probs[1] + probs[2]);
    TEST_ASSERT_TRUE(probs[2] > 0.95); // f_x <= -6 while f_a <= 1 -> anchor strongly better

    // Near-singular correlation |rho| > 0.9995 -> Robert-Gibbs fallback.
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.0, 0.0, 1.0, 0.9999, 1.0, 0.5, 0.5, 0.10, 0.20, 42ULL, 256,
                                                           64, 2, probs, usedGibbs));
    TEST_ASSERT_TRUE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, probs[0] + probs[1] + probs[2]);
}

static void test_cpbo_cooperative_yield_cancellation_and_invalid_inputs() {
    // 1. Cooperative cancellation inside fitEmbeddedPreferenceGP.
    CancelAfterCalls cancelFit{2, 0};
    PreferenceGPConfig gpCfg;
    EmbeddedPreferenceGPModel model;
    TEST_ASSERT_FALSE(fitEmbeddedPreferenceGP(kGoldenTrainInputs, kGoldenN, kGoldenRawDim, kGoldenPhysDim, 0,
                                              kGoldenComparisons, kGoldenC, gpCfg, model, cancelCallback, &cancelFit));
    TEST_ASSERT_TRUE(model.cancelled);
    TEST_ASSERT_FALSE(model.valid);

    // 2. Cooperative cancellation inside evaluateEmbeddedCpboMes.
    const double mean[3] = {0.1, 0.2, -0.1};
    const double cov[9] = {1.0, 0.2, 0.1, 0.2, 1.0, 0.2, 0.1, 0.2, 1.0};
    const std::size_t cands[2] = {1, 2};
    CancelAfterCalls cancelMes{1, 0};
    MESConfig mesCfg;
    EmbeddedMESResult mes;
    TEST_ASSERT_FALSE(evaluateEmbeddedCpboMes(mean, cov, 3, cands, 2, nullptr, 0, 0, 0.1, 0.2, mesCfg, 17ULL, mes,
                                              cancelCallback, &cancelMes));
    TEST_ASSERT_TRUE(mes.cancelled);
    TEST_ASSERT_FALSE(mes.valid);

    // 3. Zero-trust rejection of invalid inputs (out-of-range comparison index, negative sigmaPref, NaN data).
    const ComparisonPair badPair[1] = {{99, 0, PreferenceLabel::NEW_BETTER}};
    TEST_ASSERT_FALSE(fitEmbeddedPreferenceGP(kGoldenTrainInputs, kGoldenN, kGoldenRawDim, kGoldenPhysDim, 0, badPair,
                                              1, gpCfg, model));
    gpCfg.sigmaPref = -0.1;
    TEST_ASSERT_FALSE(fitEmbeddedPreferenceGP(kGoldenTrainInputs, kGoldenN, kGoldenRawDim, kGoldenPhysDim, 0,
                                              kGoldenComparisons, kGoldenC, gpCfg, model));
    gpCfg.sigmaPref = 0.20;
    std::vector<double> nanTrain(kGoldenTrainInputs, kGoldenTrainInputs + kGoldenN * kGoldenStride);
    nanTrain[3] = std::numeric_limits<double>::quiet_NaN();
    TEST_ASSERT_FALSE(fitEmbeddedPreferenceGP(nanTrain.data(), kGoldenN, kGoldenRawDim, kGoldenPhysDim, 0,
                                              kGoldenComparisons, kGoldenC, gpCfg, model));
}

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
    // Larger lengthscale -> wider trust-region dimension.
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

// ---------------------------------------------------------------------------
// Group D: Community J_taste Trajectory Prior (ETP1 Parity + Local Override)
// ---------------------------------------------------------------------------

static std::vector<std::uint8_t> decodeBase64Helper(const char *b64) {
    static const int8_t kTable[256] = {
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63,52,53,54,55,56,57,58,59,60,61,-1,-1,-1,-1,-1,-1,
        -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
        -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
        -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
    };
    std::vector<std::uint8_t> out;
    int val = 0, valb = -8;
    for (const unsigned char *p = reinterpret_cast<const unsigned char *>(b64); *p; ++p) {
        if (*p == '=') break;
        const int d = kTable[*p];
        if (d < 0) continue;
        val = (val << 6) + d;
        valb += 6;
        if (valb >= 0) {
            out.push_back(static_cast<std::uint8_t>((val >> valb) & 0xFF));
            valb -= 8;
        }
    }
    return out;
}

void test_trajectory_prior_golden_etp1_parity_and_local_override(void) {
    // Exact 406-byte ETP1 artifact from espressorl/tests/fixtures/trajectory_prior_golden_v1.json.
    static constexpr const char *kGoldenEtp1B64 =
        "RVRQMQEAAACGAQAAGUNfw2DY8moAAAAAAQAAgEACtIgHQAAAkEHrhd1BaVKIQP5d1D92w9k/GT3XP13tzT/HPbO9qh3yQMBhz0Asku4/"
        "JIPhPgAAukLEvBE/AACAPwGGSkF3Qvk/LjJNPxZLSj8NV0w/yy5SP8j6vT770Jo/vnCkP2OLqT8viJ4+AACAPwAAAAAAAAAAmpkZPwAAgD"
        "88AAUAFLQlvgAAAAC/OOy8vzjsvB/1P75iYC6+mz43vlzDS76VBJ+99RsxO2O1p7zpR+Q8UUEdvwAAAABUeNm+AAAAAJB2rb2Qdq29P5Tvv"
        "QqyOb6CeBG+gz93vXbzU73ccho9dtkKO9ujg70jH1q+AAAAAGZzdeY/4EKMewCRPnir8T4SAAMA9K0ivgAAAAA5YSC8OWEgvAmTPL6wzAq"
        "+0bEqvkM1Yb5gyEq+ZUQSvQ9PIr6wy0U+MyCavgAAAAABBLw7AAAAANckEr7XJBK+SLNevdFeRb05Ol69c7pUvcXzAj58Zg49FG2nPGlOp"
        "L16GiW+AAAAAA==";
    const std::vector<std::uint8_t> raw = decodeBase64Helper(kGoldenEtp1B64);
    TEST_ASSERT_EQUAL_UINT32(406u, static_cast<uint32_t>(raw.size()));

    TrajectoryTastePrior prior;
    TEST_ASSERT_TRUE(decodeEtp1(raw.data(), raw.size(), prior));
    TEST_ASSERT_TRUE(prior.valid && prior.approved);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(prior.bucketCount));
    TEST_ASSERT_EQUAL_UINT64(0ULL, prior.buckets[0].goalHash);
    static constexpr const char *kCustomFp = "e1d83790ccc80adb03492a656ca28239f3a1a75c98eaf25e53f58ecd96797711";
    const std::uint64_t customHash = hashTasteGoalFingerprint(kCustomFp, 64, false);
    TEST_ASSERT_EQUAL_UINT64(10106887078826832742ULL, customHash);
    TEST_ASSERT_EQUAL_UINT64(customHash, prior.buckets[1].goalHash);

    // 1. Exact 14D extraction + ETP1 evaluation parity on lever_sweet_spot and channeled_fast.
    std::vector<TrajectorySamplePoint> lever(41);
    float accW = 0.0f;
    for (int i = 0; i < 41; ++i) {
        const float q = (i < 6) ? 0.0f : std::max(0.9f, 1.8f - 0.02f * static_cast<float>(i - 6));
        accW += q * 0.25f;
        lever[i] = {0.25f * static_cast<float>(i),
                    (i < 6) ? 1.5f : std::max(4.0f, 9.0f - 0.14f * static_cast<float>(i - 6)), q, accW, 93.0f, true,
                    0u};
    }
    TrajectoryFeatureVec fLever{};
    TEST_ASSERT_TRUE(extractTrajectoryFeatures(lever.data(), lever.size(), 18.0f, lever.back().weightG,
                                               lever.back().elapsedS, fLever));
    const std::array<float, 14> expLever = {0.7097222f, 18.0f, 10.0f, 1.75f, 1.46f, 1.72f, 1.51f,
                                            1.25f,      -0.47f, 9.0f, 6.62f, 4.06f, 0.02f, 93.0f};
    for (std::size_t k = 0; k < 14; ++k) {
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, expLever[k], fLever[k]);
    }
    const float sLeverBal0 = prior.evaluate(fLever, 0ULL, 0);
    const float sLeverBal4 = prior.evaluate(fLever, 0ULL, 4);
    const float sLeverCust0 = prior.evaluate(fLever, customHash, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.5734425f, sLeverBal0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.2867213f, sLeverBal4);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.1595707f, sLeverCust0);

    std::vector<TrajectorySamplePoint> chan(25);
    accW = 0.0f;
    for (int i = 0; i < 25; ++i) {
        const float q = (i < 4) ? 0.0f : ((i < 12) ? 1.4f : (3.6f + ((i % 2 == 0) ? 0.5f : -0.5f)));
        accW += q * 0.25f;
        chan[i] = {0.25f * static_cast<float>(i), (i < 4) ? 2.0f : 9.0f, q, accW, 93.5f, true, 0u};
    }
    TrajectoryFeatureVec fChan{};
    TEST_ASSERT_TRUE(extractTrajectoryFeatures(chan.data(), chan.size(), 18.0f, chan.back().weightG,
                                               chan.back().elapsedS, fChan));
    const float sChanBal0 = prior.evaluate(fChan, 0ULL, 0);
    const float sChanCust0 = prior.evaluate(fChan, customHash, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.600000f, sChanBal0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.280924f, sChanCust0);
    TEST_ASSERT_TRUE(sLeverBal0 > sChanBal0);
    TEST_ASSERT_TRUE(sLeverCust0 > sChanCust0);

    // 2. Zero-trust corruption rejection (bit flip, truncation, bad magic).
    auto badCrc = raw;
    badCrc[ETP1_HEADER_SIZE + 5] ^= 0x01u;
    TrajectoryTastePrior badPrior;
    TEST_ASSERT_FALSE(decodeEtp1(badCrc.data(), badCrc.size(), badPrior));
    TEST_ASSERT_FALSE(decodeEtp1(raw.data(), raw.size() - 4, badPrior));
    auto badMagic = raw;
    badMagic[0] ^= 0xFFu;
    TEST_ASSERT_FALSE(decodeEtp1(badMagic.data(), badMagic.size(), badPrior));

    // 3. Forward hydraulic rollout produces physically ordered trajectories.
    CombinedHydraulicPredictor pred;
    TrajectoryFeatureVec fFine{}, fCoarse{};
    TEST_ASSERT_TRUE(predictCandidateTrajectoryFeatures(pred, +4.0f, 18.0f, 36.0f, {0.0f, 0.0f, 0.0f}, 9.0f, 5.5f,
                                                        93.0f, fFine));
    TEST_ASSERT_TRUE(predictCandidateTrajectoryFeatures(pred, -4.0f, 18.0f, 36.0f, {0.0f, 0.0f, 0.0f}, 9.0f, 5.5f,
                                                        93.0f, fCoarse));
    TEST_ASSERT_TRUE(fFine[4] < fCoarse[4]); // Finer grind -> slower mean flow
    TEST_ASSERT_TRUE(fFine[2] > fCoarse[2]); // Finer grind -> longer total shot time

    // 4. Local-always-overrides: strong community prior favors point 0 (+0.55 vs -0.55),
    //    but 4 local user comparisons prefer point 1 -> posterior flips to prefer point 1!
    const std::array<std::array<double, 3>, 2> x2 = {{{0.2, 0.5, 0.5}, {0.8, 0.5, 0.5}}};
    constexpr std::size_t stride = 3 + PHYSICS_PROXY_DIM;
    std::vector<double> trainIn(2 * stride, 0.0);
    for (std::size_t i = 0; i < 2; ++i) {
        trainIn[i * stride + 0] = x2[i][0];
        trainIn[i * stride + 1] = x2[i][1];
        trainIn[i * stride + 2] = x2[i][2];
        const auto p0 = computePhi0(x2[i][0], 18.0, 36.0);
        for (std::size_t k = 0; k < PHYSICS_PROXY_DIM; ++k) {
            trainIn[i * stride + 3 + k] = p0[k] * 0.01;
        }
    }
    const std::array<double, 2> strongWrongPrior = {+0.55, -0.55};
    const std::array<ComparisonPair, 4> localOverrides = {{
        {1u, 0u, PreferenceLabel::NEW_BETTER},
        {1u, 0u, PreferenceLabel::NEW_BETTER},
        {1u, 0u, PreferenceLabel::NEW_BETTER},
        {1u, 0u, PreferenceLabel::NEW_BETTER},
    }};
    PreferenceGPConfig gpCfg;
    gpCfg.maxOuterIters = 25;
    EmbeddedPreferenceGPModel gp;
    TEST_ASSERT_TRUE(fitEmbeddedPreferenceGP(trainIn.data(), 2, 3, PHYSICS_PROXY_DIM, 0, localOverrides.data(),
                                             localOverrides.size(), gpCfg, gp, nullptr, nullptr,
                                             strongWrongPrior.data()));
    std::vector<double> pm, pc;
    TEST_ASSERT_TRUE(gp.predict(trainIn.data(), 2, pm, pc, strongWrongPrior.data()));
    TEST_ASSERT_TRUE(pm[1] > pm[0]); // Local user preferences beat the community prior!
}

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

static void test_ed25519_rfc8032_and_signed_etp1_verification() {
    // 1. Official RFC 8032 Section 7.1 Test Vectors 1, 2, 3.
    std::uint8_t pub1[32], sig1[64], pub2[32], sig2[64], pub3[32], sig3[64];
    TEST_ASSERT_TRUE(hexDecodeBytes("d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a", pub1, 32));
    TEST_ASSERT_TRUE(hexDecodeBytes(
        "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
        "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b",
        sig1, 64));
    TEST_ASSERT_TRUE(ed25519Verify(pub1, nullptr, 0, sig1));

    // Reject single-bit tamper in signature and non-canonical S >= L malleability.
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
    TEST_ASSERT_FALSE(ed25519Verify(pub1, msg3, 2, sig3)); // Wrong public key

    // 2. Python-signed 470-byte ETP1 artifact verified by C++ decodeEtp1(..., pub, true).
    const char *kSignedEtp1B64 =
        "RVRQMQEAAQCGAQAAGUNfw2DY8moAAAAAAQAAgEACtIgHQAAAkEHrhd1BaVKIQP5d1D92w9k/GT3XP13tzT/HPbO9qh3yQMBhz0Asku4/JIPhPg"
        "AAukLEvBE/AACAPwGGSkF3Qvk/LjJNPxZLSj8NV0w/yy5SP8j6vT770Jo/vnCkP2OLqT8viJ4+AACAPwAAAAAAAAAAmpkZPwAAgD88AAUAFLQl"
        "vgAAAAC/OOy8vzjsvB/1P75iYC6+mz43vlzDS76VBJ+99RsxO2O1p7zpR+Q8UUEdvwAAAABUeNm+AAAAAJB2rb2Qdq29P5TvvQqyOb6CeBG+gz"
        "93vXbzU73ccho9dtkKO9ujg70jH1q+AAAAAGZzdeY/4EKMewCRPnir8T4SAAMA9K0ivgAAAAA5YSC8OWEgvAmTPL6wzAq+0bEqvkM1Yb5gyEq+"
        "ZUQSvQ9PIr6wy0U+MyCavgAAAAABBLw7AAAAANckEr7XJBK+SLNevdFeRb05Ol69c7pUvcXzAj58Zg49FG2nPGlOpL16GiW+AAAAAHb53SyvNy"
        "gDvwpH38GI5P7Rjgku7YXMAJeYcj9v0JGAotwWIMAJs4f4kSJ6eapmiQLk5c3OOOZQUPP7ZnFs4gQ=";
    const std::vector<std::uint8_t> signedRaw = decodeBase64Helper(kSignedEtp1B64);
    TEST_ASSERT_EQUAL_UINT32(470u, static_cast<std::uint32_t>(signedRaw.size()));

    std::uint8_t priorPub[32];
    TEST_ASSERT_TRUE(hexDecodeBytes("2152f8d19b791d24453242e15f2eab6cb7cffa7b6a5ed30097960e069881db12", priorPub, 32));

    TrajectoryTastePrior verifiedPrior;
    TEST_ASSERT_TRUE(decodeEtp1(signedRaw.data(), signedRaw.size(), verifiedPrior, priorPub, true));
    TEST_ASSERT_TRUE(verifiedPrior.valid);
    TEST_ASSERT_TRUE(verifiedPrior.approved);
    TEST_ASSERT_TRUE(verifiedPrior.signatureVerified);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<std::uint32_t>(verifiedPrior.bucketCount));

    // Wrong key MUST fail verification.
    TrajectoryTastePrior rejected;
    TEST_ASSERT_FALSE(decodeEtp1(signedRaw.data(), signedRaw.size(), rejected, pub1, true));
    // Bit flip in signature MUST fail verification.
    std::vector<std::uint8_t> tamperedSig = signedRaw;
    tamperedSig.back() ^= 0x01u;
    TEST_ASSERT_FALSE(decodeEtp1(tamperedSig.data(), tamperedSig.size(), rejected, priorPub, true));
    // Unsigned ETP1 MUST fail when requireSignature == true.
    std::vector<std::uint8_t> unsignedBlob(signedRaw.begin(), signedRaw.begin() + 406);
    unsignedBlob[6] = 0; // clear ETP1_FLAG_SIGNED
    TEST_ASSERT_FALSE(decodeEtp1(unsignedBlob.data(), unsignedBlob.size(), rejected, priorPub, true));
    TEST_ASSERT_TRUE(decodeEtp1(unsignedBlob.data(), unsignedBlob.size(), rejected, nullptr, false));
    TEST_ASSERT_FALSE(rejected.signatureVerified);
}

static void test_vfe_predict_mean_and_rollout_scratch_parity() {
    CombinedHydraulicPredictor pred;
    std::vector<FeatureVec4> zRows;
    std::vector<float> yVals;
    for (int i = 0; i < 40; ++i) {
        const float v = 8.0f + 0.9f * static_cast<float>(i);
        const float p = 3.0f + 0.15f * static_cast<float>(i % 20);
        const float g = -1.0f + 0.1f * static_cast<float>(i % 10);
        zRows.push_back(buildHydraulicFeature(v, p, g, 18.5f));
        yVals.push_back(0.25f * std::sin(0.15f * static_cast<float>(i)) - 0.05f);
    }
    pred.residualGP().refreshFromHistory(zRows.data(), yVals.data(), zRows.size(), 0.25f);

    // 1. Fast O(M) predictMean(z) must match full predict(z, mean, var) across in-domain and OOD points.
    const std::array<FeatureVec4, 4> probes = {{
        buildHydraulicFeature(12.0f, 6.0f, 0.0f, 18.5f),
        buildHydraulicFeature(35.0f, 9.0f, -0.5f, 18.0f),
        buildHydraulicFeature(2.0f, 1.5f, +4.0f, 21.0f),
        buildHydraulicFeature(80.0f, 12.0f, -5.0f, 15.0f),
    }};
    for (const auto &z : probes) {
        float fullMean = 0.0f;
        float fullVar = 0.0f;
        pred.residualGP().predict(z, fullMean, fullVar);
        const float fastMean = pred.residualGP().predictMean(z);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, fullMean, fastMean);
    }

    // 2. Also verify updateFromShot keeps alphaW_ synchronized with core_.weights().
    pred.residualGP().updateFromShot(zRows.data(), yVals.data(), 10, 0.25f);
    for (const auto &z : probes) {
        float fullMean = 0.0f;
        float fullVar = 0.0f;
        pred.residualGP().predict(z, fullMean, fullVar);
        const float fastMean = pred.residualGP().predictMean(z);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, fullMean, fastMean);
    }

    // 3. rolloutWithScratch must produce bit-identical predictions to default rollout.
    HydraulicState st;
    st.elapsedS = 4.0f;
    st.pressureBar = 8.2f;
    st.pumpFlowMlS = 2.1f;
    st.beverageFlowGS = 1.6f;
    st.waterPumpedMl = 18.0f;
    st.weightG = 5.5f;
    st.pumpMode = PumpMode::PRESSURE;
    st.liveOffset = 0.15f;
    st.liveRate = 0.02f;
    st.liveCov00 = 0.04f;
    st.liveCov01 = 0.002f;
    st.liveCov11 = 0.01f;

    std::array<PumpMode, 16> modes;
    modes.fill(PumpMode::PRESSURE);
    std::array<float, 16> pTgt, qTgt;
    for (std::size_t i = 0; i < 16; ++i) {
        pTgt[i] = 9.0f - 0.15f * static_cast<float>(i);
        qTgt[i] = 0.0f;
    }

    RolloutOutput refOut{}, scratchOut{};
    RolloutScratch ws{};
    pred.rollout(st, modes.data(), pTgt.data(), qTgt.data(), 16, 0.0f, 18.5f, true, refOut);
    pred.rolloutWithScratch(st, modes.data(), pTgt.data(), qTgt.data(), 16, 0.0f, 18.5f, true, scratchOut, ws);
    TEST_ASSERT_EQUAL_UINT32(refOut.steps, scratchOut.steps);
    for (std::size_t i = 0; i < 16; ++i) {
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.pressureBar[i], scratchOut.pressureBar[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.pressureStdBar[i], scratchOut.pressureStdBar[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.beverageFlowGS[i], scratchOut.beverageFlowGS[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.beverageFlowStdGS[i], scratchOut.beverageFlowStdGS[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.weightG[i], scratchOut.weightG[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, refOut.weightStdG[i], scratchOut.weightStdG[i]);
    }

    // 4. Streaming two-pass bivariate quadrature preserves exact symmetry & normalization.
    std::array<double, 3> symProbs{};
    bool usedGibbs = true;
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.1, 0.1, 0.8, 0.35, 0.8, 1.2, 1.2, 0.12, 0.20, 7ULL, 256,
                                                           64, 2, symProbs, usedGibbs));
    TEST_ASSERT_FALSE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, symProbs[0] + symProbs[1] + symProbs[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, symProbs[0], symProbs[2]);
}

static void test_ed25519_sign_and_derive_rfc8032_and_python_parity() {
    struct RfcVector {
        const char *seedHex;
        const char *pubHex;
        const char *msgHex;
        const char *sigHex;
    };
    static constexpr RfcVector VECTORS[] = {
        // RFC 8032 Section 7.1 TV1 (empty message)
        {"9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60",
         "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a",
         "",
         "e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
         "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b"},
        // RFC 8032 Section 7.1 TV2 (1-byte 0x72)
        {"4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb",
         "3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c",
         "72",
         "92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
         "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00"},
        // RFC 8032 Section 7.1 TV3 (2-byte 0xaf82)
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

        // Flip 1 bit of signature -> verification must fail.
        sig[0] ^= 0x01u;
        TEST_ASSERT_FALSE(ed25519Verify(derivedPub, msgLen > 0 ? msg.data() : nullptr, msgLen, sig));
    }

    // Exact Python espresso_rl.domain.ed25519 ingest signing parity over "{timestamp}.{body}".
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

    // Invalid pointer / null checks fail closed.
    TEST_ASSERT_FALSE(ed25519DerivePublicKey(nullptr, pub1));
    TEST_ASSERT_FALSE(ed25519DerivePublicKey(seed1, nullptr));
    TEST_ASSERT_FALSE(ed25519Sign(nullptr, reinterpret_cast<const std::uint8_t *>(ingestMsg.data()), ingestMsg.size(),
                                  ingestSig));
    TEST_ASSERT_FALSE(ed25519Sign(seed1, nullptr, 5u, ingestSig));
}

static void test_community_upload_crypto_pseudonym_coarsen_and_pow_parity() {
    // FIPS 180-4 SHA-256 golden vectors.
    TEST_ASSERT_EQUAL_STRING("e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
                             sha256Hex("").c_str());
    TEST_ASSERT_EQUAL_STRING("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
                             sha256Hex("abc").c_str());

    // Exact byte-for-byte parity with Python upload_payloads.pseudonymize_upload_identifier.
    const std::string installId = "550e8400-e29b-41d4-a716-446655440000";
    const std::string psM = pseudonymizeUploadIdentifier(installId, "m", " gaggimate:AA_BB_CC_DD_EE_FF ");
    const std::string psB = pseudonymizeUploadIdentifier(installId, "b", "ethiopia-washed-2026");
    const std::string psG = pseudonymizeUploadIdentifier(installId, "g", "df64-gen2");
    TEST_ASSERT_EQUAL_STRING("ps_m_e8074d29c496c09df3d822bb", psM.c_str());
    TEST_ASSERT_EQUAL_STRING("ps_b_895d7ce86320b199034be78d", psB.c_str());
    TEST_ASSERT_EQUAL_STRING("ps_g_17ff4cfa706f42383f63b7f8", psG.c_str());
    // Idempotency & empty handling.
    TEST_ASSERT_EQUAL_STRING(psM.c_str(), pseudonymizeUploadIdentifier(installId, "m", psM).c_str());
    TEST_ASSERT_EQUAL_STRING("", pseudonymizeUploadIdentifier(installId, "m", "   ").c_str());

    // Timestamp coarsening parity (1-hour UTC bucket for >= 1_600_000_000; preserved below).
    TEST_ASSERT_EQUAL_INT64(1739998800LL, coarsenUploadTimestamp(1740001234LL));
    TEST_ASSERT_EQUAL_INT64(1739998800LL, coarsenUploadTimestamp(1739998800LL));
    TEST_ASSERT_EQUAL_INT64(12345LL, coarsenUploadTimestamp(12345LL));

    // Disallowed free-text field classification.
    TEST_ASSERT_TRUE(isDisallowedFreeTextField("profile_label"));
    TEST_ASSERT_TRUE(isDisallowedFreeTextField("final_phase_name"));
    TEST_ASSERT_TRUE(isDisallowedFreeTextField("reference_label"));
    TEST_ASSERT_TRUE(isDisallowedFreeTextField("reason"));
    TEST_ASSERT_TRUE(isDisallowedFreeTextField("apply_error"));
    TEST_ASSERT_FALSE(isDisallowedFreeTextField("shot_id"));
    TEST_ASSERT_FALSE(isDisallowedFreeTextField(nullptr));

    // Hashcash registration PoW parity with Python ed25519.solve_registration_pow (12-bit = "1459").
    const std::string pubHex = "d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a";
    std::string solvedNonce;
    TEST_ASSERT_TRUE(solveRegistrationPow(pubHex, 1740001234LL, solvedNonce, 12u, 200000u));
    TEST_ASSERT_EQUAL_STRING("1459", solvedNonce.c_str());
    TEST_ASSERT_TRUE(verifyRegistrationPow(pubHex, 1740001234LL, solvedNonce, 12u));
    TEST_ASSERT_FALSE(verifyRegistrationPow(pubHex, 1740001235LL, solvedNonce, 12u));
    TEST_ASSERT_FALSE(verifyRegistrationPow("not-hex", 1740001234LL, solvedNonce, 12u));

    // Cooperative yield callback aborts PoW search cleanly when signalled (e.g., brew/OTA started).
    struct AbortState {
        int calls = 0;
    };
    AbortState abortSt;
    auto abortAfter2 = [](void *ctx) -> bool {
        auto *st = static_cast<AbortState *>(ctx);
        st->calls += 1;
        return st->calls < 2;
    };
    std::string abortedNonce;
    TEST_ASSERT_FALSE(solveRegistrationPow(pubHex, 1740001234LL, abortedNonce, 20u, 500000u, abortAfter2, &abortSt, 64u));
    TEST_ASSERT_EQUAL_INT(2, abortSt.calls);
    TEST_ASSERT_TRUE(abortedNonce.empty());
}

static void test_shot_profile_resampling_bounds_and_invalid_inputs() {
    ResampledShotProfile out{};
    TEST_ASSERT_FALSE(resampleShotProfile100(nullptr, 10u, out));
    RawShotSamplePoint single{};
    single.elapsedMs = 250;
    single.pressureBar = 9.0f;
    single.targetPressureBar = 9.0f;
    single.pumpFlowMlS = 2.0f;
    single.targetFlowMlS = 2.5f;
    single.beverageFlowGS = 1.6f;
    single.weightG = 12.0f;
    single.temperatureC = 93.0f;
    single.targetTemperatureC = 93.0f;
    single.pumpTargetMode = 1;
    TEST_ASSERT_FALSE(resampleShotProfile100(&single, 0u, out));
    TEST_ASSERT_TRUE(resampleShotProfile100(&single, 1u, out));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.0f, out.channels[0][0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.0f, out.channels[0][99]);

    // Multi-sample linear interpolation + NaN/out-of-range clamping.
    std::vector<RawShotSamplePoint> seq(21);
    for (std::size_t i = 0; i < seq.size(); ++i) {
        seq[i].elapsedMs = static_cast<std::uint32_t>(i * 1000u);
        seq[i].pressureBar = (i == 5) ? std::numeric_limits<float>::quiet_NaN() : (i == 10 ? 25.0f : 9.0f);
        seq[i].targetPressureBar = 18.0f; // clamps to 15.0
        seq[i].pumpFlowMlS = -2.0f;       // clamps to 0.0
        seq[i].targetFlowMlS = 30.0f;     // clamps to 20.0
        seq[i].beverageFlowGS = 1.5f;
        seq[i].weightG = static_cast<float>(i) * 1.8f;
        seq[i].temperatureC = 93.2f;
        seq[i].targetTemperatureC = 93.0f;
        seq[i].pumpTargetMode = (i == 19) ? 9u : 1u; // invalid mode clamps to 0
    }
    TEST_ASSERT_TRUE(resampleShotProfile100(seq.data(), seq.size(), out));
    for (std::size_t i = 0; i < UPLOAD_RESAMPLED_POINTS; ++i) {
        TEST_ASSERT_TRUE(std::isfinite(out.channels[0][i]) && out.channels[0][i] >= 0.0f && out.channels[0][i] <= 20.0f);
        TEST_ASSERT_TRUE(std::isfinite(out.channels[1][i]) && out.channels[1][i] >= 0.0f && out.channels[1][i] <= 15.0f);
        TEST_ASSERT_TRUE(std::isfinite(out.channels[2][i]) && out.channels[2][i] >= 0.0f && out.channels[2][i] <= 20.0f);
        TEST_ASSERT_TRUE(std::isfinite(out.channels[3][i]) && out.channels[3][i] >= 0.0f && out.channels[3][i] <= 20.0f);
        TEST_ASSERT_TRUE(std::isfinite(out.channels[4][i]) && out.channels[4][i] >= -1.0f && out.channels[4][i] <= 1000.0f);
        TEST_ASSERT_TRUE(out.pumpTargetMode[i] <= 2u);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, out.channels[4][0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 36.0f, out.channels[4][99]);
}

// ---------------------------------------------------------------------------
// Group F — TasteGoal Canonical Hash, Hydraulic Residuals & End-to-End CPBO Pipeline
// ---------------------------------------------------------------------------

static void test_taste_goal_canonical_fingerprint_and_bucket_hash_python_parity(void) {
    // Balanced and empty custom goals always map to empty fingerprint / bucket 0.
    TEST_ASSERT_EQUAL_STRING("", canonicalTasteGoalFingerprint(true, {{"sweet", "high"}}).c_str());
    TEST_ASSERT_EQUAL_UINT64(0ULL, computeTasteGoalBucketHash(true, {{"sweet", "high"}}));
    TEST_ASSERT_EQUAL_STRING("", canonicalTasteGoalFingerprint(false, {}).c_str());
    TEST_ASSERT_EQUAL_UINT64(0ULL, computeTasteGoalBucketHash(false, {}));

    // Exact Python parity against TasteGoal.custom({"sweet": "high", "bitter": "low"}).
    static constexpr const char *kExpectedFp = "e1d83790ccc80adb03492a656ca28239f3a1a75c98eaf25e53f58ecd96797711";
    static constexpr std::uint64_t kExpectedHash = 10106887078826832742ULL;
    const std::string fp1 = canonicalTasteGoalFingerprint(false, {{"sweet", "high"}, {"bitter", "low"}});
    const std::string fp2 = canonicalTasteGoalFingerprint(false, {{"bitter", "low"}, {"sweet", "high"}});
    TEST_ASSERT_EQUAL_STRING(kExpectedFp, fp1.c_str());
    TEST_ASSERT_EQUAL_STRING(kExpectedFp, fp2.c_str());
    TEST_ASSERT_EQUAL_UINT64(kExpectedHash, computeTasteGoalBucketHash(false, {{"sweet", "high"}, {"bitter", "low"}}));
    TEST_ASSERT_EQUAL_UINT64(kExpectedHash, computeTasteGoalBucketHash(false, {{"bitter", "low"}, {"sweet", "high"}}));

    // Zero-trust rejection of unsafe/malformed keys and values.
    TEST_ASSERT_EQUAL_STRING("", canonicalTasteGoalFingerprint(false, {{"bad\"key", "high"}, {"", "low"}}).c_str());
    TEST_ASSERT_EQUAL_UINT64(0ULL, computeTasteGoalBucketHash(false, {{"Upper", "high"}}));
}

static void test_hydraulic_residual_extraction_filtering_and_bounds(void) {
    // Shared flow/grind/quantization helpers.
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

    // Hydraulic residual extraction filters invalid, extended-recording, and cup-removed ticks.
    HydraulicPhysicsConfig physCfg;
    std::vector<HydraulicShotSample> samples(6);
    // 0: preinfusion low pressure (< 1.5 bar) -> filtered
    samples[0] = {1.0f, 3.0f, 0.3f, 0.3f, 1.0f, 5.0f, 2.0f, 0.0f, true, 0u};
    // 1: valid active extraction tick -> included
    samples[1] = {9.0f, 2.2f, 1.8f, 1.7f, 10.0f, 22.0f, 9.0f, 0.0f, true, 0u};
    // 2: valid extreme-flow tick -> included with residual clamped to [-2, +2]
    samples[2] = {2.0f, 12.0f, 18.0f, 18.0f, 25.0f, 35.0f, 9.0f, 0.0f, true, 0u};
    // 3: cup removed (weight drops > 1.0 g below maxWeightSeen=25) -> filtered
    samples[3] = {9.0f, 2.0f, 1.5f, 1.5f, 2.0f, 40.0f, 9.0f, 0.0f, true, 0u};
    // 4: extended recording bit set -> filtered
    samples[4] = {9.0f, 2.0f, 1.5f, 1.5f, 30.0f, 45.0f, 9.0f, 0.0f, true, HYDRAULIC_EXTENDED_RECORDING_BIT};
    // 5: valve closed -> filtered
    samples[5] = {9.0f, 2.0f, 1.5f, 1.5f, 32.0f, 46.0f, 9.0f, 0.0f, false, 0u};

    std::vector<float> qPump(6), qBev(6), resid(6);
    std::vector<std::uint8_t> mask(6, 0);
    std::vector<FeatureVec4> feats(6);
    const std::size_t nValid = extractHydraulicShotResiduals(samples.data(), samples.size(), 0.0f, 18.0f, physCfg,
                                                             qPump.data(), qBev.data(), mask.data(), feats.data(),
                                                             resid.data());
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(nValid));
    TEST_ASSERT_EQUAL_UINT8(0u, mask[0]);
    TEST_ASSERT_EQUAL_UINT8(1u, mask[1]);
    TEST_ASSERT_EQUAL_UINT8(1u, mask[2]);
    TEST_ASSERT_EQUAL_UINT8(0u, mask[3]);
    TEST_ASSERT_EQUAL_UINT8(0u, mask[4]);
    TEST_ASSERT_EQUAL_UINT8(0u, mask[5]);
    TEST_ASSERT_TRUE(std::isfinite(resid[0]) && resid[0] >= -2.0f && resid[0] <= 2.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, resid[1]); // clamped upper bound

    // Invalid inputs return 0 safely.
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<uint32_t>(extractHydraulicShotResiduals(
                                     nullptr, 4, 0.0f, 18.0f, physCfg, nullptr, nullptr, nullptr, nullptr, nullptr)));
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<uint32_t>(extractHydraulicShotResiduals(
                                     samples.data(), samples.size(), 0.0f, 0.0f, physCfg, nullptr, nullptr, nullptr,
                                     nullptr, nullptr)));
}

static void test_onboard_cpbo_pipeline_end_to_end_modes_bounds_and_cancellation(void) {
    CpboRecipeDomain domain;
    domain.grindRadiusSteps = 10.0;
    domain.doseMinG = 14.0;
    domain.doseMaxG = 22.0;
    domain.targetOutputMinG = 20.0;
    domain.targetOutputMaxG = 60.0;

    // 1. Invalid inputs rejected cleanly.
    CpboStepInput badIn;
    CpboStepResult out;
    TEST_ASSERT_FALSE(runOnBoardCpboStep(badIn, out));

    // 2. RecipeOnly (3D) end-to-end step preserves safety bounds & step quantization.
    std::vector<CpboObservedPoint> pts3(3);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, 0.0, 18.0, 36.0, 35.8,
                                            {0.0f, 0.0f, 0.0f}, pts3[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, +2.0, 18.5, 38.0, 38.1,
                                            {0.0f, 0.0f, 0.0f}, pts3[1]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, -2.0, 17.5, 34.0, 34.0,
                                            {0.0f, 0.0f, 0.0f}, pts3[2]));
    const std::array<ComparisonPair, 2> comps = {{{1u, 0u, PreferenceLabel::NEW_BETTER},
                                                  {2u, 1u, PreferenceLabel::ANCHOR_BETTER}}};

    CpboStepInput inRecipe;
    inRecipe.mode = OnBoardOpt::ControlMode::RecipeOnly;
    inRecipe.domain = domain;
    inRecipe.points = pts3.data();
    inRecipe.pointCount = pts3.size();
    inRecipe.comparisons = comps.data();
    inRecipe.comparisonCount = comps.size();
    inRecipe.anchorIndex = 1u;
    inRecipe.trustRegion.center = {pts3[1].normX[0], pts3[1].normX[1], pts3[1].normX[2]};
    inRecipe.trustRegion.length = 0.25;
    inRecipe.gpConfig.maxOuterIters = 15;
    inRecipe.mesConfig.posteriorMaxFunctionSamples = 64;
    inRecipe.mesConfig.gumbelMaximumSamples = 256;
    inRecipe.mesConfig.maximumValueBins = 6;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(inRecipe, out));
    TEST_ASSERT_TRUE(out.valid && !out.cancelled);
    TEST_ASSERT_FALSE(out.hasSplineDelta);
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps && out.nextGrindRel <= domain.grindRadiusSteps);
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG && out.nextDoseG <= domain.doseMaxG);
    TEST_ASSERT_TRUE(out.nextYieldG >= domain.targetOutputMinG && out.nextYieldG <= domain.targetOutputMaxG);
    TEST_ASSERT_TRUE(out.confidence >= 0.0 && out.confidence <= 1.0);
    // Exact 0.5-step grind and 0.1g dose quantization.
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextGrindRel * 2.0) / 2.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextDoseG * 10.0) / 10.0, out.nextDoseG);

    // 3. SplineOnly (3D) locks recipe to anchor and emits valid bounded 3-knot B-spline delta.
    std::vector<CpboObservedPoint> ptsSpline(2);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::SplineOnly, domain, 1.0, 18.0, 36.0, 36.0,
                                            {0.0f, 0.0f, 0.0f}, ptsSpline[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::SplineOnly, domain, 1.0, 18.0, 36.0, 36.0,
                                            {-0.15f, 0.15f, -0.25f}, ptsSpline[1]));
    const std::array<ComparisonPair, 1> compsSpline = {{{1u, 0u, PreferenceLabel::NEW_BETTER}}};
    CpboStepInput inSpline = inRecipe;
    inSpline.mode = OnBoardOpt::ControlMode::SplineOnly;
    inSpline.points = ptsSpline.data();
    inSpline.pointCount = ptsSpline.size();
    inSpline.comparisons = compsSpline.data();
    inSpline.comparisonCount = compsSpline.size();
    inSpline.anchorIndex = 1u;
    inSpline.trustRegion.center = {ptsSpline[1].normX[0], ptsSpline[1].normX[1], ptsSpline[1].normX[2]};
    TEST_ASSERT_TRUE(runOnBoardCpboStep(inSpline, out));
    TEST_ASSERT_TRUE(out.valid && out.hasSplineDelta);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, out.nextGrindDeltaFromAnchor);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 18.0, out.nextDoseG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 36.0, out.nextYieldG);

    // 4. Joint6D (6D) with hydraulic predictor + approved TrajectoryTastePrior end-to-end.
    CombinedHydraulicPredictor pred;
    TrajectoryTastePrior prior;
    prior.valid = true;
    prior.approved = true;
    prior.decayComparisons = 4.0f;
    prior.featureMean.fill(0.0f);
    prior.featureScale.fill(1.0f);
    prior.bucketCount = 1u;
    prior.buckets[0].goalHash = 0ULL;
    prior.buckets[0].priorScale = 0.25f;
    prior.buckets[0].confidence = 0.8f;
    prior.buckets[0].linearWeights[2] = 0.2f; // mild preference for non-channeled extraction time

    std::vector<CpboObservedPoint> pts6(2);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::Joint6D, domain, 0.0, 18.0, 36.0, 36.0,
                                            {0.0f, 0.0f, 0.0f}, pts6[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::Joint6D, domain, +1.5, 18.5, 37.0, 37.0,
                                            {-0.15f, 0.15f, -0.25f}, pts6[1]));
    pts6[0].hasTrajectoryFeatures = predictCandidateTrajectoryFeatures(pred, 0.0f, 18.0f, 36.0f, {0.0f, 0.0f, 0.0f},
                                                                       9.0f, 5.5f, 93.0f, pts6[0].trajFeatures);
    pts6[1].hasTrajectoryFeatures = predictCandidateTrajectoryFeatures(pred, 1.5f, 18.5f, 37.0f, {-0.15f, 0.15f, -0.25f},
                                                                       9.0f, 5.5f, 93.0f, pts6[1].trajFeatures);
    CpboStepInput inJoint = inSpline;
    inJoint.mode = OnBoardOpt::ControlMode::Joint6D;
    inJoint.points = pts6.data();
    inJoint.pointCount = pts6.size();
    inJoint.trustRegion.center.assign(pts6[1].normX.begin(), pts6[1].normX.end());
    inJoint.communityPrior = &prior;
    inJoint.hydraulicPredictor = &pred;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(inJoint, out));
    TEST_ASSERT_TRUE(out.valid && out.hasSplineDelta);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG && out.nextDoseG <= domain.doseMaxG);

    // 5. Cooperative cancellation aborts immediately without emitting a recommendation.
    auto abortNow = [](void *) -> bool { return false; };
    TEST_ASSERT_FALSE(runOnBoardCpboStep(inRecipe, out, abortNow, nullptr));
    TEST_ASSERT_TRUE(out.cancelled && !out.valid);
}

static void test_fast_vfe_tick_mean_and_qr_cache_exact_parity(void) {
    // 1. Empty / Shot #1 state: zero-weight short-circuit must return exact 0.0f.
    FixedBasisVfeNystromGP gp;
    TEST_ASSERT_FALSE(gp.hasNonZeroWeights());
    ResidualGpTickContext tickCtx;
    gp.prepareTickMeanContext(0.0f, 18.0f, tickCtx);
    TEST_ASSERT_FALSE(tickCtx.active);
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(tickCtx.count));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, FixedBasisVfeNystromGP::predictMeanFast(22.0f, 8.5f, tickCtx));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, gp.predictMean(buildHydraulicFeature(22.0f, 8.5f, 0.0f, 18.0f)));

    // 2. Train with well-separated observations across (V, P, grind, dose) so Pivoted Cholesky expands
    //    well past the 16-pt scaffold, and verify exact parity between predictMeanFast, predictMean, and predict.
    std::vector<FeatureVec4> zRows;
    std::vector<float> yVals;
    zRows.reserve(128);
    yVals.reserve(128);
    for (int i = 0; i < 128; ++i) {
        const float v = 4.0f + 1.1f * static_cast<float>((i * 7) % 90);
        const float p = 1.5f + 1.3f * static_cast<float>((i * 3) % 10);
        const float g = -9.0f + 2.0f * static_cast<float>((i * 5) % 10);
        const float d = 13.0f + 1.5f * static_cast<float>((i * 11) % 9);
        zRows.push_back(buildHydraulicFeature(v, p, g, d));
        yVals.push_back(0.28f * std::sin(0.09f * v) - 0.04f * (p - 6.0f) + 0.06f * g);
    }
    gp.refreshFromHistory(zRows.data(), yVals.data(), zRows.size(), 0.25f);
    TEST_ASSERT_TRUE(gp.hasNonZeroWeights());
    TEST_ASSERT_TRUE(gp.basisSize() >= 40u && gp.basisSize() <= MAX_NYSTROM_BASIS);

    for (float g : {-1.5f, 0.0f, 2.0f}) {
        for (float d : {17.5f, 18.5f}) {
            gp.prepareTickMeanContext(g, d, tickCtx);
            TEST_ASSERT_TRUE(tickCtx.active);
            TEST_ASSERT_TRUE(tickCtx.count > 0u);
            for (float v : {8.0f, 20.0f, 36.0f, 52.0f}) {
                for (float p : {3.0f, 6.0f, 9.0f}) {
                    const FeatureVec4 z = buildHydraulicFeature(v, p, g, d);
                    const float fastMean = FixedBasisVfeNystromGP::predictMeanFast(v, p, tickCtx);
                    const float refMean = gp.predictMean(z);
                    float fullMean = 0.0f;
                    float fullVar = 0.0f;
                    gp.predict(z, fullMean, fullVar);
                    TEST_ASSERT_FLOAT_WITHIN(1e-5f, refMean, fastMean);
                    TEST_ASSERT_FLOAT_WITHIN(2e-4f, fullMean, fastMean);
                    TEST_ASSERT_TRUE(std::isfinite(fullVar) && fullVar > 0.0f);
                }
            }
        }
    }

    // 3. Invalid inputs to prepareTickMeanContext safely deactivate context.
    gp.prepareTickMeanContext(std::numeric_limits<float>::quiet_NaN(), 18.0f, tickCtx);
    TEST_ASSERT_FALSE(tickCtx.active);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, FixedBasisVfeNystromGP::predictMeanFast(20.0f, 8.0f, tickCtx));

    // 4. SquareRootBayesianLinearF32 cached vs uncached solve parity.
    SquareRootBayesianLinearF32 qr(8, 0.95f);
    const float phi[8] = {0.4f, -0.2f, 0.7f, 0.1f, -0.5f, 0.3f, 0.2f, -0.1f};
    qr.updateRow(phi, 0.6f, 2.0f);
    float mUnsolved = 0.0f, vUnsolved = 0.0f;
    qr.predict(phi, mUnsolved, vUnsolved);
    qr.solveWeights();
    float mSolved = 0.0f, vSolved = 0.0f;
    qr.predict(phi, mSolved, vSolved);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, vUnsolved, vSolved);
    TEST_ASSERT_TRUE(std::isfinite(mSolved) && vSolved > 0.0f && vSolved < 1.0f);
}

static void test_fast_mpc_tick_rollout_parity_bounds_and_invalid_inputs(void) {
    CombinedHydraulicPredictor pred;
    std::vector<FeatureVec4> zRows;
    std::vector<float> yVals;
    for (int i = 0; i < 80; ++i) {
        const float v = 6.0f + 0.6f * static_cast<float>(i % 45);
        const float p = 3.0f + 0.7f * static_cast<float>(i % 9);
        zRows.push_back(buildHydraulicFeature(v, p, 0.5f, 18.0f));
        yVals.push_back(0.22f * std::cos(0.08f * v) - 0.03f * (p - 7.0f));
    }
    pred.residualGP().refreshFromHistory(zRows.data(), yVals.data(), zRows.size(), 0.30f);

    // Feed live observations so Matérn-3/2 Kalman filter has non-zero offset & rate.
    pred.resetShot();
    for (int k = 0; k < 6; ++k) {
        pred.observeTick(8.5f, 2.1f + 0.15f * static_cast<float>(k), 14.0f + 1.5f * static_cast<float>(k), 0.5f, 18.0f,
                         true);
    }

    HydraulicState st;
    st.elapsedS = 10.0f;
    st.pressureBar = 8.5f;
    st.pumpFlowMlS = 2.6f;
    st.beverageFlowGS = 2.6f;
    st.waterPumpedMl = 24.0f;
    st.weightG = 12.0f;
    st.pumpMode = PumpMode::PRESSURE;
    st.liveOffset = pred.liveFilter().offset();
    st.liveRate = pred.liveFilter().rate();
    st.liveCov00 = pred.liveFilter().cov00();
    st.liveCov01 = pred.liveFilter().cov01();
    st.liveCov11 = pred.liveFilter().cov11();

    constexpr std::size_t H = 16;
    std::array<PumpMode, H> modes{};
    modes.fill(PumpMode::PRESSURE);
    std::array<float, H> baseP{}, baseQ{}, candP{};
    baseP.fill(8.5f);
    baseQ.fill(0.0f);
    for (std::size_t i = 0; i < H; ++i) {
        candP[i] = 8.5f - 2.0f * (static_cast<float>(i) / static_cast<float>(H - 1));
    }

    MpcTickContext tickCtx;
    RolloutScratch ws;
    RolloutOutput exactOut, fastOut;
    pred.prepareMpcTick(st, modes.data(), baseP.data(), baseQ.data(), H, 0.5f, 18.0f, tickCtx);
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(H), static_cast<std::uint32_t>(tickCtx.steps));

    // Mean trajectory on perturbed candidate must match exact rolloutWithScratch tightly; std envelope stays close.
    pred.rolloutWithScratch(st, modes.data(), candP.data(), baseQ.data(), H, 0.5f, 18.0f, true, exactOut, ws);
    pred.rolloutMpcFast(st, modes.data(), candP.data(), baseQ.data(), tickCtx, fastOut, ws);
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(H), static_cast<std::uint32_t>(fastOut.steps));
    for (std::size_t i = 0; i < H; ++i) {
        TEST_ASSERT_FLOAT_WITHIN(5e-4f, exactOut.pressureBar[i], fastOut.pressureBar[i]);
        TEST_ASSERT_FLOAT_WITHIN(5e-4f, exactOut.beverageFlowGS[i], fastOut.beverageFlowGS[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, exactOut.weightG[i], fastOut.weightG[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.08f, exactOut.pressureStdBar[i], fastOut.pressureStdBar[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.08f, exactOut.beverageFlowStdGS[i], fastOut.beverageFlowStdGS[i]);
    }

    // Invalid inputs & boundary horizon clamping.
    MpcTickContext badCtx;
    pred.prepareMpcTick(st, nullptr, baseP.data(), baseQ.data(), H, 0.5f, 18.0f, badCtx);
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(badCtx.steps));
    pred.prepareMpcTick(st, modes.data(), baseP.data(), baseQ.data(), 0, 0.5f, 18.0f, badCtx);
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(badCtx.steps));
    HydraulicState nanSt = st;
    nanSt.pressureBar = std::numeric_limits<float>::quiet_NaN();
    pred.prepareMpcTick(nanSt, modes.data(), baseP.data(), baseQ.data(), H, 0.5f, 18.0f, badCtx);
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(badCtx.steps));
    pred.rolloutMpcFast(st, modes.data(), candP.data(), baseQ.data(), badCtx, fastOut, ws);
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(fastOut.steps));

    // End-to-end CEM-MPC with fast tick path still enforces hard corridors and rescues channeling surge.
    HydraulicControlEnvelope env;
    CemGpMpcConfig cfg;
    cfg.horizonSteps = 16;
    cfg.candidateCount = 24;
    cfg.cemIterations = 2;
    CemGpMpcController mpc(pred, env, SplineTrajectoryBasis{3, 1.0f}, cfg);
    std::array<float, H> refFlow{};
    refFlow.fill(1.8f);
    const std::array<float, 3> zeroSpline{0.0f, 0.0f, 0.0f};
    st.liveOffset = 0.75f; // severe channeling surge
    st.liveRate = 0.10f;
    const ControlCommand cmd = mpc.computeCommand(st, modes.data(), baseP.data(), baseQ.data(), refFlow.data(), H,
                                                  zeroSpline.data(), zeroSpline.size(), 0.5f, 18.0f, 36.0f, true);
    TEST_ASSERT_FALSE(cmd.fallbackUsed);
    TEST_ASSERT_TRUE(cmd.pressureTargetBar < baseP[0] - 0.1f);
    TEST_ASSERT_TRUE(cmd.pressureTargetBar >= baseP[0] - env.maxBasePressureDeltaBar - 1e-4f);
    TEST_ASSERT_TRUE(cmd.pressureTargetBar <= env.maxPressureBar);
}

static void test_propose_initial_cpbo_exploration_all_modes_prior_and_bounds(void) {
    CpboRecipeDomain domain;
    domain.grindRadiusSteps = 10.0;
    domain.doseMinG = 14.0;
    domain.doseMaxG = 22.0;
    domain.targetOutputMinG = 20.0;
    domain.targetOutputMaxG = 60.0;

    CpboObservedPoint shot1;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, 0.0, 18.0, 36.0, 36.2,
                                            {0.0f, 0.0f, 0.0f}, shot1));

    // 1. RecipeOnly without prior (higher_is_finer) -> gentle +1.0 step finer probe, no spline.
    InitialCpboExplorationInput in;
    in.mode = OnBoardOpt::ControlMode::RecipeOnly;
    in.domain = domain;
    in.baselinePoint = shot1;
    in.higherIsCoarser = false;
    InitialCpboExplorationResult out;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(out.usedCommunityPrior);
    TEST_ASSERT_FALSE(out.hasSplineDelta);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 18.0, out.nextDoseG);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 36.0, out.nextYieldG);

    // 2. RecipeOnly with higher_is_coarser -> gentle -1.0 step (finer direction on dial).
    in.higherIsCoarser = true;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindDeltaFromBaseline);

    // 3. Domain-edge boundary: baseline already at +10.0 finer edge -> steps coarser (+9.0) inside domain.
    CpboObservedPoint edgeShot;
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, 10.0, 18.0, 36.0, 36.0,
                                            {0.0f, 0.0f, 0.0f}, edgeShot));
    in.higherIsCoarser = false;
    in.baselinePoint = edgeShot;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 9.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, -1.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps && out.nextGrindRel <= domain.grindRadiusSteps);

    // 4. SplineOnly without prior -> locks recipe to baseline and emits INITIAL_EXPLORATION_SPLINE_GS.
    in.mode = OnBoardOpt::ControlMode::SplineOnly;
    in.baselinePoint = shot1;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.hasSplineDelta);
    TEST_ASSERT_FALSE(out.usedCommunityPrior);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, OnBoardOpt::INITIAL_EXPLORATION_SPLINE_GS[0], out.nextSplineDelta[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, OnBoardOpt::INITIAL_EXPLORATION_SPLINE_GS[1], out.nextSplineDelta[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, OnBoardOpt::INITIAL_EXPLORATION_SPLINE_GS[2], out.nextSplineDelta[2]);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));

    // 5. Joint6D without prior -> emits both gentle recipe probe and bounded spline warp.
    in.mode = OnBoardOpt::ControlMode::Joint6D;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.hasSplineDelta);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, out.nextGrindDeltaFromBaseline);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));

    // 6. ETP1 community prior gate: unapproved prior ignored; approved prior steers selection across all 3 modes.
    CombinedHydraulicPredictor pred;
    TrajectoryTastePrior prior;
    prior.valid = true;
    prior.approved = false; // unapproved must be ignored!
    prior.decayComparisons = 4.0f;
    prior.featureMean.fill(0.0f);
    prior.featureScale.fill(1.0f);
    prior.bucketCount = 1u;
    prior.buckets[0].goalHash = 0ULL;
    prior.buckets[0].priorScale = 0.35f;
    prior.buckets[0].confidence = 0.85f;
    prior.buckets[0].linearWeights[0] = 2.0f; // favor higher yield / ratio

    in.mode = OnBoardOpt::ControlMode::RecipeOnly;
    in.communityPrior = &prior;
    in.hydraulicPredictor = &pred;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_FALSE(out.usedCommunityPrior);

    prior.approved = true;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedCommunityPrior);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.55, out.confidence);
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps && out.nextGrindRel <= domain.grindRadiusSteps);
    TEST_ASSERT_TRUE(out.nextYieldG >= domain.targetOutputMinG && out.nextYieldG <= domain.targetOutputMaxG);

    in.mode = OnBoardOpt::ControlMode::SplineOnly;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedCommunityPrior && out.hasSplineDelta);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));

    in.mode = OnBoardOpt::ControlMode::Joint6D;
    TEST_ASSERT_TRUE(proposeInitialCpboExploration(in, out));
    TEST_ASSERT_TRUE(out.valid && out.usedCommunityPrior && out.hasSplineDelta);
    TEST_ASSERT_TRUE(OnBoardOpt::isValidSplineDelta(out.nextSplineDelta));

    // 7. Zero-trust rejection of invalid inputs & out-of-envelope baseline jumps.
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
    bad.mode = OnBoardOpt::ControlMode::RecipeOnly;
    bad.baselinePoint.grindSteps = 45.0; // would require >20 step jump to enter [-10, +10]
    TEST_ASSERT_FALSE(proposeInitialCpboExploration(bad, out));
}

static void test_cpbo_identical_points_tie_and_mes_fpu32_parity() {
    // 1. Live hardware repro: two identical recipe shots with a TIE comparison ("No noticeable difference").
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
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, -1.0, 20.8, 48.4, 47.5,
                                            {0.0f, 0.0f, 0.0f}, pts[0]));
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::RecipeOnly, domain, -1.0, 20.8, 48.4, 47.5,
                                            {0.0f, 0.0f, 0.0f}, pts[1]));
    ComparisonPair cmp{1u, 0u, PreferenceLabel::TIE};
    Level1TrustRegionState tr;
    tr.center.assign(pts[0].normX.begin(), pts[0].normX.begin() + 3);
    tr.length = 0.20;
    Level1TrustRegionState nextTr;
    std::vector<double> newCenter(pts[1].normX.begin(), pts[1].normX.begin() + 3);
    TEST_ASSERT_TRUE(updateLevel1TrustRegion(tr, PreferenceLabel::TIE, newCenter, TrustRegionConfig{}, nextTr));

    CpboStepInput in;
    in.mode = OnBoardOpt::ControlMode::RecipeOnly;
    in.domain = domain;
    in.points = pts;
    in.pointCount = 2;
    in.comparisons = &cmp;
    in.comparisonCount = 1;
    in.anchorIndex = 0;
    in.trustRegion = nextTr;
    in.gpConfig.maxOuterIters = 35;
    in.mesConfig.posteriorMaxFunctionSamples = 256;
    in.mesConfig.gumbelMaximumSamples = 1000;
    in.mesConfig.maximumValueBins = 8;
    in.mesSeed = 18ULL;

    CpboStepResult out;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(in, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FALSE(out.cancelled);
    TEST_ASSERT_TRUE(std::isfinite(out.nextGrindRel) && std::isfinite(out.nextDoseG) && std::isfinite(out.nextYieldG));
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps - 1e-9 &&
                     out.nextGrindRel <= domain.grindRadiusSteps + 1e-9);
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG - 1e-9 && out.nextDoseG <= domain.doseMaxG + 1e-9);
    TEST_ASSERT_TRUE(out.nextYieldG >= domain.targetOutputMinG - 1e-9 &&
                     out.nextYieldG <= domain.targetOutputMaxG + 1e-9);
    TEST_ASSERT_TRUE(out.confidence >= 0.0 && out.confidence <= 1.0);
    const bool moved = (std::fabs(out.nextGrindDeltaFromAnchor) > 1e-6) ||
                       (std::fabs(out.nextDoseG - pts[0].doseG) > 1e-6) ||
                       (std::fabs(out.nextYieldG - pts[0].targetYieldG) > 1e-6);
    TEST_ASSERT_TRUE(moved);

    // 2. Hardware-FPU MES quadrature boundary checks: tiny gamma (no cancellation), strong asymmetry, swap symmetry, invalid inputs.
    std::array<double, 3> pA{}, pB{};
    bool usedGibbs = true;
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.3, -0.2, 0.7, 0.25, 0.8, 1.5, 1.5, 1e-4, 0.20, 11ULL, 256,
                                                           64, 2, pA, usedGibbs));
    TEST_ASSERT_FALSE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, pA[0] + pA[1] + pA[2]);
    TEST_ASSERT_TRUE(pA[1] > 0.0 && pA[1] < 0.05);

    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(4.0, -4.0, 0.5, 0.1, 0.5, 8.0, 8.0, 0.10, 0.20, 12ULL, 256,
                                                           64, 2, pA, usedGibbs));
    TEST_ASSERT_FALSE(usedGibbs);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1.0, pA[0] + pA[1] + pA[2]);
    TEST_ASSERT_TRUE(pA[0] > 0.99 && pA[2] < 1e-4);

    // Swap symmetry: swapping (meanX, covXX, upperX) <-> (meanA, covAA, upperA) swaps pNew <-> pAnc.
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.4, -0.3, 0.9, 0.35, 0.9, 1.1, 1.1, 0.15, 0.20, 13ULL, 256,
                                                           64, 2, pA, usedGibbs));
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(-0.3, 0.4, 0.9, 0.35, 0.9, 1.1, 1.1, 0.15, 0.20, 13ULL, 256,
                                                           64, 2, pB, usedGibbs));
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[0], pB[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[1], pB[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[2], pB[0]);

    // Invalid inputs rejected.
    TEST_ASSERT_FALSE(conditionalJndProbsBivariateTruncated(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0, 0.0,
                                                            1.0, 1.0, 1.0, 0.1, 0.2, 1ULL, 64, 16, 1, pA, usedGibbs));
    TEST_ASSERT_FALSE(
        conditionalJndProbsBivariateTruncated(0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.0, 1ULL, 64, 16, 1, pA, usedGibbs));
}

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    // Group A — HydraulicWorldModel
    RUN_TEST(test_givens_qr_stability_and_forgetting);
    RUN_TEST(test_vfe_nystrom_ood_variance_and_duplicate_anchors);
    RUN_TEST(test_matern32_kf_psd_and_channeling_ramp);
    RUN_TEST(test_unified_ode_pressure_and_flow_modes);
    RUN_TEST(test_unified_ode_secondary_flow_and_pressure_caps);
    // Group B — Level 1 Spline Basis, Safety Envelope & CEM GP-MPC
    RUN_TEST(test_spline_basis_partition_of_unity_and_clamping);
    RUN_TEST(test_control_envelope_corridor_slew_and_invalid_inputs);
    RUN_TEST(test_mpc_activation_guard_and_zero_trust_fallbacks);
    RUN_TEST(test_mpc_closed_loop_channeling_rescue_pressure_and_flow);
    RUN_TEST(test_nominal_reference_tracks_cremina_and_turbo_without_fighting);
    RUN_TEST(test_mpc_mode_switch_preserves_future_phase_secondary_caps);
    RUN_TEST(test_nominal_baseline_policy_prevents_inner_outer_fighting);
    // Group C — EmbeddedCpbo & Golden Fixture v1 Parity
    RUN_TEST(test_scalar_math_ndtr_logndtr_ndtri_tails);
    RUN_TEST(test_phi0_and_robust_scaler);
    RUN_TEST(test_envelope_theorem_analytic_gradients_vs_fd);
    RUN_TEST(test_cpbo_golden_fixture_v1_exact_parity);
    RUN_TEST(test_mes_quadrature_and_robert_gibbs_far_tail);
    RUN_TEST(test_cpbo_cooperative_yield_cancellation_and_invalid_inputs);
    RUN_TEST(test_level1_trust_region_6d_dynamics);
    // Group D — Community J_taste Trajectory Prior (ETP1 Parity + Ed25519 + Local Override)
    RUN_TEST(test_trajectory_prior_golden_etp1_parity_and_local_override);
    RUN_TEST(test_ed25519_rfc8032_and_signed_etp1_verification);
    RUN_TEST(test_vfe_predict_mean_and_rollout_scratch_parity);
    // Group E — On-Board Direct Community Upload Crypto, Edge Minimization, PoW & Resampling
    RUN_TEST(test_ed25519_sign_and_derive_rfc8032_and_python_parity);
    RUN_TEST(test_community_upload_crypto_pseudonym_coarsen_and_pow_parity);
    RUN_TEST(test_shot_profile_resampling_bounds_and_invalid_inputs);
    // Group F — TasteGoal Canonical Hash, Hydraulic Residuals & End-to-End CPBO Pipeline
    RUN_TEST(test_taste_goal_canonical_fingerprint_and_bucket_hash_python_parity);
    RUN_TEST(test_hydraulic_residual_extraction_filtering_and_bounds);
    RUN_TEST(test_onboard_cpbo_pipeline_end_to_end_modes_bounds_and_cancellation);
    RUN_TEST(test_fast_vfe_tick_mean_and_qr_cache_exact_parity);
    RUN_TEST(test_fast_mpc_tick_rollout_parity_bounds_and_invalid_inputs);
    RUN_TEST(test_propose_initial_cpbo_exploration_all_modes_prior_and_bounds);
    RUN_TEST(test_cpbo_identical_points_tie_and_mes_fpu32_parity);
    return UNITY_END();
}
