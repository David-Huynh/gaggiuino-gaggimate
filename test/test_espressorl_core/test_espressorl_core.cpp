// Unit & golden-parity tests for portable C++17 lib/EspressoRLCore.
// Host-side, zero ESP32/Arduino/WiFi runtime.
//
// Groups:
//   A — HydraulicControlEnvelope & Monotonic Shot-1 Hydraulic Prior (CpboHydraulicPrior + PiBO + Step Caps)
//   C — EmbeddedCpbo (Gauss-Hermite VI, Envelope-Theorem grads, Golden Fixture v1 parity, MES, Trust Region)
//   D — Local Preference Override & RFC 8032 Ed25519 Verification
//   E — On-Board Direct Community Upload Crypto, Edge Minimization, PoW & Shot Resampling
//   F — Shared Helpers, 2D Adaptive RL & 3D Static CPBO Pipeline, Shot-1 Exploration & TIE Parity

#include <unity.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numeric>
#include <vector>

// Direct-include EspressoRLCore pure-STL TUs (standard PlatformIO native Unity pattern).
#include "CommunityUploadCrypto.cpp"
#include "CpboHydraulicPrior.cpp"
#include "Ed25519Verify.cpp"
#include "EmbeddedCpbo.cpp"
#include "HydraulicControl.h"
#include "NeubayActorRuntime.cpp"
#include "OnBoardCpboPipeline.cpp"
#include "OnBoardOptimizationMode.h"
#include "OnBoardStateCodec.h"
#include "PreferenceH3Encoder.cpp"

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
// Group A — HydraulicControlEnvelope & Shot-1 Monotonic Hydraulic Prior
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

static void test_monotonic_hydraulic_prior_darcy_channeling_and_step_cap() {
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

    // 3. Shot-1 (n = 1) conjugate Bayesian linear model works immediately with strict positive monotonicity.
    HydraulicPriorConfig hCfg{};
    ConductanceObservation shot1{0.0, 18.0, 0.55}; // choked relative to SOUP target
    MonotonicConductanceModel model1;
    TEST_ASSERT_TRUE(MonotonicConductanceModel::fit(&shot1, 1, hCfg, model1));
    TEST_ASSERT_TRUE(model1.valid);
    TEST_ASSERT_TRUE(model1.slopeA >= hCfg.minGrinderSlope);
    TEST_ASSERT_EQUAL_UINT32(1u, static_cast<uint32_t>(model1.distinctGrindCount));

    // For SOUP target, coarser (+4) MUST have strictly higher log-prior than current (0) or finer (-4).
    const double lpSoupCoarser = model1.priorLogWeight(+4.0, 18.0, tSoup, 0, hCfg);
    const double lpSoupSame = model1.priorLogWeight(0.0, 18.0, tSoup, 0, hCfg);
    const double lpSoupFiner = model1.priorLogWeight(-4.0, 18.0, tSoup, 0, hCfg);
    TEST_ASSERT_TRUE(lpSoupCoarser > lpSoupSame);
    TEST_ASSERT_TRUE(lpSoupSame > lpSoupFiner);

    // For Classic target with a gushing shot (G = 2.2), finer (-4) MUST beat coarser (+4).
    ConductanceObservation gushing{0.0, 18.0, 2.2};
    MonotonicConductanceModel modelGush;
    TEST_ASSERT_TRUE(MonotonicConductanceModel::fit(&gushing, 1, hCfg, modelGush));
    TEST_ASSERT_TRUE(modelGush.priorLogWeight(-4.0, 18.0, tClassic, 0, hCfg) >
                     modelGush.priorLogWeight(+4.0, 18.0, tClassic, 0, hCfg));

    // Quadratic comparison decay: local comparisons decay hydraulic prior smoothly toward 0.
    const double lp0 = model1.priorLogWeight(+4.0, 18.0, tSoup, 0, hCfg) -
                       model1.priorLogWeight(-4.0, 18.0, tSoup, 0, hCfg);
    const double lp8 = model1.priorLogWeight(+4.0, 18.0, tSoup, 8, hCfg) -
                       model1.priorLogWeight(-4.0, 18.0, tSoup, 8, hCfg);
    TEST_ASSERT_TRUE(lp0 > 0.0 && lp8 > 0.0 && lp8 < lp0 * 0.15);

    // 4. Pathological channeling inversion (finer shot channels faster than coarser shot) clamps slopeA >= floor.
    const ConductanceObservation channelingPair[2] = {
        {0.0, 18.0, 1.8},  // finer shot channeled!
        {+4.0, 18.0, 0.7}, // coarser shot ran cleaner!
    };
    MonotonicConductanceModel modelChan;
    TEST_ASSERT_TRUE(MonotonicConductanceModel::fit(channelingPair, 2, hCfg, modelChan));
    TEST_ASSERT_TRUE(modelChan.slopeA >= hCfg.minGrinderSlope - 1e-12);
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<uint32_t>(modelChan.distinctGrindCount));

    // 5. Per-shot physical step caps: +/- 4 steps uncalibrated, +/- 8 steps calibrated on wide +/- 25 step domain.
    std::vector<double> lo = {0.0, 0.0, 0.0};
    std::vector<double> hi = {1.0, 1.0, 1.0};
    const std::vector<double> anchor = {0.5, 0.5, 0.5};
    PerShotStepCapConfig capCfg{};
    applyPerShotStepCap(lo, hi, anchor, /*grindSpanSteps=*/50.0, /*doseSpanG=*/4.0, capCfg,
                        /*grinderSlopeCalibrated=*/false);
    // 4 / 50 = 0.08 normalized radius -> [0.42, 0.58]; dose 1 / 4 = 0.25 -> [0.25, 0.75]
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.42, lo[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.58, hi[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.25, lo[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.75, hi[1]);

    lo = {0.0, 0.0, 0.0};
    hi = {1.0, 1.0, 1.0};
    applyPerShotStepCap(lo, hi, anchor, 50.0, 4.0, capCfg, /*grinderSlopeCalibrated=*/true);
    // 8 / 50 = 0.16 normalized radius -> [0.34, 0.66]; dose 2 / 4 = 0.50 -> [0.0, 1.0]
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.34, lo[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.66, hi[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.00, lo[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.00, hi[1]);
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
// Group D — Local Preference Override & RFC 8032 Ed25519 Verification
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

static void test_local_preferences_always_override_prior(void) {
    // Strong wrong prior favors point 0 (+0.55 vs -0.55), but 4 local user comparisons prefer point 1 ->
    // posterior MUST flip to prefer point 1!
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
    TEST_ASSERT_TRUE(pm[1] > pm[0]);
}

static void test_ed25519_rfc8032_verification() {
    // Official RFC 8032 Section 7.1 Test Vectors 1, 2, 3.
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
}

// ---------------------------------------------------------------------------
// Group E — On-Board Community Upload Crypto, Edge Minimization, PoW & Resampling
// ---------------------------------------------------------------------------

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
// Group F — Shared Helpers, 2D/3D CPBO Pipeline, Shot-1 PiBO Exploration & TIE Parity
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

    // Basket-calibrated default domain: wide +/- 25 steps grind, tight basket +/- 2 g dose.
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

    // 2. StaticProfile3D (3D BO fallback) preserves safety bounds, per-shot step cap, & quantization.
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
    inStatic.gpConfig.maxOuterIters = 15;
    inStatic.mesConfig.posteriorMaxFunctionSamples = 64;
    inStatic.mesConfig.gumbelMaximumSamples = 256;
    inStatic.mesConfig.maximumValueBins = 6;
    TEST_ASSERT_TRUE(runOnBoardCpboStep(inStatic, out));
    TEST_ASSERT_TRUE(out.valid && !out.cancelled);
    TEST_ASSERT_TRUE(out.nextGrindRel >= -domain.grindRadiusSteps && out.nextGrindRel <= domain.grindRadiusSteps);
    TEST_ASSERT_TRUE(out.nextDoseG >= domain.doseMinG && out.nextDoseG <= domain.doseMaxG);
    TEST_ASSERT_TRUE(out.nextYieldG >= domain.targetOutputMinG && out.nextYieldG <= domain.targetOutputMaxG);
    TEST_ASSERT_TRUE(std::fabs(out.nextGrindDeltaFromAnchor) <= 8.0 + 1e-6); // calibrated step cap
    TEST_ASSERT_TRUE(out.confidence >= 0.0 && out.confidence <= 1.0);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextGrindRel * 2.0) / 2.0, out.nextGrindRel);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(out.nextDoseG * 10.0) / 10.0, out.nextDoseG);

    // 3. NeubayRL2D (2D [grind, dose] lock + PiBO SOUP hydraulic prior) strictly locks yield == anchor.targetYieldG
    //    and pushes coarser when SOUP style is active on a choked shot!
    const BrewStylePrior soupStyle = BrewStylePrior::soup();

    std::vector<CpboObservedPoint> pts2(2);
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, 0.0, true, 18.0, 54.0, 53.5,
                                            pts2[0]));
    pts2[0].hasObservedConductance = true;
    pts2[0].observedConductance = 0.55; // far too fine for SOUP
    TEST_ASSERT_TRUE(buildCpboObservedPoint(OnBoardOpt::ControlMode::NeubayRL2D, domain, +4.0, true, 18.0, 54.0, 54.0,
                                            pts2[1]));
    pts2[1].hasObservedConductance = true;
    pts2[1].observedConductance = 0.90; // moving coarser toward SOUP target (>2.0)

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
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 54.0, out.nextYieldG); // 2D mode MUST lock yield to anchor!
    TEST_ASSERT_TRUE(out.nextGrindRel > 4.0);              // higherIsCoarser=true -> moves further coarser (+)!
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

    // 1. Open Adaptive / no hydraulic prior (higherIsCoarser=false) -> deterministic +1.0 step finer probe.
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

    // 4. Shot-1 Monotonic Hydraulic Prior — SOUP style on choked shot (G = 0.55) moves COARSER up to +/-4.0 cap!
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

    // 5. Shot-1 Monotonic Hydraulic Prior — Classic 9-bar style on gushing shot (G = 2.3) moves FINER!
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
    TEST_ASSERT_TRUE(out.nextGrindDeltaFromBaseline < -1.5); // finer on higher_is_coarser grinder!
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
    bad.baselinePoint.grindSteps = 75.0; // would require >20 step jump to enter [-25, +25]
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

    // 2. Hardware-FPU MES quadrature boundary checks: tiny gamma, strong asymmetry, swap symmetry, invalid inputs.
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

    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(0.4, -0.3, 0.9, 0.35, 0.9, 1.1, 1.1, 0.15, 0.20, 13ULL, 256,
                                                           64, 2, pA, usedGibbs));
    TEST_ASSERT_TRUE(conditionalJndProbsBivariateTruncated(-0.3, 0.4, 0.9, 0.35, 0.9, 1.1, 1.1, 0.15, 0.20, 13ULL, 256,
                                                           64, 2, pB, usedGibbs));
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[0], pB[2]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[1], pB[1]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, pA[2], pB[0]);

    TEST_ASSERT_FALSE(conditionalJndProbsBivariateTruncated(std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0, 0.0,
                                                            1.0, 1.0, 1.0, 0.1, 0.2, 1ULL, 64, 16, 1, pA, usedGibbs));
    TEST_ASSERT_FALSE(
        conditionalJndProbsBivariateTruncated(0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 1.0, 0.1, 0.0, 1ULL, 64, 16, 1, pA, usedGibbs));
}

void test_widened_grinder_slopes_and_blank_microns_prior(void) {
    // 1. priorSlopeFromMicrons maps manufacturer thread pitch cleanly across 2 orders of magnitude.
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.014, priorSlopeFromMicrons(1.0));   // Zerno Z1 / Ditting 1 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.147, priorSlopeFromMicrons(10.5));  // Niche Zero 10.5 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.700, priorSlopeFromMicrons(50.0));  // Weber EG-1 50 um dial
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.400, priorSlopeFromMicrons(100.0)); // Lagom P64 / Varia VS3 100 um dial

    // 2. Blank (0), negative, NaN, and Inf micronsPerStep safely fall back to DEFAULT_MONOTONIC_GRINDER_SLOPE.
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE, priorSlopeFromMicrons(0.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE, priorSlopeFromMicrons(-10.0));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE,
                              priorSlopeFromMicrons(std::numeric_limits<double>::quiet_NaN()));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, DEFAULT_MONOTONIC_GRINDER_SLOPE,
                              priorSlopeFromMicrons(std::numeric_limits<double>::infinity()));

    // 3. Widened bounds [0.003, 4.00] preserve both 1 um Zerno Z1 slopes (~0.014) and coarse Lagom P80 slopes (~2.2).
    HydraulicPriorConfig coarseCfg;
    coarseCfg.defaultGrinderSlope = priorSlopeFromMicrons(100.0);
    coarseCfg.priorSlopeStd = std::max(DEFAULT_PRIOR_SLOPE_STD, 0.50 * coarseCfg.defaultGrinderSlope);
    std::vector<ConductanceObservation> coarseObs = {
        {0.0, 18.0, 0.25},
        {0.5, 18.0, 0.25 * std::exp(0.5 * 2.2)},
        {1.0, 18.0, 0.25 * std::exp(1.0 * 2.2)},
    };
    MonotonicConductanceModel coarseModel{};
    TEST_ASSERT_TRUE(MonotonicConductanceModel::fit(coarseObs.data(), coarseObs.size(), coarseCfg, coarseModel));
    TEST_ASSERT_TRUE(coarseModel.valid);
    TEST_ASSERT_GREATER_THAN_DOUBLE(1.8, coarseModel.slopeA);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(DEFAULT_MAX_GRINDER_SLOPE, coarseModel.slopeA);

    HydraulicPriorConfig fineCfg;
    fineCfg.defaultGrinderSlope = priorSlopeFromMicrons(1.0);
    std::vector<ConductanceObservation> fineObs = {
        {0.0, 18.0, 0.30},
        {20.0, 18.0, 0.30 * std::exp(20.0 * 0.014)},
        {40.0, 18.0, 0.30 * std::exp(40.0 * 0.014)},
    };
    MonotonicConductanceModel fineModel{};
    TEST_ASSERT_TRUE(MonotonicConductanceModel::fit(fineObs.data(), fineObs.size(), fineCfg, fineModel));
    TEST_ASSERT_TRUE(fineModel.valid);
    TEST_ASSERT_DOUBLE_WITHIN(0.005, 0.014, fineModel.slopeA);
    TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(DEFAULT_MIN_GRINDER_SLOPE, fineModel.slopeA);
}

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char **argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    // Group A — HydraulicControlEnvelope & Monotonic Shot-1 Hydraulic Prior
    RUN_TEST(test_control_envelope_corridor_slew_and_invalid_inputs);
    RUN_TEST(test_monotonic_hydraulic_prior_darcy_channeling_and_step_cap);
    // Group C — EmbeddedCpbo & Golden Fixture v1 Parity
    RUN_TEST(test_scalar_math_ndtr_logndtr_ndtri_tails);
    RUN_TEST(test_phi0_and_robust_scaler);
    RUN_TEST(test_envelope_theorem_analytic_gradients_vs_fd);
    RUN_TEST(test_cpbo_golden_fixture_v1_exact_parity);
    RUN_TEST(test_mes_quadrature_and_robert_gibbs_far_tail);
    RUN_TEST(test_cpbo_cooperative_yield_cancellation_and_invalid_inputs);
    RUN_TEST(test_level1_trust_region_6d_dynamics);
    // Group D — Local Preference Override & RFC 8032 Ed25519 Verification
    RUN_TEST(test_local_preferences_always_override_prior);
    RUN_TEST(test_ed25519_rfc8032_verification);
    // Group E — On-Board Direct Community Upload Crypto, Edge Minimization, PoW & Resampling
    RUN_TEST(test_ed25519_sign_and_derive_rfc8032_and_python_parity);
    RUN_TEST(test_community_upload_crypto_pseudonym_coarsen_and_pow_parity);
    RUN_TEST(test_shot_profile_resampling_bounds_and_invalid_inputs);
    // Group F — Shared Helpers, 2D/3D CPBO Pipeline, Shot-1 PiBO Exploration & TIE Parity
    RUN_TEST(test_shared_cpbo_helpers_and_basket_domain);
    RUN_TEST(test_onboard_cpbo_pipeline_end_to_end_modes_bounds_and_cancellation);
    RUN_TEST(test_propose_initial_cpbo_exploration_modes_hydraulic_prior_and_bounds);
    RUN_TEST(test_cpbo_identical_points_tie_and_mes_fpu32_parity);
    RUN_TEST(test_widened_grinder_slopes_and_blank_microns_prior);
    return UNITY_END();
}
