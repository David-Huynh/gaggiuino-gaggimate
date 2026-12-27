// Native C++17 Unity parity, security, and safety tests for PreferenceH3Encoder + NeubayActorRuntime.
// Host-side, zero ESP32/Arduino/WiFi/TFLite runtime — run via:
//   pio test -e native -f test_neubay_runtime

#include <unity.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <vector>

// Direct-include EspressoRLCore pure-STL TUs (standard PlatformIO native Unity pattern).
#include "CpboHydraulicPrior.cpp"
#include "Ed25519Verify.cpp"
#include "FollowerValueSurface.cpp"
#include "NeubayActorRuntime.cpp"
#include "PreferenceH3Encoder.cpp"
#include "PuckHydraulicsKalman.cpp"
#include "SequenceRbRLEncoder.cpp"
#include "StackelbergOuterOptimizer.cpp"

using namespace EspressoRL;

namespace {

// ---------------------------------------------------------------------------
// Minimal Zero-Dependency Pure-STL JSON Reader (for esp32_neubay_golden_v1.json)
// ---------------------------------------------------------------------------

struct JsonVal {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JsonVal> arr;
    std::map<std::string, JsonVal> obj;

    const JsonVal &at(const std::string &key) const { return obj.at(key); }
    bool has(const std::string &key) const { return obj.find(key) != obj.end(); }
};

class JsonParser {
  public:
    explicit JsonParser(const std::string &src) : s_(src) {}

    bool parse(JsonVal &out) {
        skipWs();
        if (!parseValue(out)) {
            return false;
        }
        skipWs();
        return pos_ == s_.size();
    }

  private:
    void skipWs() {
        while (pos_ < s_.size() &&
               (s_[pos_] == ' ' || s_[pos_] == '\t' || s_[pos_] == '\r' || s_[pos_] == '\n')) {
            ++pos_;
        }
    }

    bool parseValue(JsonVal &out) {
        skipWs();
        if (pos_ >= s_.size()) {
            return false;
        }
        const char c = s_[pos_];
        if (c == '{') {
            return parseObject(out);
        }
        if (c == '[') {
            return parseArray(out);
        }
        if (c == '"') {
            out = JsonVal{};
            out.type = JsonVal::Type::String;
            return parseString(out.str);
        }
        if (s_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            out = JsonVal{};
            out.type = JsonVal::Type::Bool;
            out.b = true;
            return true;
        }
        if (s_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            out = JsonVal{};
            out.type = JsonVal::Type::Bool;
            out.b = false;
            return true;
        }
        if (s_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            out = JsonVal{};
            out.type = JsonVal::Type::Null;
            return true;
        }
        return parseNumber(out);
    }

    bool parseString(std::string &out) {
        if (pos_ >= s_.size() || s_[pos_] != '"') {
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') {
                return true;
            }
            if (c == '\\') {
                if (pos_ >= s_.size()) {
                    return false;
                }
                const char esc = s_[pos_++];
                switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                default: out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        return false;
    }

    bool parseNumber(JsonVal &out) {
        const char *start = s_.c_str() + pos_;
        char *end = nullptr;
        const double val = std::strtod(start, &end);
        if (end == start || !std::isfinite(val)) {
            return false;
        }
        pos_ = static_cast<std::size_t>(end - s_.c_str());
        out = JsonVal{};
        out.type = JsonVal::Type::Number;
        out.num = val;
        return true;
    }

    bool parseArray(JsonVal &out) {
        ++pos_; // '['
        out = JsonVal{};
        out.type = JsonVal::Type::Array;
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < s_.size()) {
            JsonVal elem;
            if (!parseValue(elem)) {
                return false;
            }
            out.arr.push_back(std::move(elem));
            skipWs();
            if (pos_ >= s_.size()) {
                return false;
            }
            if (s_[pos_] == ']') {
                ++pos_;
                return true;
            }
            if (s_[pos_] != ',') {
                return false;
            }
            ++pos_;
        }
        return false;
    }

    bool parseObject(JsonVal &out) {
        ++pos_; // '{'
        out = JsonVal{};
        out.type = JsonVal::Type::Object;
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < s_.size()) {
            skipWs();
            std::string key;
            if (!parseString(key)) {
                return false;
            }
            skipWs();
            if (pos_ >= s_.size() || s_[pos_] != ':') {
                return false;
            }
            ++pos_;
            JsonVal val;
            if (!parseValue(val)) {
                return false;
            }
            out.obj[std::move(key)] = std::move(val);
            skipWs();
            if (pos_ >= s_.size()) {
                return false;
            }
            if (s_[pos_] == '}') {
                ++pos_;
                return true;
            }
            if (s_[pos_] != ',') {
                return false;
            }
            ++pos_;
        }
        return false;
    }

    const std::string &s_;
    std::size_t pos_ = 0;
};

bool readFileBytes(const std::string &path, std::vector<std::uint8_t> &out) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        return false;
    }
    const std::streamsize sz = ifs.tellg();
    if (sz < 0) {
        return false;
    }
    ifs.seekg(0, std::ios::beg);
    out.resize(static_cast<std::size_t>(sz));
    return sz == 0 || static_cast<bool>(ifs.read(reinterpret_cast<char *>(out.data()), sz));
}

bool readFileText(const std::string &path, std::string &out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return false;
    }
    out.assign((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return true;
}

bool loadFirstExistingBytes(const std::vector<std::string> &candidates, std::vector<std::uint8_t> &out) {
    for (const auto &p : candidates) {
        if (readFileBytes(p, out)) {
            return true;
        }
    }
    return false;
}

bool loadGoldenFixture(JsonVal &out) {
    const std::vector<std::string> paths = {
        "../espressorl/tests/fixtures/esp32_neubay_golden_v1.json",
        "../../espressorl/tests/fixtures/esp32_neubay_golden_v1.json",
        "espressorl/tests/fixtures/esp32_neubay_golden_v1.json",
    };
    std::string text;
    for (const auto &p : paths) {
        if (readFileText(p, text)) {
            JsonParser parser(text);
            return parser.parse(out);
        }
    }
    return false;
}

bool loadA3GoldenFixture(JsonVal &out) {
    const std::vector<std::string> paths = {
        "../espressorl/tests/fixtures/esp32_neubay_a3_golden_v1.json",
        "../../espressorl/tests/fixtures/esp32_neubay_a3_golden_v1.json",
        "espressorl/tests/fixtures/esp32_neubay_a3_golden_v1.json",
    };
    std::string text;
    for (const auto &p : paths) {
        if (readFileText(p, text)) {
            JsonParser parser(text);
            return parser.parse(out);
        }
    }
    return false;
}

bool loadProductionBinaries(std::vector<std::uint8_t> &actorBin, std::vector<std::uint8_t> &h3Bin) {
    const bool okA = loadFirstExistingBytes(
        {"models/rl/actor.bin", "../models/rl/actor.bin", "../espressorl/data/export/actor.bin",
         "../../espressorl/data/export/actor.bin", "espressorl/data/export/actor.bin"},
        actorBin);
    const bool okH = loadFirstExistingBytes(
        {"models/rl/h3.bin", "../models/rl/h3.bin", "../espressorl/data/export/h3.bin",
         "../../espressorl/data/export/h3.bin", "espressorl/data/export/h3.bin"},
        h3Bin);
    return okA && okH;
}

std::vector<RewardTrajectorySample> parseTrajectorySamples(const JsonVal &raw) {
    const std::size_t n = raw.at("elapsed_s").arr.size();
    std::vector<RewardTrajectorySample> samples(n);
    for (std::size_t i = 0; i < n; ++i) {
        samples[i].elapsedS = static_cast<float>(raw.at("elapsed_s").arr[i].num);
        samples[i].pressureBar = static_cast<float>(raw.at("pressure_bar").arr[i].num);
        samples[i].pressureTargetBar =
            raw.has("pressure_target_bar") ? static_cast<float>(raw.at("pressure_target_bar").arr[i].num) : 0.0f;
        samples[i].beverageFlowGS = static_cast<float>(raw.at("beverage_flow_gs").arr[i].num);
        samples[i].weightG = static_cast<float>(raw.at("weight_g").arr[i].num);
        samples[i].temperatureC = static_cast<float>(raw.at("temperature_c").arr[i].num);
        samples[i].valveOpen = (raw.at("valve_open").arr[i].num > 0.5);
        samples[i].systemInfo = static_cast<std::uint8_t>(raw.at("system_info").arr[i].num);
        if (raw.has("pump_flow_ml_s") && i < raw.at("pump_flow_ml_s").arr.size()) {
            samples[i].pumpFlowMlS = static_cast<float>(raw.at("pump_flow_ml_s").arr[i].num);
        }
    }
    return samples;
}

std::vector<std::uint8_t> makeSyntheticH3V1Binary(std::size_t h = 8u, std::size_t e = 32u) {
    std::vector<std::uint8_t> buf(BIN_HEADER_SIZE, 0u);
    auto appendU32 = [&](std::uint32_t v) {
        buf.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
    };
    auto appendF32 = [&](float v) {
        std::uint32_t bits = 0u;
        std::memcpy(&bits, &v, sizeof(float));
        appendU32(bits);
    };
    appendU32(static_cast<std::uint32_t>(REWARD_FEATURE_DIM));
    appendU32(static_cast<std::uint32_t>(h));
    appendU32(static_cast<std::uint32_t>(e));
    appendU32(10u);
    appendF32(0.0f);  // log_lengthscale
    appendF32(1.0f);  // kernel_weight
    appendF32(1.4f);  // temperature
    appendF32(2.0f);  // prior_strength
    appendF32(0.25f); // local_prior_decay
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) appendF32(0.0f); // median
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) appendF32(1.0f); // scale
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) appendF32(0.02f * static_cast<float>(i % 5u)); // g_lin
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) appendF32(-0.01f); // g_quad
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) appendF32(-0.005f); // g_rel_quad
    for (std::size_t i = 0; i < h * 2u * REWARD_FEATURE_DIM; ++i) appendF32(0.02f * static_cast<float>(static_cast<int>(i % 7u) - 3));
    for (std::size_t i = 0; i < h; ++i) appendF32(0.01f); // b1
    for (std::size_t i = 0; i < h; ++i) appendF32(1.0f);  // ln_w
    for (std::size_t i = 0; i < h; ++i) appendF32(0.0f);  // ln_b
    for (std::size_t i = 0; i < e * h; ++i) appendF32(0.03f * static_cast<float>(static_cast<int>(i % 5u) - 2));
    for (std::size_t i = 0; i < e; ++i) appendF32(0.0f);  // b2

    const std::uint32_t payloadLen = static_cast<std::uint32_t>(buf.size() - BIN_HEADER_SIZE);
    const std::uint32_t crc = computeBinaryCrc32(buf.data() + BIN_HEADER_SIZE, payloadLen);
    auto writeU32 = [&](std::size_t off, std::uint32_t v) {
        buf[off + 0u] = static_cast<std::uint8_t>(v & 0xFFu);
        buf[off + 1u] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
        buf[off + 2u] = static_cast<std::uint8_t>((v >> 16u) & 0xFFu);
        buf[off + 3u] = static_cast<std::uint8_t>((v >> 24u) & 0xFFu);
    };
    writeU32(0u, H3_BIN_MAGIC);
    writeU32(4u, BIN_FORMAT_VERSION);
    writeU32(8u, H3_FLAG_USE_LOCAL_OVERRIDE);
    writeU32(12u, payloadLen);
    writeU32(16u, crc);
    return buf;
}

RewardShotFeatures22 parseVec22(const JsonVal &arrVal) {
    RewardShotFeatures22 out{};
    TEST_ASSERT_EQUAL_UINT32(REWARD_FEATURE_DIM, static_cast<std::uint32_t>(arrVal.arr.size()));
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        out[i] = static_cast<float>(arrVal.arr[i].num);
    }
    return out;
}

BeanPreferenceHistory parseHistory(const JsonVal &container) {
    BeanPreferenceHistory hist;
    if (container.has("history_pairs")) {
        for (const auto &p : container.at("history_pairs").arr) {
            HistoricalPreferencePair pair;
            pair.winner = parseVec22(p.at("winner"));
            pair.loser = parseVec22(p.at("loser"));
            pair.confidence = static_cast<float>(p.at("confidence").num);
            hist.comparisons.push_back(pair);
        }
    }
    if (container.has("prior_shot_features")) {
        for (const auto &f : container.at("prior_shot_features").arr) {
            hist.priorShotFeatures.push_back(parseVec22(f));
        }
    }
    return hist;
}

BrewStylePrior parseStylePrior(const JsonVal &sp) {
    BrewStylePrior out;
    out.minPressureBar = static_cast<float>(sp.at("min_pressure_bar").num);
    out.maxPressureBar = static_cast<float>(sp.at("max_pressure_bar").num);
    out.minFlowMlS = static_cast<float>(sp.at("min_flow_ml_s").num);
    out.maxFlowMlS = static_cast<float>(sp.at("max_flow_ml_s").num);
    out.defaultBrewRatio = static_cast<float>(sp.at("default_brew_ratio").num);
    out.primaryPumpMode = static_cast<StylePumpMode>(static_cast<int>(sp.at("primary_pump_mode").num));
    out.defaultTemperatureC = static_cast<float>(sp.at("default_temperature_c").num);
    return out;
}

/// Wrap an unsigned ACT1/H3R1 binary buffer with FLAG_SIGNED + RFC 8032 Ed25519 signature.
std::vector<std::uint8_t> signUnsignedBinary(const std::vector<std::uint8_t> &unsignedBin,
                                             const std::uint8_t seed[ED25519_SEED_BYTES]) {
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(BIN_HEADER_SIZE, static_cast<std::uint32_t>(unsignedBin.size()));
    std::vector<std::uint8_t> out = unsignedBin;
    std::uint32_t flags = static_cast<std::uint32_t>(out[8]) | (static_cast<std::uint32_t>(out[9]) << 8u) |
                          (static_cast<std::uint32_t>(out[10]) << 16u) |
                          (static_cast<std::uint32_t>(out[11]) << 24u);
    flags |= BIN_FLAG_SIGNED;
    out[8] = static_cast<std::uint8_t>(flags & 0xFFu);
    out[9] = static_cast<std::uint8_t>((flags >> 8u) & 0xFFu);
    out[10] = static_cast<std::uint8_t>((flags >> 16u) & 0xFFu);
    out[11] = static_cast<std::uint8_t>((flags >> 24u) & 0xFFu);

    std::uint8_t sig[ED25519_SIGNATURE_BYTES]{};
    TEST_ASSERT_TRUE(ed25519Sign(seed, out.data(), out.size(), sig));
    out.insert(out.end(), sig, sig + ED25519_SIGNATURE_BYTES);
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// Test 1: 22D Feature Extraction Parity vs Python Golden Vector
// ---------------------------------------------------------------------------

void test_feature_extraction_22d_matches_python_golden() {
    JsonVal fixture;
    TEST_ASSERT_TRUE_MESSAGE(loadGoldenFixture(fixture), "failed to load esp32_neubay_golden_v1.json");
    const auto &fe = fixture.at("feature_extraction_case");
    const std::size_t n = fe.at("elapsed_s").arr.size();
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(2u, static_cast<std::uint32_t>(n));

    std::vector<RewardTrajectorySample> samples(n);
    for (std::size_t i = 0; i < n; ++i) {
        samples[i].elapsedS = static_cast<float>(fe.at("elapsed_s").arr[i].num);
        samples[i].pressureBar = static_cast<float>(fe.at("pressure_bar").arr[i].num);
        samples[i].pressureTargetBar = static_cast<float>(fe.at("pressure_target_bar").arr[i].num);
        samples[i].beverageFlowGS = static_cast<float>(fe.at("beverage_flow_gs").arr[i].num);
        samples[i].weightG = static_cast<float>(fe.at("weight_g").arr[i].num);
        samples[i].temperatureC = static_cast<float>(fe.at("temperature_c").arr[i].num);
        samples[i].valveOpen = (fe.at("valve_open").arr[i].num > 0.5);
        samples[i].systemInfo = static_cast<std::uint8_t>(fe.at("system_info").arr[i].num);
    }

    RewardShotFeatures22 actual{};
    TEST_ASSERT_TRUE(extractRewardFeatures22d(samples.data(), samples.size(), static_cast<float>(fe.at("dose_g").num),
                                              actual, static_cast<float>(fe.at("roast_level_code").num)));

    const auto &expArr = fe.at("expected_features_22d").arr;
    TEST_ASSERT_EQUAL_UINT32(REWARD_FEATURE_DIM, static_cast<std::uint32_t>(expArr.size()));
    double maxDiff = 0.0;
    for (std::size_t i = 0; i < REWARD_FEATURE_DIM; ++i) {
        const double diff = std::fabs(static_cast<double>(actual[i]) - expArr[i].num);
        if (diff > maxDiff) {
            maxDiff = diff;
        }
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expArr[i].num, static_cast<double>(actual[i]));
    }
    std::printf("  [Parity] 22D feature extractor max_abs_diff = %.3e\n", maxDiff);
}

// ---------------------------------------------------------------------------
// Test 2: Production A3E1 Binary Load, Trajectory Extraction & Cold/Warm Score Parity
// ---------------------------------------------------------------------------

void test_a3_sequence_trajectory_extraction_and_golden_scores() {
    JsonVal fixture;
    TEST_ASSERT_TRUE_MESSAGE(loadA3GoldenFixture(fixture), "failed to load esp32_neubay_a3_golden_v1.json");
    std::vector<std::uint8_t> actorBin, a3Bin;
    TEST_ASSERT_TRUE_MESSAGE(loadProductionBinaries(actorBin, a3Bin), "failed to load models/rl/actor.bin or h3.bin");

    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_bin_bytes").num),
                             static_cast<std::uint32_t>(a3Bin.size()));

    SequenceRbRLEncoder a3;
    TEST_ASSERT_TRUE(a3.loadFromBinary(a3Bin.data(), a3Bin.size()));
    TEST_ASSERT_TRUE(a3.isLoaded());
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_meta").at("step_hidden_dim").num),
                             static_cast<std::uint32_t>(a3.stepHiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_meta").at("emb_dim").num),
                             static_cast<std::uint32_t>(a3.embDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_meta").at("phi_hidden_dim").num),
                             static_cast<std::uint32_t>(a3.phiHiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_meta").at("in_dim").num),
                             static_cast<std::uint32_t>(a3.inDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("a3_meta").at("term_dim").num),
                             static_cast<std::uint32_t>(a3.termDim()));

    // 1. Verify raw jittered-cadence trajectory extraction + filtering + encodeTrajectory parity.
    const auto &tc = fixture.at("trajectory_extraction_case");
    const auto tcSamples = parseTrajectorySamples(tc);
    SequenceShotObservation obs{};
    TEST_ASSERT_TRUE(extractSequenceTrajectory(tcSamples.data(), tcSamples.size(),
                                               static_cast<float>(tc.at("dose_g").num), obs,
                                               static_cast<float>(tc.at("roast_level_code").num),
                                               a3.featureVersion()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(tc.at("expected_step_count").num),
                             static_cast<std::uint32_t>(obs.stepCount));

    const auto &expTerm = tc.at("expected_term").arr;
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(a3.termDim()), static_cast<std::uint32_t>(expTerm.size()));
    double maxTermDiff = 0.0;
    for (std::size_t i = 0; i < a3.termDim(); ++i) {
        const double d = std::fabs(static_cast<double>(obs.term[i]) - expTerm[i].num);
        maxTermDiff = std::max(maxTermDiff, d);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expTerm[i].num, static_cast<double>(obs.term[i]));
    }

    SequencePrecomputedShot encoded{};
    TEST_ASSERT_TRUE(a3.encodeTrajectory(obs, encoded));
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, tc.at("expected_r_curve").num, static_cast<double>(encoded.rCurve));
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, tc.at("expected_r_term").num, static_cast<double>(encoded.rTerm));

    const auto &expPhys = tc.at("expected_phys_8d").arr;
    double maxPhysDiff = 0.0;
    for (std::size_t i = 0; i < A3_PHYS_SUMMARY_DIM; ++i) {
        const double d = std::fabs(static_cast<double>(encoded.phys8d[i]) - expPhys[i].num);
        maxPhysDiff = std::max(maxPhysDiff, d);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expPhys[i].num, static_cast<double>(encoded.phys8d[i]));
    }

    const auto &expBase = tc.at("expected_base_emb").arr;
    double maxEmbDiff = 0.0;
    for (std::size_t i = 0; i < a3.embDim(); ++i) {
        const double d = std::fabs(static_cast<double>(encoded.baseEmb[i]) - expBase[i].num);
        maxEmbDiff = std::max(maxEmbDiff, d);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expBase[i].num, static_cast<double>(encoded.baseEmb[i]));
    }

    // 2. Encode the 3 catalog shots from raw telemetry and verify cold + warm score parity!
    std::map<std::string, SequencePrecomputedShot> encodedShots;
    for (const auto &kv : fixture.at("shots").obj) {
        const auto &tel = kv.second.at("telemetry");
        const auto smps = parseTrajectorySamples(tel);
        SequenceShotObservation sObs{};
        TEST_ASSERT_TRUE(extractSequenceTrajectory(smps.data(), smps.size(),
                                                   static_cast<float>(tel.at("dose_g").num), sObs,
                                                   static_cast<float>(tel.at("roast_level_code").num),
                                                   a3.featureVersion()));
        SequencePrecomputedShot pre{};
        TEST_ASSERT_TRUE(a3.encodeTrajectory(sObs, pre));
        encodedShots[kv.first] = std::move(pre);
    }

    double maxScoreDiff = 0.0;
    double warmSoupScore = 0.0;
    double warmClassicScore = 0.0;
    for (const auto &c : fixture.at("a3_cases").arr) {
        const auto &qShot = encodedShots.at(c.at("query").str);
        SequencePrecomputedHistory hist;
        for (const auto &p : c.at("history_pairs").arr) {
            hist.comparisons.push_back(SequencePrecomputedPair{
                encodedShots.at(p.at("winner").str),
                encodedShots.at(p.at("loser").str),
                static_cast<float>(p.at("confidence").num),
            });
        }
        for (const auto &ps : c.at("prior_shots").arr) {
            hist.priorShots.push_back(encodedShots.at(ps.str));
        }
        double score = 0.0;
        TEST_ASSERT_TRUE(a3.scoreFromPrecomputed(qShot, hist, score));
        const double expected = c.at("expected_score").num;
        maxScoreDiff = std::max(maxScoreDiff, std::fabs(score - expected));
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expected, score);
        if (c.at("name").str == "warm_soup_given_soup_history") {
            warmSoupScore = score;
        } else if (c.at("name").str == "warm_classic_given_soup_history") {
            warmClassicScore = score;
        }
    }
    TEST_ASSERT_TRUE(warmSoupScore > warmClassicScore);
    std::printf("  [Parity] A3E1 (%u B): term=%.3e phys=%.3e emb=%.3e score=%.3e (warm_soup=%.4f > classic=%.4f)\n",
                static_cast<unsigned>(a3Bin.size()), maxTermDiff, maxPhysDiff, maxEmbDiff, maxScoreDiff, warmSoupScore,
                warmClassicScore);
}

// ---------------------------------------------------------------------------
// Test 3: Production v9_single ACT1(A3) End-to-End Parity + DeepSets Permutation Invariance + Latency
// ---------------------------------------------------------------------------

void test_v9_single_production_actor_full_pipeline_parity() {
    JsonVal fixture;
    TEST_ASSERT_TRUE(loadA3GoldenFixture(fixture));
    std::vector<std::uint8_t> actorBin, a3Bin;
    TEST_ASSERT_TRUE(loadProductionBinaries(actorBin, a3Bin));

    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(fixture.at("actor_bin_bytes").num),
                             static_cast<std::uint32_t>(actorBin.size()));

    SequenceRbRLEncoder a3;
    TEST_ASSERT_TRUE(a3.loadFromBinary(a3Bin.data(), a3Bin.size()));

    NeubayActorRuntime actor;
    TEST_ASSERT_TRUE(actor.loadFromBinary(actorBin.data(), actorBin.size()));
    TEST_ASSERT_TRUE(actor.isLoaded());
    TEST_ASSERT_TRUE(actor.usesSequenceA3Encoder());
    TEST_ASSERT_EQUAL(static_cast<int>(HistoryEncoderType::SequenceRbRLA3),
                      static_cast<int>(actor.historyEncoderType()));

    const auto &meta = fixture.at("actor_meta");
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("obs_dim").num),
                             static_cast<std::uint32_t>(actor.obsDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("h3_emb_dim").num),
                             static_cast<std::uint32_t>(actor.h3EmbDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("rnn_hidden_dim").num),
                             static_cast<std::uint32_t>(actor.rnnHiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("mlp_hidden_dim").num),
                             static_cast<std::uint32_t>(actor.mlpHiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("action_dim").num),
                             static_cast<std::uint32_t>(actor.actionDim()));
    TEST_ASSERT_TRUE(actor.dualLimit());
    TEST_ASSERT_TRUE(actor.skipBeanContext());
    const HistoryEncodingMode expectedHistMode =
        (meta.has("history_encoding_mode") && meta.at("history_encoding_mode").str == "deepsets_deconfounded")
            ? HistoryEncodingMode::DeepSetsDeconfounded
            : HistoryEncodingMode::DeepSetsAttention;
    TEST_ASSERT_EQUAL(static_cast<int>(expectedHistMode),
                      static_cast<int>(actor.historyEncodingMode()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("history_set_hidden_dim").num),
                             static_cast<std::uint32_t>(actor.historySetHiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(meta.at("history_set_out_dim").num),
                             static_cast<std::uint32_t>(actor.historySetOutDim()));

    // Encode catalog shots from raw telemetry through C++17 A3E1.
    std::map<std::string, SequencePrecomputedShot> encodedShots;
    for (const auto &kv : fixture.at("shots").obj) {
        const auto &tel = kv.second.at("telemetry");
        const auto smps = parseTrajectorySamples(tel);
        SequenceShotObservation sObs{};
        TEST_ASSERT_TRUE(extractSequenceTrajectory(smps.data(), smps.size(),
                                                   static_cast<float>(tel.at("dose_g").num), sObs,
                                                   static_cast<float>(tel.at("roast_level_code").num),
                                                   a3.featureVersion()));
        SequencePrecomputedShot pre{};
        TEST_ASSERT_TRUE(a3.encodeTrajectory(sObs, pre));
        encodedShots[kv.first] = std::move(pre);
    }

    NeubayActorWorkspace ws;
    TEST_ASSERT_TRUE(actor.initWorkspace(ws));

    double maxCtxDiff = 0.0;
    double maxObsDiff = 0.0;
    double maxActDiff = 0.0;
    double maxCmdDiff = 0.0;

    for (const auto &sc : fixture.at("actor_scenarios").arr) {
        const BrewStylePrior sp = parseStylePrior(sc.at("style_prior"));
        SequencePrecomputedHistory hist;
        for (const auto &p : sc.at("history_pairs").arr) {
            hist.comparisons.push_back(SequencePrecomputedPair{
                encodedShots.at(p.at("winner").str),
                encodedShots.at(p.at("loser").str),
                static_cast<float>(p.at("confidence").num),
            });
        }
        for (const auto &ps : sc.at("prior_shots").arr) {
            hist.priorShots.push_back(encodedShots.at(ps.str));
        }
        const float dose = static_cast<float>(sc.at("dose_in_g").num);
        const float yHint = static_cast<float>(sc.at("target_yield_hint_g").num);
        const float roast = static_cast<float>(sc.at("roast_level_code").num);

        std::vector<float> beanCtx;
        TEST_ASSERT_TRUE(actor.buildRuntimeBeanContextSequence(a3, hist, dose, yHint, roast, &sp, beanCtx));

        const auto &expCtx = sc.at("bean_context_vector").arr;
        TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(expCtx.size()),
                                 static_cast<std::uint32_t>(beanCtx.size()));
        for (std::size_t i = 0; i < beanCtx.size(); ++i) {
            const double diff = std::fabs(static_cast<double>(beanCtx[i]) - expCtx[i].num);
            if (diff > maxCtxDiff) {
                maxCtxDiff = diff;
            }
            TEST_ASSERT_DOUBLE_WITHIN(1e-4, expCtx[i].num, static_cast<double>(beanCtx[i]));
        }

        // Verify exact DeepSets permutation invariance when >= 2 pairs exist!
        if (hist.comparisons.size() >= 2u) {
            SequencePrecomputedHistory revHist = hist;
            std::reverse(revHist.comparisons.begin(), revHist.comparisons.end());
            std::vector<float> revCtx;
            TEST_ASSERT_TRUE(actor.buildRuntimeBeanContextSequence(a3, revHist, dose, yHint, roast, &sp, revCtx));
            for (std::size_t i = 0; i < beanCtx.size(); ++i) {
                TEST_ASSERT_DOUBLE_WITHIN(1e-5, static_cast<double>(beanCtx[i]), static_cast<double>(revCtx[i]));
            }
        }

        ws.resetHidden();
        for (const auto &tk : sc.at("ticks").arr) {
            const auto &telJ = tk.at("telemetry");
            LivePolicyTelemetry tel;
            tel.pressureBar = static_cast<float>(telJ.at("pressure_bar").num);
            tel.pumpFlowMlS = static_cast<float>(telJ.at("pump_flow_ml_s").num);
            tel.beverageFlowGS = static_cast<float>(telJ.at("beverage_flow_g_s").num);
            tel.weightG = static_cast<float>(telJ.at("weight_g").num);
            tel.waterPumpedMl = static_cast<float>(telJ.at("water_pumped_ml").num);
            tel.temperatureC = static_cast<float>(telJ.at("temperature_c").num);
            tel.elapsedS = static_cast<float>(telJ.at("elapsed_s").num);
            tel.prevPressureTargetBar = static_cast<float>(telJ.at("prev_pressure_target_bar").num);
            tel.prevFlowTargetMlS = static_cast<float>(telJ.at("prev_flow_target_ml_s").num);
            tel.prevYieldStopG = static_cast<float>(telJ.at("prev_yield_stop_g").num);
            tel.targetYieldHintG = yHint;
            tel.prevPumpMode = static_cast<PumpMode>(static_cast<int>(telJ.at("prev_pump_mode").num));

            ControlCommand cmd{};
            TEST_ASSERT_TRUE(actor.actSafe(tel, beanCtx.data(), beanCtx.size(), &sp, ws, cmd, 0.25f));

            const auto &expObs = tk.at("obs").arr;
            for (std::size_t i = 0; i < ws.obs.size(); ++i) {
                const double d = std::fabs(static_cast<double>(ws.obs[i]) - expObs[i].num);
                if (d > maxObsDiff) {
                    maxObsDiff = d;
                }
                TEST_ASSERT_DOUBLE_WITHIN(1e-4, expObs[i].num, static_cast<double>(ws.obs[i]));
            }

            const auto &expRaw = tk.at("expected_raw_action").arr;
            for (std::size_t a = 0; a < actor.actionDim(); ++a) {
                const double d = std::fabs(static_cast<double>(ws.rawAction[a]) - expRaw[a].num);
                if (d > maxActDiff) {
                    maxActDiff = d;
                }
                TEST_ASSERT_DOUBLE_WITHIN(1e-4, expRaw[a].num, static_cast<double>(ws.rawAction[a]));
            }

            const auto &expCmd = tk.at("expected_command");
            TEST_ASSERT_EQUAL_INT(static_cast<int>(expCmd.at("pump_target_mode").num),
                                  static_cast<int>(cmd.pumpMode));
            const double dp = std::fabs(static_cast<double>(cmd.pressureTargetBar) - expCmd.at("pressure_target_bar").num);
            const double dq = std::fabs(static_cast<double>(cmd.flowTargetMlS) - expCmd.at("flow_target_ml_s").num);
            const double dy = std::fabs(static_cast<double>(cmd.yieldStopG) - expCmd.at("yield_stop_g").num);
            maxCmdDiff = std::max(maxCmdDiff, std::max(dp, std::max(dq, dy)));
            TEST_ASSERT_DOUBLE_WITHIN(1e-4, expCmd.at("pressure_target_bar").num, static_cast<double>(cmd.pressureTargetBar));
            TEST_ASSERT_DOUBLE_WITHIN(1e-4, expCmd.at("flow_target_ml_s").num, static_cast<double>(cmd.flowTargetMlS));
            TEST_ASSERT_DOUBLE_WITHIN(1e-4, expCmd.at("yield_stop_g").num, static_cast<double>(cmd.yieldStopG));
        }
    }

    // Native CPU latency benchmark over 200 sequential 4 Hz ticks (zero heap allocation per tick).
    ws.resetHidden();
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 200; ++i) {
        TEST_ASSERT_TRUE(actor.stepRaw(ws));
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double usPerTick = std::chrono::duration<double, std::micro>(t1 - t0).count() / 200.0;
    TEST_ASSERT_TRUE(usPerTick < 5000.0);
    if (meta.has("quantize") && meta.at("quantize").str == "int8_per_channel") {
        TEST_ASSERT_TRUE(actor.isQuantizedInt8());
    }
    std::printf(
        "  [Parity] v9_single ACT1(A3) (%s, %u B): ctx=%.3e obs=%.3e raw_act=%.3e cmd=%.3e | native_tick=%.1f us\n",
        actor.isQuantizedInt8() ? "int8_pc" : "fp32", static_cast<unsigned>(actorBin.size()),
        maxCtxDiff, maxObsDiff, maxActDiff, maxCmdDiff, usPerTick);
}

// ---------------------------------------------------------------------------
// Test 4: Zero-Trust Binary Envelope, CRC32, Ed25519 Signature & Tamper Rejection
// ---------------------------------------------------------------------------

void test_zero_trust_binary_validation_and_ed25519_signing() {
    std::vector<std::uint8_t> actorBin, a3Bin;
    TEST_ASSERT_TRUE(loadProductionBinaries(actorBin, a3Bin));

    std::uint8_t seed[ED25519_SEED_BYTES]{};
    std::uint8_t wrongSeed[ED25519_SEED_BYTES]{};
    for (std::size_t i = 0; i < ED25519_SEED_BYTES; ++i) {
        seed[i] = static_cast<std::uint8_t>(0x11u + i);
        wrongSeed[i] = static_cast<std::uint8_t>(0x99u - i);
    }
    std::uint8_t pubKey[ED25519_PUBLIC_KEY_BYTES]{};
    std::uint8_t wrongPubKey[ED25519_PUBLIC_KEY_BYTES]{};
    TEST_ASSERT_TRUE(ed25519DerivePublicKey(seed, pubKey));
    TEST_ASSERT_TRUE(ed25519DerivePublicKey(wrongSeed, wrongPubKey));

    const auto signedActor = signUnsignedBinary(actorBin, seed);
    const auto signedA3 = signUnsignedBinary(a3Bin, seed);

    NeubayActorRuntime actor;
    SequenceRbRLEncoder a3;

    // 1. Valid Ed25519 signature succeeds for both ACT1(A3) and A3E1.
    TEST_ASSERT_TRUE(actor.loadFromBinary(signedActor.data(), signedActor.size(), pubKey, true));
    TEST_ASSERT_TRUE(a3.loadFromBinary(signedA3.data(), signedA3.size(), pubKey, true));

    // 2. Wrong public key rejected.
    TEST_ASSERT_FALSE(actor.loadFromBinary(signedActor.data(), signedActor.size(), wrongPubKey, true));
    TEST_ASSERT_FALSE(actor.isLoaded());
    TEST_ASSERT_FALSE(a3.loadFromBinary(signedA3.data(), signedA3.size(), wrongPubKey, true));
    TEST_ASSERT_FALSE(a3.isLoaded());

    // 3. Unsigned rejected when signature is required.
    TEST_ASSERT_FALSE(actor.loadFromBinary(actorBin.data(), actorBin.size(), pubKey, true));
    TEST_ASSERT_FALSE(a3.loadFromBinary(a3Bin.data(), a3Bin.size(), pubKey, true));

    // 4. 1-bit payload tamper rejected (CRC32 + Ed25519) on both Actor and A3E1.
    auto badPayload = signedActor;
    badPayload[badPayload.size() / 2u] ^= 0x01u;
    TEST_ASSERT_FALSE(actor.loadFromBinary(badPayload.data(), badPayload.size(), pubKey, true));
    auto badA3Payload = signedA3;
    badA3Payload[badA3Payload.size() / 2u] ^= 0x02u;
    TEST_ASSERT_FALSE(a3.loadFromBinary(badA3Payload.data(), badA3Payload.size(), pubKey, true));

    // 5. 1-bit signature tamper rejected.
    auto badSig = signedActor;
    badSig.back() ^= 0x80u;
    TEST_ASSERT_FALSE(actor.loadFromBinary(badSig.data(), badSig.size(), pubKey, true));

    // 6. Truncated and trailing-byte buffers rejected.
    TEST_ASSERT_FALSE(actor.loadFromBinary(signedActor.data(), signedActor.size() - 8u, pubKey, true));
    TEST_ASSERT_FALSE(a3.loadFromBinary(signedA3.data(), signedA3.size() - 8u, pubKey, true));
    auto trailing = signedActor;
    trailing.push_back(0x00u);
    TEST_ASSERT_FALSE(actor.loadFromBinary(trailing.data(), trailing.size(), pubKey, true));

    // 7. Wrong magic rejected (feeding A3E1 to Actor/H3 loaders and ACT1 to A3 loader).
    PreferenceH3Encoder h3;
    TEST_ASSERT_FALSE(actor.loadFromBinary(a3Bin.data(), a3Bin.size()));
    TEST_ASSERT_FALSE(h3.loadFromBinary(a3Bin.data(), a3Bin.size()));
    TEST_ASSERT_FALSE(a3.loadFromBinary(actorBin.data(), actorBin.size()));

    // 8. Mutually exclusive history flags rejected.
    auto badFlags = actorBin;
    badFlags[8] |= static_cast<std::uint8_t>(ACTOR_FLAG_WINNER_SUMMARY); // collides with ACTOR_FLAG_DEEPSETS!
    TEST_ASSERT_FALSE(actor.loadFromBinary(badFlags.data(), badFlags.size()));

    // 9. INT8 zero-trust checks (with recomputed valid CRC32): reject negative scale, NaN scale, and -128 byte.
    auto patchCrc = [](std::vector<std::uint8_t> &buf) {
        const std::uint32_t payloadLen = static_cast<std::uint32_t>(buf.size() - BIN_HEADER_SIZE);
        const std::uint32_t crc = computeBinaryCrc32(buf.data() + BIN_HEADER_SIZE, payloadLen);
        buf[16] = static_cast<std::uint8_t>(crc & 0xFFu);
        buf[17] = static_cast<std::uint8_t>((crc >> 8u) & 0xFFu);
        buf[18] = static_cast<std::uint8_t>((crc >> 16u) & 0xFFu);
        buf[19] = static_cast<std::uint8_t>((crc >> 24u) & 0xFFu);
    };
    TEST_ASSERT_TRUE(actor.loadFromBinary(actorBin.data(), actorBin.size()));
    if (actor.isQuantizedInt8()) {
        // Negative row scale at enc_in_w scale[0] (payload offset 80 -> file offset 100).
        auto negScale = actorBin;
        const float badNeg = -0.05f;
        std::memcpy(negScale.data() + BIN_HEADER_SIZE + 80u, &badNeg, sizeof(float));
        patchCrc(negScale);
        TEST_ASSERT_FALSE(actor.loadFromBinary(negScale.data(), negScale.size()));
        TEST_ASSERT_FALSE(actor.isLoaded());

        // NaN row scale rejected.
        auto nanScale = actorBin;
        const float badNan = std::numeric_limits<float>::quiet_NaN();
        std::memcpy(nanScale.data() + BIN_HEADER_SIZE + 80u, &badNan, sizeof(float));
        patchCrc(nanScale);
        TEST_ASSERT_FALSE(actor.loadFromBinary(nanScale.data(), nanScale.size()));

        // Asymmetric -128 (0x80) quantized weight byte rejected.
        auto badByte = actorBin;
        const std::size_t firstWeightOff = BIN_HEADER_SIZE + 80u + 128u * 4u;
        badByte[firstWeightOff] = 0x80u;
        patchCrc(badByte);
        TEST_ASSERT_FALSE(actor.loadFromBinary(badByte.data(), badByte.size()));
    }
}

// ---------------------------------------------------------------------------
// Test 7: Target Yield Hint Resolution ([RL] Adaptive Espresso vs Standard Profiles)
// ---------------------------------------------------------------------------

void test_resolve_target_yield_hint_adaptive_vs_standard_profiles() {
    const BrewStylePrior open = BrewStylePrior::openAdaptive();
    const BrewStylePrior soup = BrewStylePrior::soup();
    const BrewStylePrior rist = BrewStylePrior::ristretto();

    // 1. [RL] Adaptive Espresso MUST ignore its mutated fallback volumetric target (e.g. 58 g from prior shot)
    //    and return neutral 2.0 * dose (36 g for 18 g, 40 g for 20 g).
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 36.0f, resolveTargetYieldHintG(true, 58.0f, 18.0f, open));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 40.0f, resolveTargetYieldHintG(true, 22.0f, 20.0f, open));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 36.0f, resolveTargetYieldHintG(true, std::numeric_limits<float>::quiet_NaN(), 18.0f, open));

    // 2. Standard profiles MUST honor their configured target yield (58 g Soup, 28 g Ristretto).
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 58.0f, resolveTargetYieldHintG(false, 58.0f, 18.0f, soup));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 28.0f, resolveTargetYieldHintG(false, 28.0f, 18.0f, rist));
    // Clamp extreme standard-profile volumetric targets safely to [15, 85].
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 85.0f, resolveTargetYieldHintG(false, 120.0f, 18.0f, soup));
    // Missing/too-low/NaN standard-profile target falls back to stylePrior.suggestedYieldG(dose).
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, soup.suggestedYieldG(18.0f), resolveTargetYieldHintG(false, 0.0f, 18.0f, soup));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, rist.suggestedYieldG(18.0f), resolveTargetYieldHintG(false, 5.0f, 18.0f, rist));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, soup.suggestedYieldG(17.0f),
                             resolveTargetYieldHintG(false, std::numeric_limits<float>::quiet_NaN(), 17.0f, soup));
}

// ---------------------------------------------------------------------------
// Test 8: Staged Dial-In -> Actor Fine-Tuning History Gate
// ---------------------------------------------------------------------------

void test_staged_actor_history_gating_rules() {
    // No matching bean (Live Assist — No Learning or bean switched) -> ALWAYS empty H_bean.
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(false, false, false, false));
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(false, false, false, true));
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(false, true, false, true));
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(false, true, true, true));

    // Stage 1: Active CPBO Dial-In (not yet converged) -> hold H_bean empty even if flag were set.
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(true, true, false, false));
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(true, true, false, true));

    // Manual dial-in (Dial-In OFF + bean selected + Learn Taste OFF) -> hold H_bean empty!
    TEST_ASSERT_FALSE(shouldUseActorPreferenceHistory(true, false, false, false));

    // Stage 2a: CPBO locally converged -> immediately unlock Actor fine-tuning H_bean.
    TEST_ASSERT_TRUE(shouldUseActorPreferenceHistory(true, true, true, false));
    TEST_ASSERT_TRUE(shouldUseActorPreferenceHistory(true, false, true, false));

    // Stage 2b: Dial-In OFF + bean selected + Learn Taste ON (manual fine-tuning or post-Stop) -> unlock H_bean.
    TEST_ASSERT_TRUE(shouldUseActorPreferenceHistory(true, false, false, true));
    TEST_ASSERT_TRUE(shouldUseActorPreferenceHistory(true, false, true, true));
}

// ---------------------------------------------------------------------------
// Test 4c: Initial Phase-0 Target Seeding & Slew-Dip Prevention
// ---------------------------------------------------------------------------

void test_resolve_initial_live_targets_and_phase0_slew() {
    const PolicySafetyConfig safety{};

    // 1. [RL] Adaptive Espresso MUST ignore fallback curve targets and keep neutral training seed.
    const BrewStylePrior adaptive = BrewStylePrior::openAdaptive();
    const InitialLiveTargets adaptiveInit =
        resolveInitialLiveTargets(true, adaptive, safety, PumpMode::PRESSURE, 10.0f, 1.8f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, adaptiveInit.pressureTargetBar); // 0.5 + 0.5
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.8f, adaptiveInit.flowTargetMlS);     // 8.0 * 0.6
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(adaptiveInit.pumpMode));

    // 2. Standard high-pressure Phase-0 profile (Sir Lancelot's Lever: 10 bar, unconstrained flow=0).
    BrewStylePrior lancelot;
    lancelot.minPressureBar = 1.0f;
    lancelot.maxPressureBar = 10.5f;
    lancelot.minFlowMlS = 0.4f;
    lancelot.maxFlowMlS = 6.5f;
    lancelot.defaultBrewRatio = 51.0f / 20.5f;
    lancelot.primaryPumpMode = StylePumpMode::Adaptive;
    lancelot.defaultTemperatureC = 82.0f;

    const InitialLiveTargets lancelotInit =
        resolveInitialLiveTargets(false, lancelot, safety, PumpMode::PRESSURE, 10.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f, lancelotInit.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.9f, lancelotInit.flowTargetMlS); // unconstrained flow -> 6.5 * 0.6
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(lancelotInit.pumpMode));

    // 3. Standard Flow-mode Phase-0 profile (SOUP: flow=6.0 mL/s, Flow-Only holds pressure ceiling open at pHi=3.5).
    const BrewStylePrior soup = BrewStylePrior::soup();
    const InitialLiveTargets soupInit =
        resolveInitialLiveTargets(false, soup, safety, PumpMode::FLOW, 0.0f, 6.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.5f, soupInit.pressureTargetBar); // Flow-Only holds inactive ceiling at pHi
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, soupInit.flowTargetMlS);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::FLOW), static_cast<int>(soupInit.pumpMode));

    // 4. SIMPLE pump phase falls back cleanly to neutral defaults.
    const InitialLiveTargets simpleInit =
        resolveInitialLiveTargets(false, lancelot, safety, PumpMode::SIMPLE, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, simpleInit.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.9f, simpleInit.flowTargetMlS);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(simpleInit.pumpMode));

    // 5. Boundary & invalid-input clamping: NaN, Inf, negative, and out-of-corridor values.
    const float qNan = std::numeric_limits<float>::quiet_NaN();
    const float posInf = std::numeric_limits<float>::infinity();
    const InitialLiveTargets nanInit =
        resolveInitialLiveTargets(false, lancelot, safety, PumpMode::PRESSURE, qNan, -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, nanInit.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.9f, nanInit.flowTargetMlS);

    const InitialLiveTargets infInit =
        resolveInitialLiveTargets(false, soup, safety, PumpMode::FLOW, posInf, 25.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.5f, infInit.pressureTargetBar); // Flow-Only ceiling at soup maxP=3.5
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f, infInit.flowTargetMlS);     // clamped to soup maxFlowMlS=8.0

    const InitialLiveTargets extremeInit =
        resolveInitialLiveTargets(false, soup, safety, PumpMode::PRESSURE, 99.0f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.5f, extremeInit.pressureTargetBar); // clamped to soup maxP=3.5
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.5f, extremeInit.flowTargetMlS);     // clamped to soup minQ=1.5
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::FLOW), static_cast<int>(extremeInit.pumpMode));

    // 6. Production v9_single ACT1(A3) tick-0 check: seeded Sir Lancelot's Lever has no artificial slew dip!
    std::vector<std::uint8_t> actorBin, a3Bin;
    TEST_ASSERT_TRUE(loadProductionBinaries(actorBin, a3Bin));
    NeubayActorRuntime actor;
    SequenceRbRLEncoder a3;
    TEST_ASSERT_TRUE(actor.loadFromBinary(actorBin.data(), actorBin.size()));
    TEST_ASSERT_TRUE(a3.loadFromBinary(a3Bin.data(), a3Bin.size()));
    NeubayActorWorkspace ws;
    TEST_ASSERT_TRUE(actor.initWorkspace(ws));
    std::vector<float> beanCtx;
    TEST_ASSERT_TRUE(actor.buildRuntimeBeanContextSequence(a3, SequencePrecomputedHistory{}, 20.5f, 51.0f, 0.0f,
                                                           &lancelot, beanCtx));

    LivePolicyTelemetry tel;
    tel.pressureBar = 4.1f;
    tel.pumpFlowMlS = 0.78f;
    tel.beverageFlowGS = 0.0f;
    tel.weightG = 0.0f;
    tel.waterPumpedMl = 0.0f;
    tel.temperatureC = 84.3f;
    tel.elapsedS = 0.276f;
    tel.prevPressureTargetBar = lancelotInit.pressureTargetBar;
    tel.prevFlowTargetMlS = lancelotInit.flowTargetMlS;
    tel.prevYieldStopG = 51.0f;
    tel.targetYieldHintG = 51.0f;
    tel.prevPumpMode = lancelotInit.pumpMode;

    ControlCommand cmd{};
    TEST_ASSERT_TRUE(actor.actSafe(tel, beanCtx.data(), beanCtx.size(), &lancelot, ws, cmd, 0.25f));
    TEST_ASSERT_FALSE(cmd.fallbackUsed);
    TEST_ASSERT_TRUE(cmd.pressureTargetBar >= 9.0f);
    TEST_ASSERT_TRUE(cmd.pressureTargetBar <= 10.5f);
}

// ---------------------------------------------------------------------------
// Test 5: Safety Clamping, Style Corridors, Slew Limits & Non-Finite Rejection
// ---------------------------------------------------------------------------

void test_safety_clamping_slew_limits_and_nan_rejection() {
    std::vector<std::uint8_t> actorBin, h3Bin;
    TEST_ASSERT_TRUE(loadProductionBinaries(actorBin, h3Bin));

    NeubayActorRuntime actor;
    TEST_ASSERT_TRUE(actor.loadFromBinary(actorBin.data(), actorBin.size()));

    const BrewStylePrior soup = BrewStylePrior::soup();
    ControlCommand cmd{};
    const float extremeHigh[4] = {10.0f, 10.0f, 10.0f, -10.0f}; // tries to force high pressure + pressure mode!
    TEST_ASSERT_TRUE(actor.safetyConfig().decodeSafeDualAction(extremeHigh, 1.5f, 3.0f, 54.0f, &soup, cmd, 0.25f));
    // Must obey SOUP Flow mode, hold inactive pressure ceiling at soup maxP (3.5 bar), and enforce flow slew (+1.0 -> 4.0).
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::FLOW), static_cast<int>(cmd.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.5f, cmd.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, cmd.flowTargetMlS);
    TEST_ASSERT_TRUE(cmd.yieldStopG <= actor.safetyConfig().maxYieldStopG);

    // Adaptive dual-limit corridor enforces BOTH pressure slew (+0.75 -> 2.75) and flow slew (+1.0 -> 4.0).
    const BrewStylePrior turbo = BrewStylePrior::modernTurbo();
    TEST_ASSERT_TRUE(actor.safetyConfig().decodeSafeDualAction(extremeHigh, 2.0f, 3.0f, 45.0f, &turbo, cmd, 0.25f));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(cmd.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.75f, cmd.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 4.0f, cmd.flowTargetMlS);

    // Non-finite telemetry MUST be rejected cleanly without corrupting GRU hidden state.
    NeubayActorWorkspace ws;
    TEST_ASSERT_TRUE(actor.initWorkspace(ws));
    std::vector<float> zeroCtx(actor.beanContextDim(), 0.0f);
    LivePolicyTelemetry goodTel;
    TEST_ASSERT_TRUE(actor.actSafe(goodTel, zeroCtx.data(), zeroCtx.size(), &soup, ws, cmd, 0.25f));
    const std::vector<float> savedHidden = ws.hidden;

    LivePolicyTelemetry nanTel = goodTel;
    nanTel.pressureBar = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(actor.actSafe(nanTel, zeroCtx.data(), zeroCtx.size(), &soup, ws, cmd, 0.25f));
    for (std::size_t i = 0; i < savedHidden.size(); ++i) {
        TEST_ASSERT_EQUAL_FLOAT(savedHidden[i], ws.hidden[i]);
    }
}

// ---------------------------------------------------------------------------
// Test 6: Bundled Release Fallback & Zero-Trust LittleFS Override Resolution
// ---------------------------------------------------------------------------

void test_paired_loader_override_and_bundled_fallback() {
    std::vector<std::uint8_t> actorBin, a3Bin;
    TEST_ASSERT_TRUE(loadProductionBinaries(actorBin, a3Bin));
    const std::vector<std::uint8_t> legacyH3Bin = makeSyntheticH3V1Binary(8u, 32u);

    const NeubayModelSource emptySrc{nullptr, 0u};
    const NeubayModelSource bundledActor{actorBin.data(), actorBin.size()};
    const NeubayModelSource bundledA3{a3Bin.data(), a3Bin.size()};
    const NeubayModelSource legacyH3Src{legacyH3Bin.data(), legacyH3Bin.size()};

    NeubayActorRuntime actor;
    PreferenceH3Encoder h3;
    SequenceRbRLEncoder a3;
    NeubayPairLoadResult res;

    // 1. No LittleFS overrides -> loads cleanly from bundled firmware defaults (v9_single + A3E1).
    TEST_ASSERT_TRUE(
        loadVerifiedNeubayWithEncoder(emptySrc, bundledActor, emptySrc, bundledA3, actor, h3, a3, res));
    TEST_ASSERT_TRUE(res.loaded);
    TEST_ASSERT_TRUE(res.usedSequenceA3);
    TEST_ASSERT_TRUE(a3.isLoaded());
    TEST_ASSERT_FALSE(h3.isLoaded());
    TEST_ASSERT_FALSE(res.usedActorOverride);
    TEST_ASSERT_FALSE(res.usedH3Override);
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(actorBin.size()),
                             static_cast<std::uint32_t>(res.activeActorBytes));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(a3Bin.size()),
                             static_cast<std::uint32_t>(res.activeH3Bytes));

    // 2. Valid LittleFS override takes precedence over bundled default.
    TEST_ASSERT_TRUE(
        loadVerifiedNeubayWithEncoder(bundledActor, bundledActor, emptySrc, bundledA3, actor, h3, a3, res));
    TEST_ASSERT_TRUE(res.loaded);
    TEST_ASSERT_TRUE(res.usedActorOverride);
    TEST_ASSERT_FALSE(res.usedH3Override);

    // 3. Corrupted LittleFS override is rejected and seamlessly falls back to bundled default.
    std::vector<std::uint8_t> badActor = actorBin;
    badActor[badActor.size() / 2] ^= 0x04u;
    std::vector<std::uint8_t> badA3 = a3Bin;
    badA3[badA3.size() / 2] ^= 0x08u;
    const NeubayModelSource badActorSrc{badActor.data(), badActor.size()};
    const NeubayModelSource badA3Src{badA3.data(), badA3.size()};

    TEST_ASSERT_TRUE(
        loadVerifiedNeubayWithEncoder(badActorSrc, bundledActor, badA3Src, bundledA3, actor, h3, a3, res));
    TEST_ASSERT_TRUE(res.loaded);
    TEST_ASSERT_TRUE(res.usedSequenceA3);
    TEST_ASSERT_FALSE(res.usedActorOverride);
    TEST_ASSERT_FALSE(res.usedH3Override);

    // 4. Zero-trust Actor(A3) <-> H3R1 type mismatch MUST be rejected & fall back atomically to bundled A3E1!
    TEST_ASSERT_TRUE(
        loadVerifiedNeubayWithEncoder(emptySrc, bundledActor, legacyH3Src, bundledA3, actor, h3, a3, res));
    TEST_ASSERT_TRUE(res.loaded);
    TEST_ASSERT_TRUE(res.usedSequenceA3);
    TEST_ASSERT_FALSE(res.usedH3Override);
    // And with no bundled fallback, mismatched (ACT1(A3), H3R1) MUST fail cleanly!
    TEST_ASSERT_FALSE(
        loadVerifiedNeubayWithEncoder(bundledActor, emptySrc, legacyH3Src, emptySrc, actor, h3, a3, res));
    TEST_ASSERT_FALSE(res.loaded);
    TEST_ASSERT_FALSE(actor.isLoaded());
    TEST_ASSERT_FALSE(h3.isLoaded());
    TEST_ASSERT_FALSE(a3.isLoaded());

    // 5. Both missing/corrupted -> fails cleanly (leaves runtimes unloaded for 3D static BO fallback).
    TEST_ASSERT_FALSE(loadVerifiedNeubayWithEncoder(badActorSrc, emptySrc, badA3Src, emptySrc, actor, h3, a3, res));
    TEST_ASSERT_FALSE(res.loaded);
    TEST_ASSERT_FALSE(actor.isLoaded());
    TEST_ASSERT_FALSE(h3.isLoaded());
    TEST_ASSERT_FALSE(a3.isLoaded());
}

// ---------------------------------------------------------------------------
// Test 10: H3-v2 Interaction Prior Binary Loading, Exact Scoring & Zero-Trust Rejection
// ---------------------------------------------------------------------------

void test_h3_v2_interaction_prior_load_scoring_and_tamper() {
    const std::vector<std::uint8_t> h3V1Bin = makeSyntheticH3V1Binary(8u, 32u);

    PreferenceH3Encoder h3V1;
    TEST_ASSERT_TRUE(h3V1.loadFromBinary(h3V1Bin.data(), h3V1Bin.size()));
    TEST_ASSERT_FALSE(h3V1.hasInteractionPrior());
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(h3V1.interactionHiddenDim()));

    auto appendU32 = [](std::vector<std::uint8_t> &buf, std::uint32_t v) {
        buf.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
        buf.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
    };
    auto appendF32 = [&](std::vector<std::uint8_t> &buf, float v) {
        std::uint32_t bits = 0u;
        std::memcpy(&bits, &v, sizeof(float));
        appendU32(buf, bits);
    };
    auto finalizeH3Header = [](std::vector<std::uint8_t> &buf, std::uint32_t flags) {
        const std::uint32_t payloadLen = static_cast<std::uint32_t>(buf.size() - BIN_HEADER_SIZE);
        const std::uint32_t crc = computeBinaryCrc32(buf.data() + BIN_HEADER_SIZE, payloadLen);
        auto writeU32 = [&](std::size_t off, std::uint32_t v) {
            buf[off + 0u] = static_cast<std::uint8_t>(v & 0xFFu);
            buf[off + 1u] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
            buf[off + 2u] = static_cast<std::uint8_t>((v >> 16u) & 0xFFu);
            buf[off + 3u] = static_cast<std::uint8_t>((v >> 24u) & 0xFFu);
        };
        writeU32(8u, flags);
        writeU32(12u, payloadLen);
        writeU32(16u, crc);
    };

    const std::uint32_t baseFlags = static_cast<std::uint32_t>(h3V1Bin[8]) |
                                    (static_cast<std::uint32_t>(h3V1Bin[9]) << 8u) |
                                    (static_cast<std::uint32_t>(h3V1Bin[10]) << 16u) |
                                    (static_cast<std::uint32_t>(h3V1Bin[11]) << 24u);
    const std::uint32_t v2Flags = baseFlags | H3_FLAG_HAS_INTERACTION_PRIOR;

    // Build a deterministic H3-v2 binary (hInt = 4) appending g_int weights to the production H3R1 payload.
    constexpr std::size_t kHInt = 4u;
    std::vector<float> iw1(kHInt * REWARD_FEATURE_DIM, 0.0f);
    for (std::size_t j = 0; j < kHInt; ++j) {
        for (std::size_t k = 0; k < REWARD_FEATURE_DIM; ++k) {
            iw1[j * REWARD_FEATURE_DIM + k] = 0.05f * static_cast<float>(static_cast<int>((j + 1u) * (k % 5u)) - 4);
        }
    }
    const std::array<float, kHInt> ib1 = {0.10f, -0.20f, 0.05f, 0.15f};
    const std::array<float, kHInt> ilnW = {1.10f, 0.90f, 1.05f, 0.95f};
    const std::array<float, kHInt> ilnB = {0.02f, -0.04f, 0.03f, -0.01f};
    const std::array<float, kHInt> iw2 = {0.35f, -0.25f, 0.40f, -0.15f};
    const float ib2 = 0.12f;

    std::vector<std::uint8_t> h3V2Bin = h3V1Bin;
    appendU32(h3V2Bin, static_cast<std::uint32_t>(kHInt));
    for (float v : iw1) appendF32(h3V2Bin, v);
    for (float v : ib1) appendF32(h3V2Bin, v);
    for (float v : ilnW) appendF32(h3V2Bin, v);
    for (float v : ilnB) appendF32(h3V2Bin, v);
    for (float v : iw2) appendF32(h3V2Bin, v);
    appendF32(h3V2Bin, ib2);
    finalizeH3Header(h3V2Bin, v2Flags);

    PreferenceH3Encoder h3V2;
    TEST_ASSERT_TRUE(h3V2.loadFromBinary(h3V2Bin.data(), h3V2Bin.size()));
    TEST_ASSERT_TRUE(h3V2.isLoaded());
    TEST_ASSERT_TRUE(h3V2.hasInteractionPrior());
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(kHInt),
                             static_cast<std::uint32_t>(h3V2.interactionHiddenDim()));

    // Verify exact closed-form cold score delta g_int(x_std) / temperature.
    const RewardShotFeatures22 feat = {
        2.4f, 18.5f, 28.0f, 6.2f, 1.8f, 1.2f, 1.9f, 2.3f, 1.1f, 8.8f, 6.9f,
        2.1f, 0.25f, 93.0f, 0.62f, 0.88f, 0.18f, 1.15f, 0.09f, 0.14f, 0.35f, 0.0f,
    };
    std::array<double, REWARD_FEATURE_DIM> xStd{};
    TEST_ASSERT_TRUE(h3V2.standardize(feat, xStd));
    std::array<double, kHInt> pre{};
    double mean = 0.0;
    for (std::size_t j = 0; j < kHInt; ++j) {
        double acc = static_cast<double>(ib1[j]);
        for (std::size_t k = 0; k < REWARD_FEATURE_DIM; ++k) {
            acc += xStd[k] * static_cast<double>(iw1[j * REWARD_FEATURE_DIM + k]);
        }
        pre[j] = acc;
        mean += acc;
    }
    mean /= static_cast<double>(kHInt);
    double var = 0.0;
    for (std::size_t j = 0; j < kHInt; ++j) {
        const double d = pre[j] - mean;
        var += d * d;
    }
    var /= static_cast<double>(kHInt);
    const double invStd = 1.0 / std::sqrt(var + 1e-5);
    double expectedGInt = static_cast<double>(ib2);
    for (std::size_t j = 0; j < kHInt; ++j) {
        const double ln = (pre[j] - mean) * invStd * static_cast<double>(ilnW[j]) + static_cast<double>(ilnB[j]);
        const double silu = ln / (1.0 + std::exp(-ln));
        expectedGInt += silu * static_cast<double>(iw2[j]);
    }

    double sV1 = 0.0, sV2 = 0.0;
    TEST_ASSERT_TRUE(h3V1.scoreRaw(feat, BeanPreferenceHistory{}, sV1));
    TEST_ASSERT_TRUE(h3V2.scoreRaw(feat, BeanPreferenceHistory{}, sV2));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, expectedGInt, sV2 - sV1);
    TEST_ASSERT_TRUE(std::fabs(expectedGInt) > 1e-3);

    double sV1Cal = 0.0, sV2Cal = 0.0;
    TEST_ASSERT_TRUE(h3V1.score(feat, BeanPreferenceHistory{}, sV1Cal));
    TEST_ASSERT_TRUE(h3V2.score(feat, BeanPreferenceHistory{}, sV2Cal));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, expectedGInt / static_cast<double>(h3V2.temperature()), sV2Cal - sV1Cal);

    // Zero-trust rejections: flag set without payload, hInt out of [4, 256], truncated, trailing, and NaN weight.
    {
        auto flagOnly = h3V1Bin;
        finalizeH3Header(flagOnly, v2Flags);
        PreferenceH3Encoder bad;
        TEST_ASSERT_FALSE(bad.loadFromBinary(flagOnly.data(), flagOnly.size()));
    }
    {
        auto badSmall = h3V2Bin;
        const std::size_t metaOff = h3V1Bin.size();
        badSmall[metaOff] = 3u; // hInt = 3 < 4
        finalizeH3Header(badSmall, v2Flags);
        PreferenceH3Encoder bad;
        TEST_ASSERT_FALSE(bad.loadFromBinary(badSmall.data(), badSmall.size()));
    }
    {
        auto truncated = h3V2Bin;
        truncated.resize(truncated.size() - 4u);
        finalizeH3Header(truncated, v2Flags);
        PreferenceH3Encoder bad;
        TEST_ASSERT_FALSE(bad.loadFromBinary(truncated.data(), truncated.size()));
    }
    {
        auto trailing = h3V2Bin;
        appendF32(trailing, 0.0f);
        finalizeH3Header(trailing, v2Flags);
        PreferenceH3Encoder bad;
        TEST_ASSERT_FALSE(bad.loadFromBinary(trailing.data(), trailing.size()));
    }
    {
        auto nanWeight = h3V2Bin;
        const float qNan = std::numeric_limits<float>::quiet_NaN();
        std::memcpy(nanWeight.data() + nanWeight.size() - 4u, &qNan, sizeof(float));
        finalizeH3Header(nanWeight, v2Flags);
        PreferenceH3Encoder bad;
        TEST_ASSERT_FALSE(bad.loadFromBinary(nanWeight.data(), nanWeight.size()));
    }
}

// ---------------------------------------------------------------------------
// Test 11: 3-Mode Control Override & Single-Mode Open-Ceiling Semantics
// ---------------------------------------------------------------------------

void test_three_mode_control_override_and_single_mode_ceilings() {
    // 1. Zero-trust sanitization and key round-trips.
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<std::uint8_t>(sanitizeControlModeOverride(0u)));
    TEST_ASSERT_EQUAL_UINT8(1u, static_cast<std::uint8_t>(sanitizeControlModeOverride(1u)));
    TEST_ASSERT_EQUAL_UINT8(2u, static_cast<std::uint8_t>(sanitizeControlModeOverride(2u)));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<std::uint8_t>(sanitizeControlModeOverride(99u)));
    TEST_ASSERT_EQUAL_STRING("adaptive", controlModeOverrideKey(StylePumpMode::Adaptive));
    TEST_ASSERT_EQUAL_STRING("pressure_only", controlModeOverrideKey(StylePumpMode::Pressure));
    TEST_ASSERT_EQUAL_STRING("flow_only", controlModeOverrideKey(StylePumpMode::Flow));

    StylePumpMode parsed = StylePumpMode::Adaptive;
    TEST_ASSERT_TRUE(parseControlModeOverrideKey("adaptive", parsed));
    TEST_ASSERT_EQUAL_UINT8(0u, static_cast<std::uint8_t>(parsed));
    TEST_ASSERT_TRUE(parseControlModeOverrideKey("pressure_only", parsed));
    TEST_ASSERT_EQUAL_UINT8(1u, static_cast<std::uint8_t>(parsed));
    TEST_ASSERT_TRUE(parseControlModeOverrideKey("flow_only", parsed));
    TEST_ASSERT_EQUAL_UINT8(2u, static_cast<std::uint8_t>(parsed));
    TEST_ASSERT_FALSE(parseControlModeOverrideKey(nullptr, parsed));
    TEST_ASSERT_FALSE(parseControlModeOverrideKey("turbo", parsed));

    // 2. applyControlModeOverride preserves corridor while pinning primaryPumpMode.
    const BrewStylePrior open = BrewStylePrior::openAdaptive();
    const BrewStylePrior press = applyControlModeOverride(open, StylePumpMode::Pressure);
    const BrewStylePrior flow = applyControlModeOverride(open, StylePumpMode::Flow);
    TEST_ASSERT_EQUAL_UINT8(1u, static_cast<std::uint8_t>(press.primaryPumpMode));
    TEST_ASSERT_EQUAL_UINT8(2u, static_cast<std::uint8_t>(flow.primaryPumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, open.maxPressureBar, press.maxPressureBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, open.maxFlowMlS, flow.maxFlowMlS);

    // 3. Single-mode ceiling lock holds inactive ceiling at qHi (Pressure-Only) or pHi (Flow-Only), never zeroed.
    const PolicySafetyConfig safety{};
    ControlCommand cmd{};
    const float tryFlowLowQ[4] = {0.2f, -1.0f, 0.0f, 0.95f};
    TEST_ASSERT_TRUE(safety.decodeSafeDualAction(tryFlowLowQ, 6.0f, 1.0f, 36.0f, &press, cmd, 0.25f));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(cmd.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f, cmd.flowTargetMlS);

    const float tryPressLowP[4] = {-1.0f, -0.2f, 0.0f, -0.95f};
    TEST_ASSERT_TRUE(safety.decodeSafeDualAction(tryPressLowP, 2.0f, 3.5f, 36.0f, &flow, cmd, 0.25f));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::FLOW), static_cast<int>(cmd.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.5f, cmd.pressureTargetBar);

    const InitialLiveTargets initP = resolveInitialLiveTargets(false, press, safety, PumpMode::FLOW, 6.0f, 2.0f);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::PRESSURE), static_cast<int>(initP.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, initP.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f, initP.flowTargetMlS);

    const InitialLiveTargets initF = resolveInitialLiveTargets(false, flow, safety, PumpMode::PRESSURE, 4.0f, 2.5f);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PumpMode::FLOW), static_cast<int>(initF.pumpMode));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.5f, initF.pressureTargetBar);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.5f, initF.flowTargetMlS);
}

// ---------------------------------------------------------------------------
// Test 12: A3E1 v2 Causal-TCN-13D + term_11d Decode, Inference & Tamper Rejection
// ---------------------------------------------------------------------------

void test_a3_tcn_v2_synthetic_load_encode_and_zero_trust_rejection() {
    auto makeTcnBin = [](std::uint32_t kSz, std::uint32_t dil2) {
        constexpr std::size_t H = 4u, E = 4u, PH = 4u;
        constexpr std::size_t inD = SEQ_REWARD_V2_IN_DIM;
        constexpr std::size_t termD = SEQ_REWARD_V2_TERM_DIM;
        constexpr std::size_t sumD = 2u * H + termD;
        std::vector<std::uint8_t> buf(BIN_HEADER_SIZE, 0u);
        auto appendU32 = [&](std::uint32_t v) {
            buf.push_back(static_cast<std::uint8_t>(v & 0xFFu));
            buf.push_back(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
            buf.push_back(static_cast<std::uint8_t>((v >> 16u) & 0xFFu));
            buf.push_back(static_cast<std::uint8_t>((v >> 24u) & 0xFFu));
        };
        auto appendF32 = [&](float v) {
            std::uint32_t bits = 0u;
            std::memcpy(&bits, &v, sizeof(float));
            appendU32(bits);
        };
        auto appendZeros = [&](std::size_t n, float val = 0.0f) {
            for (std::size_t i = 0; i < n; ++i) appendF32(val);
        };
        // A3_META_STRUCT (<6I5f)
        appendU32(static_cast<std::uint32_t>(inD));
        appendU32(static_cast<std::uint32_t>(termD));
        appendU32(static_cast<std::uint32_t>(H));
        appendU32(static_cast<std::uint32_t>(E));
        appendU32(static_cast<std::uint32_t>(PH));
        appendU32(10u);
        appendF32(0.0f);  // log_lengthscale
        appendF32(1.0f);  // kernel_weight
        appendF32(1.5f);  // temperature
        appendF32(2.0f);  // prior_strength
        appendF32(0.25f); // local_prior_decay
        // A3_TCN_META_STRUCT (<2I) + step_skip
        appendU32(kSz);
        appendU32(dil2);
        appendZeros(H * inD, 0.05f); // step_skip_w
        appendZeros(H, 0.01f);       // step_skip_b
        // step_fc1 (H, kSz*inD), ln1, step_fc2 (H, kSz*H), ln2, step_rew
        appendZeros(H * kSz * inD, 0.02f);
        appendZeros(H, 0.0f);
        appendZeros(H, 1.0f);
        appendZeros(H, 0.0f);
        appendZeros(H * kSz * H, 0.03f);
        appendZeros(H, 0.0f);
        appendZeros(H, 1.0f);
        appendZeros(H, 0.0f);
        appendZeros(H, 0.25f);
        appendF32(0.05f);
        // term_fc1, ln, term_fc2
        appendZeros(H * sumD, 0.02f);
        appendZeros(H, 0.0f);
        appendZeros(H, 1.0f);
        appendZeros(H, 0.0f);
        appendZeros(H, 0.2f);
        appendF32(-0.1f);
        // base_fc, ln
        appendZeros(E * sumD, 0.03f);
        appendZeros(E, 0.0f);
        appendZeros(E, 1.0f);
        appendZeros(E, 0.0f);
        // phi_fc1, ln, phi_fc2
        appendZeros(PH * 2u * E, 0.04f);
        appendZeros(PH, 0.0f);
        appendZeros(PH, 1.0f);
        appendZeros(PH, 0.0f);
        appendZeros(E * PH, 0.05f);
        appendZeros(E, 0.0f);

        const std::uint32_t payloadLen = static_cast<std::uint32_t>(buf.size() - BIN_HEADER_SIZE);
        const std::uint32_t crc = computeBinaryCrc32(buf.data() + BIN_HEADER_SIZE, payloadLen);
        auto writeU32 = [&](std::size_t off, std::uint32_t v) {
            buf[off + 0u] = static_cast<std::uint8_t>(v & 0xFFu);
            buf[off + 1u] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
            buf[off + 2u] = static_cast<std::uint8_t>((v >> 16u) & 0xFFu);
            buf[off + 3u] = static_cast<std::uint8_t>((v >> 24u) & 0xFFu);
        };
        writeU32(0u, A3_BIN_MAGIC);
        writeU32(4u, BIN_FORMAT_VERSION);
        writeU32(8u, A3_FLAG_TCN_V2);
        writeU32(12u, payloadLen);
        writeU32(16u, crc);
        return buf;
    };

    const auto goodBin = makeTcnBin(5u, 2u);
    SequenceRbRLEncoder tcn;
    TEST_ASSERT_TRUE(tcn.loadFromBinary(goodBin.data(), goodBin.size()));
    TEST_ASSERT_TRUE(tcn.isLoaded());
    TEST_ASSERT_TRUE(tcn.isTcnV2());
    TEST_ASSERT_EQUAL_UINT8(2u, tcn.featureVersion());
    TEST_ASSERT_EQUAL_UINT32(13u, static_cast<std::uint32_t>(tcn.inDim()));
    TEST_ASSERT_EQUAL_UINT32(11u, static_cast<std::uint32_t>(tcn.termDim()));
    TEST_ASSERT_EQUAL_UINT32(5u, static_cast<std::uint32_t>(tcn.tcnKernelSize()));
    TEST_ASSERT_EQUAL_UINT32(2u, static_cast<std::uint32_t>(tcn.tcnDilation2()));

    // Build synthetic shot with valid pumpFlowMlS and verify v2 extraction + encoding.
    std::vector<RewardTrajectorySample> smps(40u);
    float wAcc = 0.0f;
    for (std::size_t i = 0; i < smps.size(); ++i) {
        smps[i].elapsedS = 0.25f * static_cast<float>(i);
        smps[i].pressureBar = (i < 8u) ? 1.8f : 2.1f;
        smps[i].beverageFlowGS = (i < 8u) ? 0.0f : 2.3f;
        wAcc += 0.25f * smps[i].beverageFlowGS;
        smps[i].weightG = wAcc;
        smps[i].temperatureC = 91.0f;
        smps[i].valveOpen = true;
        smps[i].pumpFlowMlS = (i < 8u) ? 3.2f : 2.5f;
    }
    SequenceShotObservation obsV2{};
    TEST_ASSERT_TRUE(extractSequenceTrajectory(smps.data(), smps.size(), 18.0f, obsV2, 2.0f, 2u));
    TEST_ASSERT_EQUAL_UINT32(13u, static_cast<std::uint32_t>(obsV2.inDim));
    TEST_ASSERT_EQUAL_UINT32(11u, static_cast<std::uint32_t>(obsV2.termDim));

    SequencePrecomputedShot encoded{};
    TEST_ASSERT_TRUE(tcn.encodeTrajectory(obsV2, encoded));
    TEST_ASSERT_TRUE(encoded.isValid(tcn.embDim()));

    // Mismatched v1 obs MUST be rejected by v2 encoder cleanly.
    SequenceShotObservation obsV1{};
    TEST_ASSERT_TRUE(extractSequenceTrajectory(smps.data(), smps.size(), 18.0f, obsV1, 2.0f, 1u));
    TEST_ASSERT_FALSE(tcn.encodeTrajectory(obsV1, encoded));

    // Missing (NaN) pumpFlowMlS MUST fail v2 extraction while v1 still succeeds.
    for (auto &s : smps) s.pumpFlowMlS = std::numeric_limits<float>::quiet_NaN();
    TEST_ASSERT_FALSE(extractSequenceTrajectory(smps.data(), smps.size(), 18.0f, obsV2, 2.0f, 2u));
    TEST_ASSERT_TRUE(extractSequenceTrajectory(smps.data(), smps.size(), 18.0f, obsV1, 2.0f, 1u));

    // Zero-trust rejection of bad kernel/dilation and truncated payloads.
    const auto badKernelBin = makeTcnBin(3u, 2u);
    SequenceRbRLEncoder bad;
    TEST_ASSERT_FALSE(bad.loadFromBinary(badKernelBin.data(), badKernelBin.size()));
    const auto badDilBin = makeTcnBin(5u, 4u);
    TEST_ASSERT_FALSE(bad.loadFromBinary(badDilBin.data(), badDilBin.size()));
    auto truncBin = goodBin;
    truncBin.resize(truncBin.size() - 4u);
    TEST_ASSERT_FALSE(bad.loadFromBinary(truncBin.data(), truncBin.size()));
}

static BrewStylePrior parseStylePriorFromJson(const JsonVal &spObj) {
    BrewStylePrior sp = BrewStylePrior::openAdaptive();
    sp.minPressureBar = static_cast<float>(spObj.at("min_pressure_bar").num);
    sp.maxPressureBar = static_cast<float>(spObj.at("max_pressure_bar").num);
    sp.minFlowMlS = static_cast<float>(spObj.at("min_flow_ml_s").num);
    sp.maxFlowMlS = static_cast<float>(spObj.at("max_flow_ml_s").num);
    sp.defaultBrewRatio = static_cast<float>(spObj.at("default_brew_ratio").num);
    const int modeInt = static_cast<int>(std::llround(spObj.at("primary_pump_mode").num));
    sp.primaryPumpMode = (modeInt == 2) ? StylePumpMode::Flow
                                        : ((modeInt == 1) ? StylePumpMode::Pressure : StylePumpMode::Adaptive);
    sp.defaultTemperatureC = static_cast<float>(spObj.at("default_temperature_c").num);
    return sp;
}

static void test_stackelberg_fvs1_and_candidate_a_golden_parity(void) {
    // 1. Load production models/rl/fv.bin and verify zero-trust header/CRC32/Ed25519 checks.
    std::vector<std::uint8_t> fvBytes;
    TEST_ASSERT_TRUE(loadFirstExistingBytes(
        {"models/rl/fv.bin", "../models/rl/fv.bin", "../espressorl/src/espresso_rl/models/rl/fv.bin"}, fvBytes));

    FollowerValueSurface fv;
    TEST_ASSERT_TRUE(fv.loadFromBinary(fvBytes.data(), fvBytes.size()));
    TEST_ASSERT_TRUE(fv.isLoaded());
    TEST_ASSERT_EQUAL_UINT32(8u, static_cast<std::uint32_t>(fv.inputDim()));
    TEST_ASSERT_EQUAL_UINT32(64u, static_cast<std::uint32_t>(fv.hiddenDim()));
    TEST_ASSERT_EQUAL_UINT32(0u, static_cast<std::uint32_t>(fv.historyDim()));

    // 1-bit payload tamper MUST fail CRC32 cleanly.
    auto badFv = fvBytes;
    badFv[fvBytes.size() / 2u] ^= 0x01u;
    FollowerValueSurface bad;
    TEST_ASSERT_FALSE(bad.loadFromBinary(badFv.data(), badFv.size()));
    TEST_ASSERT_FALSE(bad.isLoaded());

    // Truncation MUST fail.
    TEST_ASSERT_FALSE(bad.loadFromBinary(fvBytes.data(), fvBytes.size() - 4u));

    // Ed25519 signing + verification + tamper/wrong-key/unsigned rejection on FVS1.
    std::uint8_t seed[ED25519_SEED_BYTES]{};
    for (std::size_t i = 0; i < ED25519_SEED_BYTES; ++i) {
        seed[i] = static_cast<std::uint8_t>(0x31u + i);
    }
    std::uint8_t pubKey[ED25519_PUBLIC_KEY_BYTES]{};
    TEST_ASSERT_TRUE(ed25519DerivePublicKey(seed, pubKey));

    // Unsigned binary rejected when requireSignature=true.
    TEST_ASSERT_FALSE(bad.loadFromBinary(fvBytes.data(), fvBytes.size(), pubKey, true));

    // Sign FVS1 buffer (set BIN_FLAG_SIGNED in flags word and append 64-byte signature).
    std::vector<std::uint8_t> signedFv = fvBytes;
    signedFv[8u] |= static_cast<std::uint8_t>(BIN_FLAG_SIGNED & 0xFFu);
    std::uint8_t sig[ED25519_SIGNATURE_BYTES]{};
    TEST_ASSERT_TRUE(ed25519Sign(seed, signedFv.data(), signedFv.size(), sig));
    signedFv.insert(signedFv.end(), sig, sig + ED25519_SIGNATURE_BYTES);

    FollowerValueSurface fvSigned;
    TEST_ASSERT_TRUE(fvSigned.loadFromBinary(signedFv.data(), signedFv.size(), pubKey, true));
    TEST_ASSERT_TRUE(fvSigned.isLoaded());

    // Flip 1 bit of signature -> rejected.
    auto badSigFv = signedFv;
    badSigFv.back() ^= 0x01u;
    TEST_ASSERT_FALSE(bad.loadFromBinary(badSigFv.data(), badSigFv.size(), pubKey, true));

    // Wrong pubkey -> rejected.
    std::uint8_t wrongPub[ED25519_PUBLIC_KEY_BYTES]{};
    std::memcpy(wrongPub, pubKey, sizeof(wrongPub));
    wrongPub[0] ^= 0xFFu;
    TEST_ASSERT_FALSE(bad.loadFromBinary(signedFv.data(), signedFv.size(), wrongPub, true));

    // 2. Load Python golden parity fixture and verify bit-exact parity across FVS1 + Kalman + Candidate A.
    std::string jsonText;
    const std::vector<std::string> fixturePaths = {
        "../espressorl/tests/fixtures/esp32_stackelberg_outer_golden_v1.json",
        "../../espressorl/tests/fixtures/esp32_stackelberg_outer_golden_v1.json",
    };
    bool foundFixture = false;
    for (const auto &p : fixturePaths) {
        if (readFileText(p, jsonText)) {
            foundFixture = true;
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(foundFixture, "Missing esp32_stackelberg_outer_golden_v1.json");
    JsonVal root;
    JsonParser parser(jsonText);
    TEST_ASSERT_TRUE(parser.parse(root));
    TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(root.at("fv_bin_bytes").num),
                             static_cast<std::uint32_t>(fvBytes.size()));

    // 2a. Verify FVS1 point + 5-pt Gauss-Hermite predictions across all golden style cases + invalid-input guards.
    FollowerValuePrediction badPred{};
    FollowerValueSurface unloadedFv;
    TEST_ASSERT_FALSE(unloadedFv.predict(0.0, 18.0, BrewStylePrior::openAdaptive(), badPred));
    TEST_ASSERT_FALSE(fv.predict(std::numeric_limits<double>::quiet_NaN(), 18.0, BrewStylePrior::openAdaptive(), badPred));
    TEST_ASSERT_FALSE(fv.predict(0.0, std::numeric_limits<double>::quiet_NaN(), BrewStylePrior::openAdaptive(), badPred));
    TEST_ASSERT_FALSE(fv.expectedValueUnderGaussianLogG0(0.0, std::numeric_limits<double>::quiet_NaN(), 18.0,
                                                         BrewStylePrior::openAdaptive(), badPred));

    double maxFvDiff = 0.0;
    for (const auto &c : root.at("fv_cases").arr) {
        const BrewStylePrior sp = parseStylePriorFromJson(c.at("style_prior"));
        const double lg = c.at("log_g0").num;
        const double stdLg = c.at("std_log_g0").num;
        const double dose = c.at("dose_g").num;

        FollowerValuePrediction ptPred{};
        TEST_ASSERT_TRUE(fv.predict(lg, dose, sp, ptPred));
        const auto &expPt = c.at("point");
        maxFvDiff = std::max(maxFvDiff, std::fabs(ptPred.expectedReward - expPt.at("expected_reward").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ptPred.rewardStd - expPt.at("reward_std").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ptPred.timeoutProb - expPt.at("timeout_prob").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ptPred.expectedDurationS - expPt.at("expected_duration_s").num));
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expPt.at("expected_reward").num, ptPred.expectedReward);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expPt.at("reward_std").num, ptPred.rewardStd);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expPt.at("timeout_prob").num, ptPred.timeoutProb);
        TEST_ASSERT_DOUBLE_WITHIN(1e-3, expPt.at("expected_duration_s").num, ptPred.expectedDurationS);

        FollowerValuePrediction ghPred{};
        TEST_ASSERT_TRUE(fv.expectedValueUnderGaussianLogG0(lg, stdLg, dose, sp, ghPred));
        const auto &expGh = c.at("gauss_hermite");
        maxFvDiff = std::max(maxFvDiff, std::fabs(ghPred.expectedReward - expGh.at("expected_reward").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ghPred.rewardStd - expGh.at("reward_std").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ghPred.timeoutProb - expGh.at("timeout_prob").num));
        maxFvDiff = std::max(maxFvDiff, std::fabs(ghPred.expectedDurationS - expGh.at("expected_duration_s").num));
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expGh.at("expected_reward").num, ghPred.expectedReward);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expGh.at("reward_std").num, ghPred.rewardStd);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, expGh.at("timeout_prob").num, ghPred.timeoutProb);
        TEST_ASSERT_DOUBLE_WITHIN(1e-3, expGh.at("expected_duration_s").num, ghPred.expectedDurationS);
    }
    const auto fvBenchStart = std::chrono::steady_clock::now();
    const BrewStylePrior benchSp = BrewStylePrior::openAdaptive();
    double benchSink = 0.0;
    for (int it = 0; it < 1000; ++it) {
        FollowerValuePrediction bp{};
        TEST_ASSERT_TRUE(fv.predict(-0.5 + 0.001 * static_cast<double>(it), 20.0, benchSp, bp));
        benchSink += bp.expectedReward;
    }
    const double fvUsPerCall =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - fvBenchStart).count() / 1000.0;
    TEST_ASSERT_TRUE(std::isfinite(benchSink));
    std::printf("[Parity] FVS1 FP32 max_abs_diff vs Python = %.3e (host %.2f us/call)\n", maxFvDiff, fvUsPerCall);

    // 2b. Verify end-to-end Candidate A 2D [grind, dose] scenarios (Kalman + Outlier + Aging + Laplace Residual GP).
    for (const auto &sc : root.at("scenarios").arr) {
        const BrewStylePrior sp = parseStylePriorFromJson(sc.at("style_prior"));
        const auto &cfgObj = sc.at("config");
        StackelbergStepConfig cfg;
        cfg.grindMin = cfgObj.at("grind_min").num;
        cfg.grindMax = cfgObj.at("grind_max").num;
        cfg.grindResolution = cfgObj.at("grind_resolution").num;
        cfg.doseMinG = cfgObj.at("dose_min_g").num;
        cfg.doseMaxG = cfgObj.at("dose_max_g").num;
        cfg.doseResolutionG = cfgObj.at("dose_resolution_g").num;
        cfg.higherIsCoarser = sc.at("higher_is_coarser").b;
        cfg.maxGrindStepUncalibrated = cfgObj.at("max_grind_step_uncalibrated").num;
        cfg.maxGrindStepCalibrated = cfgObj.at("max_grind_step_calibrated").num;

        std::vector<StackelbergShotPoint> pts;
        for (const auto &po : sc.at("points").arr) {
            StackelbergShotPoint p;
            p.grindStep = po.at("grind_step").num;
            p.doseG = po.at("dose_g").num;
            p.targetYieldG = po.at("target_yield_g").num;
            p.timestampS = po.at("timestamp_s").num;
            p.hasObservedLogG0 = po.at("has_observed_log_g0").b;
            p.observedLogG0 = po.at("observed_log_g0").num;
            pts.push_back(p);
        }
        std::vector<ComparisonPair> comps;
        for (const auto &co : sc.at("comparisons").arr) {
            ComparisonPair cp;
            cp.newIdx = static_cast<std::size_t>(std::llround(co.at("new_idx").num));
            cp.anchorIdx = static_cast<std::size_t>(std::llround(co.at("anchor_idx").num));
            const std::string &lbl = co.at("label").str;
            cp.label = (lbl == "new_better")
                           ? PreferenceLabel::NEW_BETTER
                           : ((lbl == "anchor_better") ? PreferenceLabel::ANCHOR_BETTER : PreferenceLabel::TIE);
            comps.push_back(cp);
        }

        const std::size_t anchorIdx = static_cast<std::size_t>(std::llround(sc.at("anchor_index").num));
        const double queryTs = sc.at("query_timestamp_s").num;

        StackelbergStepResult res;
        TEST_ASSERT_TRUE(runStackelberg2dBoStep(pts.data(), pts.size(), comps.empty() ? nullptr : comps.data(),
                                                comps.size(), anchorIdx, cfg, &sp, &fv, GrinderHydraulicsPrior{},
                                                KalmanHydraulicsConfig{}, true, queryTs, res));
        TEST_ASSERT_TRUE(res.valid && !res.cancelled && res.usedFollowerValue);

        const auto &exp = sc.at("expected");
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, exp.at("next_grind_step").num, res.nextGrindStep);
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, exp.at("next_dose_g").num, res.nextDoseG);
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, exp.at("next_target_yield_g").num, res.nextTargetYieldG);
        TEST_ASSERT_DOUBLE_WITHIN(1e-5, exp.at("kalman_theta0").num, res.kalmanTheta0);
        TEST_ASSERT_DOUBLE_WITHIN(1e-5, exp.at("kalman_beta_g").num, res.kalmanBetaG);
        TEST_ASSERT_DOUBLE_WITHIN(1e-5, exp.at("kalman_beta_d").num, res.kalmanBetaD);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, exp.at("predicted_log_g0").num, res.predictedLogG0);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, exp.at("prior_mean").num, res.priorMean);
        TEST_ASSERT_DOUBLE_WITHIN(1e-4, exp.at("residual_mean").num, res.residualMean);
        TEST_ASSERT_EQUAL_UINT32(static_cast<std::uint32_t>(std::llround(exp.at("prep_outlier_count").num)),
                                 static_cast<std::uint32_t>(res.prepOutlierCount));
        std::printf("[Parity] Candidate A '%s': grind=%.2f dose=%.1f yield=%.1f theta0=%.5f betaG=%.5f resMean=%.5f (outliers=%u)\n",
                    sc.at("name").str.c_str(), res.nextGrindStep, res.nextDoseG, res.nextTargetYieldG,
                    res.kalmanTheta0, res.kalmanBetaG, res.residualMean,
                    static_cast<unsigned>(res.prepOutlierCount));
    }

    // 3. Verify computeDarcyForchheimerLogG0 on synthetic steady flow + reject empty/invalid traces.
    std::vector<RewardTrajectorySample> smps(20u);
    float w = 0.0f;
    for (std::size_t i = 0; i < smps.size(); ++i) {
        smps[i].elapsedS = 0.5f * static_cast<float>(i);
        smps[i].pressureBar = 8.0f; // phi(8) = 8 / sqrt(9) = 8/3 = 2.6667
        smps[i].beverageFlowGS = 1.6f; // G = 1.6 / (8/3) = 0.60 -> log(0.60) = -0.51083
        w += 0.5f * smps[i].beverageFlowGS;
        smps[i].weightG = w;
        smps[i].pumpFlowMlS = 1.8f;
        smps[i].valveOpen = true;
    }
    double obsLg = 0.0;
    TEST_ASSERT_TRUE(computeDarcyForchheimerLogG0(smps.data(), smps.size(), obsLg));
    TEST_ASSERT_DOUBLE_WITHIN(1e-4, std::log(0.60), obsLg);
    TEST_ASSERT_FALSE(computeDarcyForchheimerLogG0(nullptr, 0u, obsLg));
}

extern "C" {
void setUp(void) {}
void tearDown(void) {}
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_feature_extraction_22d_matches_python_golden);
    RUN_TEST(test_a3_sequence_trajectory_extraction_and_golden_scores);
    RUN_TEST(test_v9_single_production_actor_full_pipeline_parity);
    RUN_TEST(test_zero_trust_binary_validation_and_ed25519_signing);
    RUN_TEST(test_safety_clamping_slew_limits_and_nan_rejection);
    RUN_TEST(test_paired_loader_override_and_bundled_fallback);
    RUN_TEST(test_resolve_target_yield_hint_adaptive_vs_standard_profiles);
    RUN_TEST(test_staged_actor_history_gating_rules);
    RUN_TEST(test_resolve_initial_live_targets_and_phase0_slew);
    RUN_TEST(test_h3_v2_interaction_prior_load_scoring_and_tamper);
    RUN_TEST(test_three_mode_control_override_and_single_mode_ceilings);
    RUN_TEST(test_a3_tcn_v2_synthetic_load_encode_and_zero_trust_rejection);
    RUN_TEST(test_stackelberg_fvs1_and_candidate_a_golden_parity);
    return UNITY_END();
}
