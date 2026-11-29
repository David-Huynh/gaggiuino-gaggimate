#ifndef ESPRESSORL_CORE_COMMUNITY_UPLOAD_CRYPTO_H
#define ESPRESSORL_CORE_COMMUNITY_UPLOAD_CRYPTO_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace EspressoRL {

constexpr std::size_t SHA256_DIGEST_BYTES = 32;
constexpr std::uint8_t DEFAULT_REGISTRATION_POW_BITS = 16;
constexpr std::int64_t UPLOAD_TIMESTAMP_COARSEN_BUCKET_S = 3600;
constexpr std::int64_t UPLOAD_MIN_COARSEN_EPOCH = 1600000000LL;
constexpr std::size_t UPLOAD_RESAMPLED_POINTS = 100;

/// Streaming FIPS 180-4 SHA-256 (pure C++17 STL, zero heap allocation).
class Sha256 {
  public:
    Sha256();
    void update(const std::uint8_t *data, std::size_t len);
    void update(const char *text, std::size_t len);
    void finalize(std::uint8_t out[SHA256_DIGEST_BYTES]);

  private:
    void compress(const std::uint8_t block[64]);

    std::uint32_t state_[8]{};
    std::uint8_t buf_[64]{};
    std::size_t bufLen_ = 0;
    std::uint64_t totalBytes_ = 0;
};

void sha256(const std::uint8_t *data, std::size_t len, std::uint8_t out[SHA256_DIGEST_BYTES]);
std::string sha256Hex(const std::uint8_t *data, std::size_t len);
std::string sha256Hex(const std::string &text);

void hmacSha256(const std::uint8_t *key, std::size_t keyLen, const std::uint8_t *msg, std::size_t msgLen,
                std::uint8_t out[SHA256_DIGEST_BYTES]);
std::string hmacSha256Hex(const std::string &key, const std::string &msg);

std::string bytesToHexLower(const std::uint8_t *bytes, std::size_t len);
bool hexToBytes(const char *hex, std::size_t hexLen, std::uint8_t *out, std::size_t expectedOutLen);

/// Mozilla Glean-style install-salted identifier pseudonymization (exact parity with Python upload_payloads.py).
/// Returns "ps_<ns>_<24 lowercase hex>" or empty string when rawValue is blank. Idempotent if already pseudonymized.
std::string pseudonymizeUploadIdentifier(const std::string &installId, const std::string &ns,
                                         const std::string &rawValue);

/// Rounds plausible Unix timestamps (>= 1_600_000_000) down to UTC bucket boundaries (default 3600 s).
std::int64_t coarsenUploadTimestamp(std::int64_t timestamp,
                                    std::int64_t bucketSeconds = UPLOAD_TIMESTAMP_COARSEN_BUCKET_S);

/// Returns true for free-text fields disallowed by espresso-rl-ingest edge privacy minimization.
bool isDisallowedFreeTextField(const char *fieldName);

/// Count leading zero bits in a 32-byte SHA-256 digest.
std::size_t leadingZeroBits(const std::uint8_t digest[SHA256_DIGEST_BYTES]);

/// Cooperative yield hook for registration Proof-of-Work. Return false to abort immediately (e.g. brew/OTA started).
using PowYieldCallback = bool (*)(void *ctx);

/// Verify SHA-256 Hashcash registration PoW (exact parity with supabase/_shared/security.ts & ed25519.py).
bool verifyRegistrationPow(const std::string &publicKeyHex, std::int64_t timestamp, const std::string &nonce,
                           std::uint8_t difficultyBits = DEFAULT_REGISTRATION_POW_BITS);

/// Solve SHA-256 Hashcash registration PoW cooperatively, invoking yieldCb every yieldInterval attempts.
bool solveRegistrationPow(const std::string &publicKeyHex, std::int64_t timestamp, std::string &nonceOut,
                          std::uint8_t difficultyBits = DEFAULT_REGISTRATION_POW_BITS,
                          std::uint32_t maxAttempts = 2000000u, PowYieldCallback yieldCb = nullptr,
                          void *yieldCtx = nullptr, std::uint32_t yieldInterval = 1024u);

struct RawShotSamplePoint {
    std::uint32_t elapsedMs = 0;
    float pressureBar = 0.0f;
    float targetPressureBar = 0.0f;
    float pumpFlowMlS = 0.0f;
    float targetFlowMlS = 0.0f;
    float beverageFlowGS = 0.0f;
    float weightG = 0.0f;
    float temperatureC = 93.0f;
    float targetTemperatureC = 93.0f;
    std::uint8_t pumpTargetMode = 0; // 0=simple, 1=pressure, 2=flow
    bool valveOpen = false;
};

struct ResampledShotProfile {
    // 5 canonical channels matching espresso-rl-ingest validateProfileResampled:
    //   0: pressure [0, 20]
    //   1: target_pressure [0, 15]
    //   2: pump_flow [0, 20]
    //   3: target_flow [0, 20]
    //   4: weight [-1, 1000]
    std::array<std::array<float, UPLOAD_RESAMPLED_POINTS>, 5> channels{};
    std::array<float, UPLOAD_RESAMPLED_POINTS> beverageFlow{};
    std::array<float, UPLOAD_RESAMPLED_POINTS> temperature{};
    std::array<float, UPLOAD_RESAMPLED_POINTS> targetTemperature{};
    std::array<std::uint8_t, UPLOAD_RESAMPLED_POINTS> pumpTargetMode{};
};

/// Linearly resamples a recorded shot sample sequence onto 100 uniform points with strict range clamping.
bool resampleShotProfile100(const RawShotSamplePoint *samples, std::size_t count, ResampledShotProfile &out);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_COMMUNITY_UPLOAD_CRYPTO_H
