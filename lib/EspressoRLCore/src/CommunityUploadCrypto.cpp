#include "CommunityUploadCrypto.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace EspressoRL {
namespace {

constexpr std::uint32_t SHA256_K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

inline std::uint32_t rotr32(std::uint32_t x, unsigned int n) { return (x >> n) | (x << (32u - n)); }

int hexDigitValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool isLowerHexChar(char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); }

std::string trimAscii(const std::string &in) {
    std::size_t start = 0;
    while (start < in.size() &&
           (in[start] == ' ' || in[start] == '\t' || in[start] == '\r' || in[start] == '\n')) {
        ++start;
    }
    std::size_t end = in.size();
    while (end > start &&
           (in[end - 1] == ' ' || in[end - 1] == '\t' || in[end - 1] == '\r' || in[end - 1] == '\n')) {
        --end;
    }
    return in.substr(start, end - start);
}

bool normalizeHex64Lower(const std::string &input, std::string &outLower) {
    if (input.size() != 64u) {
        return false;
    }
    outLower.resize(64u);
    for (std::size_t i = 0; i < 64u; ++i) {
        const char c = input[i];
        if (c >= '0' && c <= '9') {
            outLower[i] = c;
        } else if (c >= 'a' && c <= 'f') {
            outLower[i] = c;
        } else if (c >= 'A' && c <= 'F') {
            outLower[i] = static_cast<char>(c - 'A' + 'a');
        } else {
            return false;
        }
    }
    return true;
}

float clampFinite(float v, float lo, float hi, float fallback) {
    if (!std::isfinite(v)) {
        return fallback;
    }
    return std::clamp(v, lo, hi);
}

float round4(float v) { return std::round(v * 10000.0f) / 10000.0f; }

float round3(float v) { return std::round(v * 1000.0f) / 1000.0f; }

} // namespace

Sha256::Sha256() {
    state_[0] = 0x6a09e667u;
    state_[1] = 0xbb67ae85u;
    state_[2] = 0x3c6ef372u;
    state_[3] = 0xa54ff53au;
    state_[4] = 0x510e527fu;
    state_[5] = 0x9b05688cu;
    state_[6] = 0x1f83d9abu;
    state_[7] = 0x5be0cd19u;
}

void Sha256::update(const std::uint8_t *data, std::size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    totalBytes_ += static_cast<std::uint64_t>(len);
    std::size_t pos = 0;
    if (bufLen_ > 0) {
        const std::size_t take = std::min(len, 64u - bufLen_);
        std::memcpy(buf_ + bufLen_, data, take);
        bufLen_ += take;
        pos += take;
        if (bufLen_ == 64u) {
            compress(buf_);
            bufLen_ = 0;
        }
    }
    while (pos + 64u <= len) {
        compress(data + pos);
        pos += 64u;
    }
    if (pos < len) {
        bufLen_ = len - pos;
        std::memcpy(buf_, data + pos, bufLen_);
    }
}

void Sha256::update(const char *text, std::size_t len) {
    update(reinterpret_cast<const std::uint8_t *>(text), len);
}

void Sha256::finalize(std::uint8_t out[SHA256_DIGEST_BYTES]) {
    const std::uint64_t bitLen = totalBytes_ << 3;
    buf_[bufLen_++] = 0x80u;
    if (bufLen_ > 56u) {
        std::memset(buf_ + bufLen_, 0, 64u - bufLen_);
        compress(buf_);
        bufLen_ = 0;
    }
    std::memset(buf_ + bufLen_, 0, 56u - bufLen_);
    for (int i = 0; i < 8; ++i) {
        buf_[56 + i] = static_cast<std::uint8_t>((bitLen >> (56 - 8 * i)) & 0xffu);
    }
    compress(buf_);
    for (int i = 0; i < 8; ++i) {
        out[4 * i] = static_cast<std::uint8_t>((state_[i] >> 24) & 0xffu);
        out[4 * i + 1] = static_cast<std::uint8_t>((state_[i] >> 16) & 0xffu);
        out[4 * i + 2] = static_cast<std::uint8_t>((state_[i] >> 8) & 0xffu);
        out[4 * i + 3] = static_cast<std::uint8_t>(state_[i] & 0xffu);
    }
}

void Sha256::compress(const std::uint8_t block[64]) {
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
        w[i] = (static_cast<std::uint32_t>(block[4 * i]) << 24) |
               (static_cast<std::uint32_t>(block[4 * i + 1]) << 16) |
               (static_cast<std::uint32_t>(block[4 * i + 2]) << 8) |
               static_cast<std::uint32_t>(block[4 * i + 3]);
    }
    for (int i = 16; i < 64; ++i) {
        const std::uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
        const std::uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
    std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
    for (int i = 0; i < 64; ++i) {
        const std::uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
        const std::uint32_t ch = (e & f) ^ ((~e) & g);
        const std::uint32_t temp1 = h + S1 + ch + SHA256_K[i] + w[i];
        const std::uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
        const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        const std::uint32_t temp2 = S0 + maj;
        h = g;
        g = f;
        f = e;
        e = d + temp1;
        d = c;
        c = b;
        b = a;
        a = temp1 + temp2;
    }
    state_[0] += a;
    state_[1] += b;
    state_[2] += c;
    state_[3] += d;
    state_[4] += e;
    state_[5] += f;
    state_[6] += g;
    state_[7] += h;
}

void sha256(const std::uint8_t *data, std::size_t len, std::uint8_t out[SHA256_DIGEST_BYTES]) {
    Sha256 h;
    h.update(data, len);
    h.finalize(out);
}

std::string sha256Hex(const std::uint8_t *data, std::size_t len) {
    std::uint8_t digest[SHA256_DIGEST_BYTES];
    sha256(data, len, digest);
    return bytesToHexLower(digest, SHA256_DIGEST_BYTES);
}

std::string sha256Hex(const std::string &text) {
    return sha256Hex(reinterpret_cast<const std::uint8_t *>(text.data()), text.size());
}

void hmacSha256(const std::uint8_t *key, std::size_t keyLen, const std::uint8_t *msg, std::size_t msgLen,
                std::uint8_t out[SHA256_DIGEST_BYTES]) {
    std::uint8_t keyBlock[64] = {};
    if (key != nullptr && keyLen > 64u) {
        sha256(key, keyLen, keyBlock);
    } else if (key != nullptr && keyLen > 0) {
        std::memcpy(keyBlock, key, keyLen);
    }

    std::uint8_t pad[64];
    for (int i = 0; i < 64; ++i) {
        pad[i] = keyBlock[i] ^ 0x36u;
    }
    Sha256 inner;
    inner.update(pad, 64u);
    if (msg != nullptr && msgLen > 0) {
        inner.update(msg, msgLen);
    }
    std::uint8_t innerHash[SHA256_DIGEST_BYTES];
    inner.finalize(innerHash);

    for (int i = 0; i < 64; ++i) {
        pad[i] = keyBlock[i] ^ 0x5cu;
    }
    Sha256 outer;
    outer.update(pad, 64u);
    outer.update(innerHash, SHA256_DIGEST_BYTES);
    outer.finalize(out);
}

std::string hmacSha256Hex(const std::string &key, const std::string &msg) {
    std::uint8_t mac[SHA256_DIGEST_BYTES];
    hmacSha256(reinterpret_cast<const std::uint8_t *>(key.data()), key.size(),
               reinterpret_cast<const std::uint8_t *>(msg.data()), msg.size(), mac);
    return bytesToHexLower(mac, SHA256_DIGEST_BYTES);
}

std::string bytesToHexLower(const std::uint8_t *bytes, std::size_t len) {
    static constexpr char HEX[] = "0123456789abcdef";
    std::string out;
    out.resize(len * 2u);
    for (std::size_t i = 0; i < len; ++i) {
        out[2u * i] = HEX[(bytes[i] >> 4) & 0x0fu];
        out[2u * i + 1u] = HEX[bytes[i] & 0x0fu];
    }
    return out;
}

bool hexToBytes(const char *hex, std::size_t hexLen, std::uint8_t *out, std::size_t expectedOutLen) {
    if (hex == nullptr || out == nullptr || hexLen != expectedOutLen * 2u) {
        return false;
    }
    for (std::size_t i = 0; i < expectedOutLen; ++i) {
        const int hi = hexDigitValue(hex[2u * i]);
        const int lo = hexDigitValue(hex[2u * i + 1u]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}

std::string pseudonymizeUploadIdentifier(const std::string &installId, const std::string &ns,
                                         const std::string &rawValue) {
    const std::string cleaned = trimAscii(rawValue);
    if (cleaned.empty() || ns.empty()) {
        return "";
    }
    const std::string prefix = "ps_" + ns + "_";
    if (cleaned.size() == prefix.size() + 24u && cleaned.compare(0, prefix.size(), prefix) == 0) {
        bool alreadyValid = true;
        for (std::size_t i = prefix.size(); i < cleaned.size(); ++i) {
            if (!isLowerHexChar(cleaned[i])) {
                alreadyValid = false;
                break;
            }
        }
        if (alreadyValid) {
            return cleaned;
        }
    }
    const std::string key = "espressorl-pseudonym-v1:" + installId;
    const std::string message = ns + ":" + cleaned;
    const std::string digest = hmacSha256Hex(key, message);
    return prefix + digest.substr(0, 24u);
}

std::int64_t coarsenUploadTimestamp(std::int64_t timestamp, std::int64_t bucketSeconds) {
    if (timestamp < UPLOAD_MIN_COARSEN_EPOCH) {
        return timestamp;
    }
    const std::int64_t bucket = std::max<std::int64_t>(60, bucketSeconds);
    return (timestamp / bucket) * bucket;
}

bool isDisallowedFreeTextField(const char *fieldName) {
    if (fieldName == nullptr) {
        return false;
    }
    return std::strcmp(fieldName, "profile_label") == 0 || std::strcmp(fieldName, "final_phase_name") == 0 ||
           std::strcmp(fieldName, "reference_label") == 0 || std::strcmp(fieldName, "reason") == 0 ||
           std::strcmp(fieldName, "apply_error") == 0;
}

std::size_t leadingZeroBits(const std::uint8_t digest[SHA256_DIGEST_BYTES]) {
    std::size_t total = 0;
    for (std::size_t i = 0; i < SHA256_DIGEST_BYTES; ++i) {
        const std::uint8_t b = digest[i];
        if (b == 0u) {
            total += 8u;
        } else {
            for (int bit = 7; bit >= 0; --bit) {
                if ((b & (1u << bit)) != 0u) {
                    return total;
                }
                ++total;
            }
        }
    }
    return total;
}

bool verifyRegistrationPow(const std::string &publicKeyHex, std::int64_t timestamp, const std::string &nonce,
                           std::uint8_t difficultyBits) {
    std::string keyLower;
    if (!normalizeHex64Lower(publicKeyHex, keyLower)) {
        return false;
    }
    if (timestamp <= 0 || nonce.empty() || nonce.size() > 64u) {
        return false;
    }
    const std::uint8_t bits = std::min<std::uint8_t>(difficultyBits, 32u);
    std::string payload;
    payload.reserve(96u + nonce.size());
    payload = "espressorl-register-v1:" + keyLower + ":" + std::to_string(timestamp) + ":" + nonce;
    std::uint8_t digest[SHA256_DIGEST_BYTES];
    sha256(reinterpret_cast<const std::uint8_t *>(payload.data()), payload.size(), digest);
    return leadingZeroBits(digest) >= static_cast<std::size_t>(bits);
}

bool solveRegistrationPow(const std::string &publicKeyHex, std::int64_t timestamp, std::string &nonceOut,
                          std::uint8_t difficultyBits, std::uint32_t maxAttempts, PowYieldCallback yieldCb,
                          void *yieldCtx, std::uint32_t yieldInterval) {
    nonceOut.clear();
    std::string keyLower;
    if (!normalizeHex64Lower(publicKeyHex, keyLower) || timestamp <= 0 || maxAttempts == 0u) {
        return false;
    }
    const std::uint8_t bits = std::min<std::uint8_t>(difficultyBits, 28u);
    const std::string prefix = "espressorl-register-v1:" + keyLower + ":" + std::to_string(timestamp) + ":";

    // Pre-hash the constant prefix once; each attempt copies only the compact Sha256 state (~112 B)
    // and hashes the tiny hex counter suffix.
    Sha256 baseHasher;
    baseHasher.update(prefix.data(), prefix.size());

    const std::uint32_t interval = yieldInterval > 0u ? yieldInterval : 1024u;
    char nonceBuf[16];
    std::uint8_t digest[SHA256_DIGEST_BYTES];
    for (std::uint32_t counter = 0; counter < maxAttempts; ++counter) {
        if (yieldCb != nullptr && counter > 0u && (counter % interval) == 0u) {
            if (!yieldCb(yieldCtx)) {
                return false;
            }
        }
        const int nLen = std::snprintf(nonceBuf, sizeof(nonceBuf), "%x", static_cast<unsigned>(counter));
        if (nLen <= 0 || nLen >= static_cast<int>(sizeof(nonceBuf))) {
            return false;
        }
        Sha256 h = baseHasher;
        h.update(nonceBuf, static_cast<std::size_t>(nLen));
        h.finalize(digest);
        if (leadingZeroBits(digest) >= static_cast<std::size_t>(bits)) {
            nonceOut.assign(nonceBuf, static_cast<std::size_t>(nLen));
            return true;
        }
    }
    return false;
}

bool resampleShotProfile100(const RawShotSamplePoint *samples, std::size_t count, ResampledShotProfile &out) {
    if (samples == nullptr || count == 0u) {
        return false;
    }

    const bool useElapsed = (count >= 2u && samples[count - 1u].elapsedMs > samples[0].elapsedMs);
    const double t0 = useElapsed ? static_cast<double>(samples[0].elapsedMs) : 0.0;
    const double tEnd = useElapsed ? static_cast<double>(samples[count - 1u].elapsedMs) : static_cast<double>(count - 1u);
    const double span = tEnd - t0;

    std::size_t cursor = 0u;
    for (std::size_t i = 0; i < UPLOAD_RESAMPLED_POINTS; ++i) {
        const double frac = static_cast<double>(i) / static_cast<double>(UPLOAD_RESAMPLED_POINTS - 1u);
        std::size_t idx0 = 0u;
        std::size_t idx1 = 0u;
        double alpha = 0.0;

        if (count == 1u || span <= 0.0) {
            idx0 = 0u;
            idx1 = 0u;
            alpha = 0.0;
        } else if (useElapsed) {
            const double targetT = t0 + frac * span;
            while (cursor + 1u < count && static_cast<double>(samples[cursor + 1u].elapsedMs) < targetT) {
                ++cursor;
            }
            idx0 = cursor;
            idx1 = std::min(cursor + 1u, count - 1u);
            const double ta = static_cast<double>(samples[idx0].elapsedMs);
            const double tb = static_cast<double>(samples[idx1].elapsedMs);
            alpha = (tb > ta) ? std::clamp((targetT - ta) / (tb - ta), 0.0, 1.0) : 0.0;
        } else {
            const double pos = frac * static_cast<double>(count - 1u);
            idx0 = static_cast<std::size_t>(std::floor(pos));
            idx1 = std::min(idx0 + 1u, count - 1u);
            alpha = std::clamp(pos - static_cast<double>(idx0), 0.0, 1.0);
        }

        const RawShotSamplePoint &a = samples[idx0];
        const RawShotSamplePoint &b = samples[idx1];
        auto lerpF = [alpha](float v0, float v1, float lo, float hi, float fallback) -> float {
            const float f0 = clampFinite(v0, lo, hi, fallback);
            const float f1 = clampFinite(v1, lo, hi, fallback);
            return std::clamp(static_cast<float>(f0 + alpha * (f1 - f0)), lo, hi);
        };

        out.channels[0][i] = round4(lerpF(a.pressureBar, b.pressureBar, 0.0f, 20.0f, 0.0f));
        out.channels[1][i] = round4(lerpF(a.targetPressureBar, b.targetPressureBar, 0.0f, 15.0f, 0.0f));
        out.channels[2][i] = round4(lerpF(a.pumpFlowMlS, b.pumpFlowMlS, 0.0f, 20.0f, 0.0f));
        out.channels[3][i] = round4(lerpF(a.targetFlowMlS, b.targetFlowMlS, 0.0f, 20.0f, 0.0f));
        out.channels[4][i] = round4(lerpF(a.weightG, b.weightG, -1.0f, 1000.0f, 0.0f));
        out.beverageFlow[i] = round3(lerpF(a.beverageFlowGS, b.beverageFlowGS, 0.0f, 20.0f, 0.0f));
        out.temperature[i] = round3(lerpF(a.temperatureC, b.temperatureC, 0.0f, 160.0f, 93.0f));
        out.targetTemperature[i] = round3(lerpF(a.targetTemperatureC, b.targetTemperatureC, 0.0f, 160.0f, 93.0f));
        const std::uint8_t mode = (alpha < 0.5) ? a.pumpTargetMode : b.pumpTargetMode;
        out.pumpTargetMode[i] = (mode <= 2u) ? mode : 0u;
    }
    return true;
}

} // namespace EspressoRL
