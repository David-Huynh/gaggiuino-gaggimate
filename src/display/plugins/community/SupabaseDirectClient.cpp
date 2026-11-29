#include "SupabaseDirectClient.h"

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <ArduinoJson.h>
#include <EspressoRLCore.h>
#include <algorithm>
#include <ca_bundle.h>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <display/core/EpochTime.h>
#include <display/util/PsramAllocator.h>
#include <display/util/PsramStlAllocator.h>
#include <esp_crt_bundle.h>
#include <esp_http_client.h>
#include <esp_log.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string>

namespace SupabaseDirectClient {
namespace {

constexpr const char *LOG_TAG = "SupabaseDirect";
constexpr std::size_t MAX_UPLOAD_BODY_BYTES = 131072u; // 128 KiB hard cap matching espresso-rl-ingest
constexpr std::size_t MAX_JSON_RESPONSE_BYTES = 4096u;
constexpr int HTTP_TIMEOUT_MS = 12000;
constexpr int MAX_HTTPS_REDIRECTS = 2;

using PsramByteVec = std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>>;
using PsramString = std::basic_string<char, std::char_traits<char>, PsramStlAllocator<char>>;

struct HttpCaptureState {
    PsramByteVec body;
    std::size_t maxBodyBytes = MAX_JSON_RESPONSE_BYTES;
    bool bodyTruncated = false;
    int retryAfterSeconds = 0;
    String etag;
};

bool isHttpsUrl(const String &url) { return url.startsWith("https://") && url.length() > 10; }

bool isSafeId(const String &value) {
    if (value.isEmpty() || value.length() > 160) {
        return false;
    }
    for (size_t i = 0; i < value.length(); ++i) {
        const char c = value.charAt(i);
        const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' ||
                        c == '.' || c == ':' || c == '@' || c == '-';
        if (!ok) {
            return false;
        }
    }
    return true;
}

int parseRetryAfterHeader(const char *value) {
    if (value == nullptr || value[0] == '\0') {
        return 0;
    }
    char *endPtr = nullptr;
    const long parsed = std::strtol(value, &endPtr, 10);
    if (endPtr == value || parsed <= 0) {
        return 0;
    }
    return static_cast<int>(std::clamp<long>(parsed, 30L, 3600L));
}

esp_err_t httpEventHandler(esp_http_client_event_t *evt) {
    if (evt == nullptr || evt->user_data == nullptr) {
        return ESP_OK;
    }
    auto *capture = static_cast<HttpCaptureState *>(evt->user_data);
    if (evt->event_id == HTTP_EVENT_ON_HEADER && evt->header_key != nullptr && evt->header_value != nullptr) {
        if (strcasecmp(evt->header_key, "Retry-After") == 0) {
            capture->retryAfterSeconds = parseRetryAfterHeader(evt->header_value);
        } else if (strcasecmp(evt->header_key, "ETag") == 0) {
            capture->etag = evt->header_value;
            capture->etag.trim();
        }
    } else if (evt->event_id == HTTP_EVENT_ON_DATA && evt->data != nullptr && evt->data_len > 0) {
        const std::size_t incoming = static_cast<std::size_t>(evt->data_len);
        if (capture->body.size() + incoming > capture->maxBodyBytes) {
            capture->bodyTruncated = true;
            return ESP_FAIL; // Abort download immediately if remote exceeds strict cap.
        }
        const auto *bytes = static_cast<const std::uint8_t *>(evt->data);
        capture->body.insert(capture->body.end(), bytes, bytes + incoming);
    }
    return ESP_OK;
}

struct PowYieldState {
    AbortCheckFn shouldAbort = nullptr;
    void *abortCtx = nullptr;
    bool aborted = false;
};

bool powYieldHook(void *ctx) {
    auto *state = static_cast<PowYieldState *>(ctx);
    vTaskDelay(1);
    if (state != nullptr && state->shouldAbort != nullptr && state->shouldAbort(state->abortCtx)) {
        state->aborted = true;
        return false;
    }
    return true;
}

bool verifyDownloadedEtp1(const std::uint8_t *data, std::size_t len, String &detailOut) {
    if (data == nullptr || len < EspressoRL::ETP1_HEADER_SIZE || len > EspressoRL::ETP1_MAX_BYTES) {
        detailOut = "prior size out of bounds";
        return false;
    }
    auto decoded = makePsramUnique<EspressoRL::TrajectoryTastePrior>();
    if (!decoded) {
        detailOut = "out of psram";
        return false;
    }
#if defined(GAGGIMATE_ESPRESSORL_PRIOR_PUBKEY_HEX)
    std::uint8_t pinnedPubKey[EspressoRL::ED25519_PUBLIC_KEY_BYTES]{};
    const char *hexPub = GAGGIMATE_ESPRESSORL_PRIOR_PUBKEY_HEX;
    if (!EspressoRL::hexToBytes(hexPub, std::strlen(hexPub), pinnedPubKey, sizeof(pinnedPubKey))) {
        detailOut = "invalid compiled prior pubkey";
        return false;
    }
    if (!EspressoRL::decodeEtp1(data, len, *decoded, pinnedPubKey, true) || !decoded->approved) {
        detailOut = "prior failed Ed25519 signature/CRC/approval verification";
        return false;
    }
#else
    if (!EspressoRL::decodeEtp1(data, len, *decoded, nullptr, false) || !decoded->approved) {
        detailOut = "prior failed ETP1 CRC/schema/approval verification";
        return false;
    }
#endif
    return true;
}

} // namespace

RegisterResult registerInstall(const String &baseUrl, std::int64_t nowEpochSec, AbortCheckFn shouldAbort,
                               void *abortCtx) {
    RegisterResult result;
    if (!isHttpsUrl(baseUrl)) {
        result.outcome = RegisterOutcome::ConfigError;
        result.detail = "Upload URL must use HTTPS";
        return result;
    }
    if (nowEpochSec < EpochTime::MIN_VALID) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "Clock not synchronized";
        return result;
    }

    // 1. Hardware TRNG Ed25519 keypair generation (private seed stays local in NVS).
    std::uint8_t seed[EspressoRL::ED25519_SEED_BYTES]{};
    std::uint8_t pub[EspressoRL::ED25519_PUBLIC_KEY_BYTES]{};
    esp_fill_random(seed, sizeof(seed));
    if (!EspressoRL::ed25519DerivePublicKey(seed, pub)) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "Ed25519 key derivation failed";
        return result;
    }
    const std::string seedHex = EspressoRL::bytesToHexLower(seed, sizeof(seed));
    const std::string pubHex = EspressoRL::bytesToHexLower(pub, sizeof(pub));
    std::memset(seed, 0, sizeof(seed));

    // 2. Cooperative 16-bit Hashcash Proof-of-Work (yields every 1,024 hashes; aborts immediately on brew/OTA).
    PowYieldState powYield{shouldAbort, abortCtx, false};
    std::string powNonce;
    const uint32_t t0Ms = millis();
    const bool powSolved = EspressoRL::solveRegistrationPow(
        pubHex, nowEpochSec, powNonce, EspressoRL::DEFAULT_REGISTRATION_POW_BITS, 2000000u, powYieldHook, &powYield,
        1024u);
    if (!powSolved) {
        result.outcome = powYield.aborted ? RegisterOutcome::Aborted : RegisterOutcome::TransientError;
        result.detail = powYield.aborted ? "Registration aborted while machine active" : "Registration PoW failed";
        return result;
    }
    ESP_LOGI(LOG_TAG, "Solved 16-bit registration PoW in %lu ms", static_cast<unsigned long>(millis() - t0Ms));

    if (shouldAbort != nullptr && shouldAbort(abortCtx)) {
        result.outcome = RegisterOutcome::Aborted;
        result.detail = "Registration aborted before HTTPS request";
        return result;
    }

    // 3. Build compact registration JSON in PSRAM.
    JsonDocument reqDoc(&psramAllocator);
    reqDoc["action"] = "register";
    reqDoc["auth_scheme"] = "ed25519";
    reqDoc["ed25519_public_key"] = pubHex.c_str();
    reqDoc["pow_nonce"] = powNonce.c_str();
    reqDoc["pow_timestamp"] = nowEpochSec;
    String reqBody;
    serializeJson(reqDoc, reqBody);

    const String endpoint = baseUrl + "/functions/v1/espresso-rl-register";
    auto capture = makePsramUnique<HttpCaptureState>();
    if (!capture) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "Out of memory";
        return result;
    }
    capture->maxBodyBytes = MAX_JSON_RESPONSE_BYTES;

    arduino_esp_crt_bundle_set(gm_ca_bundle);
    esp_http_client_config_t cfg = {};
    cfg.url = endpoint.c_str();
    cfg.method = HTTP_METHOD_POST;
    cfg.event_handler = httpEventHandler;
    cfg.user_data = capture.get();
    cfg.crt_bundle_attach = arduino_esp_crt_bundle_attach;
    cfg.timeout_ms = HTTP_TIMEOUT_MS;
    cfg.buffer_size = 2048;
    cfg.buffer_size_tx = 2048;
    cfg.disable_auto_redirect = true;
    cfg.user_agent = "GaggiMate-EspressoRL";

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == nullptr) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "HTTP client init failed";
        return result;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, reqBody.c_str(), static_cast<int>(reqBody.length()));

    const esp_err_t err = esp_http_client_perform(client);
    const int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : 0;
    esp_http_client_cleanup(client);

    result.httpStatus = status;
    result.retryAfterSeconds = capture->retryAfterSeconds;
    if (err != ESP_OK) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = String("Register request failed: ") + esp_err_to_name(err);
        return result;
    }
    if (status == 429) {
        result.outcome = RegisterOutcome::RateLimited;
        result.detail = "Registration rate limited";
        return result;
    }
    if (status != 200 && status != 201) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = String("Registration HTTP ") + String(status);
        return result;
    }

    JsonDocument respDoc(&psramAllocator);
    if (deserializeJson(respDoc, capture->body.data(), capture->body.size()) != DeserializationError::Ok ||
        !respDoc.is<JsonObject>()) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "Invalid registration response JSON";
        return result;
    }

    const String installId = respDoc["install_id"].as<String>();
    const String tokenId = respDoc["upload_token_id"].as<String>();
    String returnedPub = respDoc["ed25519_public_key"].as<String>();
    returnedPub.toLowerCase();
    if (!isSafeId(installId) || !isSafeId(tokenId) || returnedPub != pubHex.c_str()) {
        result.outcome = RegisterOutcome::TransientError;
        result.detail = "Registration response failed verification";
        return result;
    }

    result.outcome = RegisterOutcome::Registered;
    result.installId = installId;
    result.tokenId = tokenId;
    result.ed25519SeedHex = seedHex.c_str();
    result.ed25519PubHex = pubHex.c_str();
    return result;
}

UploadResult uploadRecord(const String &baseUrl, const String &installId, const String &tokenId,
                          const String &ed25519SeedHex, const String &uploadId, const String &bodyJson,
                          std::int64_t nowEpochSec) {
    UploadResult result;
    if (!isHttpsUrl(baseUrl)) {
        result.outcome = UploadOutcome::ConfigError;
        result.detail = "Upload URL must use HTTPS";
        return result;
    }
    if (!isSafeId(installId) || !isSafeId(tokenId) || !isSafeId(uploadId) || ed25519SeedHex.length() != 64) {
        result.outcome = UploadOutcome::ConfigError;
        result.detail = "Invalid upload credentials or identifier";
        return result;
    }
    if (nowEpochSec < EpochTime::MIN_VALID) {
        result.outcome = UploadOutcome::TransientError;
        result.detail = "Clock not synchronized";
        return result;
    }
    if (bodyJson.isEmpty() || bodyJson.length() > MAX_UPLOAD_BODY_BYTES) {
        result.outcome = UploadOutcome::SchemaRejected;
        result.detail = "Payload exceeds 128 KiB cap";
        return result;
    }

    std::uint8_t seed[EspressoRL::ED25519_SEED_BYTES]{};
    if (!EspressoRL::hexToBytes(ed25519SeedHex.c_str(), ed25519SeedHex.length(), seed, sizeof(seed))) {
        result.outcome = UploadOutcome::ConfigError;
        result.detail = "Malformed Ed25519 seed";
        return result;
    }

    const std::string payloadHashHex = EspressoRL::sha256Hex(
        reinterpret_cast<const std::uint8_t *>(bodyJson.c_str()), static_cast<std::size_t>(bodyJson.length()));

    char tsBuf[24];
    std::snprintf(tsBuf, sizeof(tsBuf), "%lld", static_cast<long long>(nowEpochSec));
    const std::size_t tsLen = std::strlen(tsBuf);

    // Assemble "{timestamp}.{body}" in PSRAM so large shot payloads never pressure internal DRAM.
    PsramString signInput;
    signInput.reserve(tsLen + 1u + static_cast<std::size_t>(bodyJson.length()));
    signInput.append(tsBuf, tsLen);
    signInput.push_back('.');
    signInput.append(bodyJson.c_str(), static_cast<std::size_t>(bodyJson.length()));

    std::uint8_t signature[EspressoRL::ED25519_SIGNATURE_BYTES]{};
    const bool signedOk = EspressoRL::ed25519Sign(
        seed, reinterpret_cast<const std::uint8_t *>(signInput.data()), signInput.size(), signature);
    std::memset(seed, 0, sizeof(seed));
    signInput.clear();
    signInput.shrink_to_fit();
    if (!signedOk) {
        result.outcome = UploadOutcome::TransientError;
        result.detail = "Ed25519 signing failed";
        return result;
    }
    const std::string signatureHex = EspressoRL::bytesToHexLower(signature, sizeof(signature));

    const String endpoint = baseUrl + "/functions/v1/espresso-rl-ingest";
    auto capture = makePsramUnique<HttpCaptureState>();
    if (!capture) {
        result.outcome = UploadOutcome::TransientError;
        result.detail = "Out of memory";
        return result;
    }
    capture->maxBodyBytes = MAX_JSON_RESPONSE_BYTES;

    arduino_esp_crt_bundle_set(gm_ca_bundle);
    esp_http_client_config_t cfg = {};
    cfg.url = endpoint.c_str();
    cfg.method = HTTP_METHOD_POST;
    cfg.event_handler = httpEventHandler;
    cfg.user_data = capture.get();
    cfg.crt_bundle_attach = arduino_esp_crt_bundle_attach;
    cfg.timeout_ms = HTTP_TIMEOUT_MS;
    cfg.buffer_size = 2048;
    cfg.buffer_size_tx = 2048;
    cfg.disable_auto_redirect = true;
    cfg.user_agent = "GaggiMate-EspressoRL";

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == nullptr) {
        result.outcome = UploadOutcome::TransientError;
        result.detail = "HTTP client init failed";
        return result;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "X-EspressoRL-Install-ID", installId.c_str());
    esp_http_client_set_header(client, "X-EspressoRL-Token-ID", tokenId.c_str());
    esp_http_client_set_header(client, "X-EspressoRL-Upload-ID", uploadId.c_str());
    esp_http_client_set_header(client, "X-EspressoRL-Timestamp", tsBuf);
    esp_http_client_set_header(client, "X-EspressoRL-Auth-Scheme", "ed25519");
    esp_http_client_set_header(client, "X-EspressoRL-Payload-Hash", payloadHashHex.c_str());
    esp_http_client_set_header(client, "X-EspressoRL-Signature", signatureHex.c_str());
    esp_http_client_set_post_field(client, bodyJson.c_str(), static_cast<int>(bodyJson.length()));

    const esp_err_t err = esp_http_client_perform(client);
    const int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : 0;
    esp_http_client_cleanup(client);

    result.httpStatus = status;
    result.retryAfterSeconds = capture->retryAfterSeconds;
    if (err != ESP_OK) {
        result.outcome = UploadOutcome::TransientError;
        result.detail = String("Upload transport failed: ") + esp_err_to_name(err);
        return result;
    }
    if (status == 200 || status == 201 || status == 202) {
        result.outcome = UploadOutcome::Accepted;
        return result;
    }
    if (status == 429) {
        result.outcome = UploadOutcome::RateLimited;
        result.detail = "Upload rate limited";
        return result;
    }
    if (status == 401 || status == 403) {
        result.outcome = UploadOutcome::AuthRejected;
        result.detail = String("Upload credential rejected (HTTP ") + String(status) + ")";
        return result;
    }
    if (status == 400 || status == 413 || status == 422) {
        result.outcome = UploadOutcome::SchemaRejected;
        result.detail = String("Upload payload rejected (HTTP ") + String(status) + ")";
        return result;
    }
    result.outcome = UploadOutcome::TransientError;
    result.detail = String("Upload HTTP ") + String(status);
    return result;
}

PriorFetchResult fetchCommunityPrior(const String &priorUrl, const String &currentEtag) {
    PriorFetchResult result;
    if (!isHttpsUrl(priorUrl)) {
        result.outcome = PriorFetchOutcome::ConfigError;
        result.detail = "Prior URL must use HTTPS";
        return result;
    }

    auto capture = makePsramUnique<HttpCaptureState>();
    if (!capture) {
        result.outcome = PriorFetchOutcome::TransientError;
        result.detail = "Out of memory";
        return result;
    }
    capture->maxBodyBytes = EspressoRL::ETP1_MAX_BYTES;

    arduino_esp_crt_bundle_set(gm_ca_bundle);
    esp_http_client_config_t cfg = {};
    cfg.url = priorUrl.c_str();
    cfg.method = HTTP_METHOD_GET;
    cfg.event_handler = httpEventHandler;
    cfg.user_data = capture.get();
    cfg.crt_bundle_attach = arduino_esp_crt_bundle_attach;
    cfg.timeout_ms = HTTP_TIMEOUT_MS;
    cfg.buffer_size = 2048;
    cfg.buffer_size_tx = 1024;
    cfg.disable_auto_redirect = true;
    cfg.user_agent = "GaggiMate-EspressoRL";

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == nullptr) {
        result.outcome = PriorFetchOutcome::TransientError;
        result.detail = "HTTP client init failed";
        return result;
    }
    if (!currentEtag.isEmpty()) {
        esp_http_client_set_header(client, "If-None-Match", currentEtag.c_str());
    }

    esp_err_t err = ESP_OK;
    int status = 0;
    for (int hop = 0; hop <= MAX_HTTPS_REDIRECTS; ++hop) {
        capture->body.clear();
        capture->bodyTruncated = false;
        capture->etag = "";
        err = esp_http_client_perform(client);
        if (err != ESP_OK) {
            break;
        }
        status = esp_http_client_get_status_code(client);
        if ((status == 301 || status == 302 || status == 307 || status == 308) && hop < MAX_HTTPS_REDIRECTS) {
            if (esp_http_client_set_redirection(client) != ESP_OK ||
                esp_http_client_get_transport_type(client) != HTTP_TRANSPORT_OVER_SSL) {
                err = ESP_ERR_INVALID_ARG;
                break;
            }
            continue;
        }
        break;
    }
    esp_http_client_cleanup(client);

    result.httpStatus = status;
    result.etag = capture->etag;
    if (err != ESP_OK) {
        result.outcome = capture->bodyTruncated ? PriorFetchOutcome::InvalidArtifact : PriorFetchOutcome::TransientError;
        result.detail = capture->bodyTruncated ? "Prior artifact exceeds 4 KiB ETP1 limit"
                                               : (String("Prior fetch failed: ") + esp_err_to_name(err));
        return result;
    }
    if (status == 304) {
        result.outcome = PriorFetchOutcome::NotModified;
        return result;
    }
    if (status == 404) {
        result.outcome = PriorFetchOutcome::NotFound;
        return result;
    }
    if (status != 200) {
        result.outcome = PriorFetchOutcome::TransientError;
        result.detail = String("Prior HTTP ") + String(status);
        return result;
    }

    String verifyErr;
    if (!verifyDownloadedEtp1(capture->body.data(), capture->body.size(), verifyErr)) {
        result.outcome = PriorFetchOutcome::InvalidArtifact;
        result.detail = verifyErr;
        return result;
    }

    result.outcome = PriorFetchOutcome::Downloaded;
    result.bytes = std::move(capture->body);
    return result;
}

} // namespace SupabaseDirectClient

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
