#ifndef SUPABASEDIRECTCLIENT_H
#define SUPABASEDIRECTCLIENT_H

#if defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)

#include <Arduino.h>
#include <cstdint>
#include <display/util/PsramStlAllocator.h>
#include <vector>

namespace SupabaseDirectClient {

using AbortCheckFn = bool (*)(void *ctx);

enum class RegisterOutcome : std::uint8_t {
    Registered,
    RateLimited,
    Aborted,
    TransientError,
    ConfigError,
};

struct RegisterResult {
    RegisterOutcome outcome = RegisterOutcome::TransientError;
    String installId;
    String tokenId;
    String ed25519SeedHex;
    String ed25519PubHex;
    int httpStatus = 0;
    int retryAfterSeconds = 0;
    String detail;
};

enum class UploadOutcome : std::uint8_t {
    Accepted,
    RateLimited,
    AuthRejected,
    SchemaRejected,
    TransientError,
    ConfigError,
};

struct UploadResult {
    UploadOutcome outcome = UploadOutcome::TransientError;
    int httpStatus = 0;
    int retryAfterSeconds = 0;
    String detail;
};

enum class PriorFetchOutcome : std::uint8_t {
    Downloaded,
    NotModified,
    NotFound,
    InvalidArtifact,
    TransientError,
    ConfigError,
};

struct PriorFetchResult {
    PriorFetchOutcome outcome = PriorFetchOutcome::TransientError;
    std::vector<std::uint8_t, PsramStlAllocator<std::uint8_t>> bytes;
    String etag;
    int httpStatus = 0;
    String detail;
};

/// Generates a hardware-random Ed25519 keypair, cooperatively solves the 16-bit Hashcash PoW,
/// and registers the public key with `/functions/v1/espresso-rl-register` over pinned TLS.
RegisterResult registerInstall(const String &baseUrl, std::int64_t nowEpochSec, AbortCheckFn shouldAbort,
                               void *abortCtx);

/// Signs `"{timestamp}.{body}"` with the device's Ed25519 seed and POSTs to `/functions/v1/espresso-rl-ingest`.
UploadResult uploadRecord(const String &baseUrl, const String &installId, const String &tokenId,
                          const String &ed25519SeedHex, const String &uploadId, const String &bodyJson,
                          std::int64_t nowEpochSec);

/// Downloads an optional ETP1 community trajectory prior over pinned HTTPS and validates its
/// magic, CRC32, finiteness, bounds, approval gate, and (when pinned) Ed25519 signature before returning.
PriorFetchResult fetchCommunityPrior(const String &priorUrl, const String &currentEtag);

} // namespace SupabaseDirectClient

#endif // defined(GAGGIMATE_ENABLE_ONBOARD_ESPRESSORL) && !defined(GAGGIMATE_SIM)
#endif // SUPABASEDIRECTCLIENT_H
