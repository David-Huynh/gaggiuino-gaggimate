#ifndef ESPRESSORL_CORE_ED25519_VERIFY_H
#define ESPRESSORL_CORE_ED25519_VERIFY_H

#include <cstddef>
#include <cstdint>

namespace EspressoRL {

constexpr std::size_t ED25519_SEED_BYTES = 32;
constexpr std::size_t ED25519_PUBLIC_KEY_BYTES = 32;
constexpr std::size_t ED25519_SIGNATURE_BYTES = 64;

/// Pure-C++17 RFC 8032 Ed25519 public key derivation from a 32-byte private seed.
/// Allocates working points off-stack via std::unique_ptr to keep embedded task stack frames < 1 KB.
bool ed25519DerivePublicKey(const std::uint8_t seed[ED25519_SEED_BYTES],
                            std::uint8_t publicKeyOut[ED25519_PUBLIC_KEY_BYTES]);

/// Pure-C++17 RFC 8032 Ed25519 deterministic signature generation (canonical S < L).
/// Allocates working points off-stack via std::unique_ptr and scrubs sensitive workspace bytes before return.
bool ed25519Sign(const std::uint8_t seed[ED25519_SEED_BYTES], const std::uint8_t *message, std::size_t messageLen,
                 std::uint8_t signatureOut[ED25519_SIGNATURE_BYTES]);

/// Pure-C++17 RFC 8032 Ed25519 signature verification (zero external/framework deps).
/// Enforces strict canonical encoding (y < 2^255 - 19, canonical sign bit, and S < L).
bool ed25519Verify(const std::uint8_t publicKey[ED25519_PUBLIC_KEY_BYTES], const std::uint8_t *message,
                   std::size_t messageLen, const std::uint8_t signature[ED25519_SIGNATURE_BYTES]);

} // namespace EspressoRL

#endif // ESPRESSORL_CORE_ED25519_VERIFY_H
