#pragma once

/**
 * @file api_version.h
 * @brief API stability guarantees for the Manivecta physics engine.
 *
 * This header provides:
 *   - Semantic versioning macros (compile-time and preprocessor)
 *   - ABI compatibility checks (struct sizes, alignments, offsets)
 *   - Deprecation warning infrastructure
 *   - Feature detection macros
 *
 * Include this header in any translation unit that needs to verify it was
 * compiled against a compatible version of Manivecta.
 */

#include "version.h"
#include "platform.h"

#include <cstddef>
#include <cstdint>

// ---------------------------------------------------------------------------
// Semantic versioning macros
// ---------------------------------------------------------------------------

/// Encode a semantic version triple into a single comparable integer.
#define MANIVECTA_VERSION_ENCODE(major, minor, patch) \
    (((major) * 10000u) + ((minor) * 100u) + (patch))

/// The version of the headers being compiled against.
#define MANIVECTA_VERSION \
    MANIVECTA_VERSION_ENCODE(MANIVECTA_VERSION_MAJOR, MANIVECTA_VERSION_MINOR, MANIVECTA_VERSION_PATCH)

// Mirror the C++ constants as preprocessor macros so #if guards work.
#define MANIVECTA_VERSION_MAJOR 2
#define MANIVECTA_VERSION_MINOR 0
#define MANIVECTA_VERSION_PATCH 0

/// Human-readable version string.
#define MANIVECTA_VERSION_STRING "2.0.0"

/// Minimum C++ standard required (encoded as YYYYMM, e.g. 201703 for C++17).
#define MANIVECTA_MIN_CXX_STANDARD 201703L

/// The minimum API version this header set is backward-compatible with.
/// Consumers compiled against any version >= this and <= MANIVECTA_VERSION
/// will link and run correctly.
#define MANIVECTA_ABI_COMPATIBLE_SINCE MANIVECTA_VERSION_ENCODE(2, 0, 0)

// ---------------------------------------------------------------------------
// Compile-time version assertion
// ---------------------------------------------------------------------------

/**
 * @brief Static-assert that the headers match an expected version.
 *
 * Place this at file scope in a consumer translation unit to fail the build
 * immediately if the installed headers are older than required:
 *
 * @code
 * MANIVECTA_REQUIRE_VERSION(1, 0, 0);
 * @endcode
 */
#define MANIVECTA_REQUIRE_VERSION(major, minor, patch)                            \
    static_assert(                                                            \
        MANIVECTA_VERSION >= MANIVECTA_VERSION_ENCODE(major, minor, patch),           \
        "Manivecta headers are older than required (" #major "." #minor "." #patch ")")

/**
 * @brief Static-assert that the headers are not newer than a maximum version.
 *
 * Useful for pinning a build to a known-good API surface.
 */
#define MANIVECTA_MAX_VERSION(major, minor, patch)                                \
    static_assert(                                                            \
        MANIVECTA_VERSION <= MANIVECTA_VERSION_ENCODE(major, minor, patch),           \
        "Manivecta headers are newer than the maximum supported version")

// ---------------------------------------------------------------------------
// ABI compatibility checks
// ---------------------------------------------------------------------------

/**
 * @brief Compile-time ABI layout verification.
 *
 * Each MANIVECTA_ABI_CHECK_* macro static-asserts a property of a public struct.
 * If any assertion fires, the ABI has changed in a breaking way and the
 * library must be recompiled (or the consumer must update).
 */

/// Assert the size of a type in bytes.
#define MANIVECTA_ABI_CHECK_SIZE(Type, expected_bytes)                            \
    static_assert(sizeof(Type) == (expected_bytes),                           \
        "ABI break: sizeof(" #Type ") changed")

/// Assert the alignment of a type in bytes.
#define MANIVECTA_ABI_CHECK_ALIGN(Type, expected_align)                           \
    static_assert(alignof(Type) == (expected_align),                          \
        "ABI break: alignof(" #Type ") changed")

/// Assert the byte offset of a member within a struct.
#define MANIVECTA_ABI_CHECK_OFFSET(Type, member, expected_offset)                 \
    static_assert(offsetof(Type, member) == (expected_offset),                \
        "ABI break: offset of " #Type "::" #member " changed")

/// Combined size + alignment check.
#define MANIVECTA_ABI_CHECK(Type, expected_bytes, expected_align)                 \
    MANIVECTA_ABI_CHECK_SIZE(Type, expected_bytes);                               \
    MANIVECTA_ABI_CHECK_ALIGN(Type, expected_align)

// ---------------------------------------------------------------------------
// Deprecation infrastructure
// ---------------------------------------------------------------------------

// MANIVECTA_DEPRECATED is defined in version.h; re-export guard here for
// consumers that include only api_version.h.
#ifndef MANIVECTA_DEPRECATED
  #if defined(_MSC_VER)
    #define MANIVECTA_DEPRECATED(message) __declspec(deprecated(message))
  #elif defined(__GNUC__) || defined(__clang__)
    #define MANIVECTA_DEPRECATED(message) __attribute__((deprecated(message)))
  #else
    #define MANIVECTA_DEPRECATED(message)
  #endif
#endif

/**
 * @brief Mark a symbol as deprecated since a specific version.
 *
 * Usage:
 * @code
 * MANIVECTA_DEPRECATED_SINCE(1, 1, "use World::stepFixed() instead")
 * void step(float dt);
 * @endcode
 */
#define MANIVECTA_DEPRECATED_SINCE(major, minor, message)                         \
    MANIVECTA_DEPRECATED("Deprecated since " #major "." #minor ": " message)

/**
 * @brief Mark a symbol for removal in a future version.
 *
 * Usage:
 * @code
 * MANIVECTA_REMOVAL_IN(2, 0, "migrate to the v2 serialization API")
 * void serializeLegacy(Buffer& buf);
 * @endcode
 */
#define MANIVECTA_REMOVAL_IN(major, minor, message)                               \
    MANIVECTA_DEPRECATED("Will be removed in " #major "." #minor ": " message)

/**
 * @brief Conditionally deprecate based on the current version.
 *
 * When MANIVECTA_VERSION >= the deprecation version the symbol is marked
 * deprecated; otherwise it compiles cleanly. This allows headers to carry
 * future deprecation annotations that activate only when the version bumps.
 */
#if MANIVECTA_VERSION >= MANIVECTA_VERSION_ENCODE(1, 1, 0)
  #define MANIVECTA_DEPRECATED_IF_1_1(message) MANIVECTA_DEPRECATED(message)
#else
  #define MANIVECTA_DEPRECATED_IF_1_1(message)
#endif

#if MANIVECTA_VERSION >= MANIVECTA_VERSION_ENCODE(2, 0, 0)
  #define MANIVECTA_DEPRECATED_IF_2_0(message) MANIVECTA_DEPRECATED(message)
#else
  #define MANIVECTA_DEPRECATED_IF_2_0(message)
#endif

// ---------------------------------------------------------------------------
// Feature detection macros
// ---------------------------------------------------------------------------

/// Defined to 1 when the CUDA backend is compiled in.
#ifndef MANIVECTA_HAS_CUDA
#define MANIVECTA_HAS_CUDA 0
#endif

/// Defined to 1 when the deterministic replay system is available.
#ifndef MANIVECTA_HAS_REPLAY
#define MANIVECTA_HAS_REPLAY 1
#endif

/// Defined to 1 when the character controller module is available.
#ifndef MANIVECTA_HAS_CHARACTER
#define MANIVECTA_HAS_CHARACTER 1
#endif

/// Defined to 1 when the vehicle module is available.
#ifndef MANIVECTA_HAS_VEHICLE
#define MANIVECTA_HAS_VEHICLE 1
#endif

/// Defined to 1 when the ragdoll module is available.
#ifndef MANIVECTA_HAS_RAGDOLL
#define MANIVECTA_HAS_RAGDOLL 1
#endif

/// Defined to 1 when the v2 serialization format is available.
#ifndef MANIVECTA_HAS_SERIALIZATION_V2
#define MANIVECTA_HAS_SERIALIZATION_V2 1
#endif

/// Defined to 1 when the stable C API (stable_api.h) is available.
#ifndef MANIVECTA_HAS_STABLE_C_API
#define MANIVECTA_HAS_STABLE_C_API 1
#endif

/// Defined to 1 when continuous collision detection is available.
#ifndef MANIVECTA_HAS_CCD
#define MANIVECTA_HAS_CCD 1
#endif

/// Defined to 1 when the debug draw interface is available.
#ifndef MANIVECTA_HAS_DEBUG_DRAW
#define MANIVECTA_HAS_DEBUG_DRAW 1
#endif

/**
 * @brief Query a feature at compile time.
 *
 * @code
 * #if MANIVECTA_FEATURE(CUDA)
 *     // use CUDA path
 * #endif
 * @endcode
 */
#define MANIVECTA_FEATURE(name) MANIVECTA_HAS_##name

// ---------------------------------------------------------------------------
// C++ namespace-level helpers
// ---------------------------------------------------------------------------

#ifdef __cplusplus
namespace manivecta {
namespace api {

/// Runtime version query (mirrors the preprocessor macros).
inline constexpr uint32_t versionMajor() { return MANIVECTA_VERSION_MAJOR; }
inline constexpr uint32_t versionMinor() { return MANIVECTA_VERSION_MINOR; }
inline constexpr uint32_t versionPatch() { return MANIVECTA_VERSION_PATCH; }
inline constexpr uint32_t versionEncoded() { return MANIVECTA_VERSION; }
inline constexpr const char* versionStr() { return MANIVECTA_VERSION_STRING; }

/// The minimum version this build is ABI-compatible back to.
inline constexpr uint32_t abiCompatibleSince() { return MANIVECTA_ABI_COMPATIBLE_SINCE; }

/**
 * @brief Check whether a target version is ABI-compatible with this build.
 * @param targetEncoded A version produced by MANIVECTA_VERSION_ENCODE.
 * @return true if the target is within the compatible range.
 */
inline constexpr bool isAbiCompatible(uint32_t targetEncoded) {
    return targetEncoded >= abiCompatibleSince() && targetEncoded <= versionEncoded();
}

} // namespace api
} // namespace manivecta
#endif // __cplusplus
