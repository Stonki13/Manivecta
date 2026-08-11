#pragma once

#include <cstdint>

namespace manivecta {

// Semantic version of the public Manivecta API. CMake reads these constants when
// configuring the package, so installed package metadata cannot drift from the
// headers consumers compile against.
inline constexpr uint32_t kVersionMajor = 1;
inline constexpr uint32_t kVersionMinor = 0;
inline constexpr uint32_t kVersionPatch = 0;
inline constexpr const char kVersionString[] = "1.0.0";
inline constexpr uint32_t kMinCxxStandard = 17;

inline constexpr const char* versionString() { return kVersionString; }

} // namespace manivecta

#if defined(_MSC_VER)
#define MANIVECTA_DEPRECATED(message) __declspec(deprecated(message))
#elif defined(__GNUC__) || defined(__clang__)
#define MANIVECTA_DEPRECATED(message) __attribute__((deprecated(message)))
#else
#define MANIVECTA_DEPRECATED(message)
#endif

#if defined(MANIVECTA_BUILDING_SHARED)
  #if defined(_MSC_VER)
    #define MANIVECTA_API __declspec(dllexport)
  #elif defined(__GNUC__) || defined(__clang__)
    #define MANIVECTA_API __attribute__((visibility("default")))
  #else
    #define MANIVECTA_API
  #endif
#elif defined(MANIVECTA_USING_SHARED)
  #if defined(_MSC_VER)
    #define MANIVECTA_API __declspec(dllimport)
  #else
    #define MANIVECTA_API
  #endif
#else
  #define MANIVECTA_API
#endif
