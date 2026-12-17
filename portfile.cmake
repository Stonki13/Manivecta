# vcpkg port for Manivecta. Together with the sibling vcpkg.json this directory is a
# valid overlay/registry port: `vcpkg install manivecta --overlay-ports=<this dir>`
# builds and installs the library, public headers, and the CMake package config
# consumed via find_package(Manivecta).
#
# Static vs shared is controlled by the active triplet's VCPKG_LIBRARY_LINKAGE;
# vcpkg_cmake_configure forwards BUILD_SHARED_LIBS accordingly and the project's
# CMakeLists defines MANIVECTA_BUILDING_SHARED / MANIVECTA_USING_SHARED from the resolved
# target type, so both linkages export/import symbols correctly.

# This is a source-tree overlay. Use the same checkout as the manifest,
# including for new releases before a matching tag exists. No remote fetch.
set(SOURCE_PATH "${CURRENT_PORT_DIR}")
include("${SOURCE_PATH}/cmake/version.cmake")
MANIVECTA_read_version("${SOURCE_PATH}/include/manivecta/version.h" source_version)
if(NOT "${source_version}" STREQUAL "${VERSION}")
    message(FATAL_ERROR "Manivecta header and vcpkg manifest versions differ")
endif()

vcpkg_check_features(OUT_FEATURE_OPTIONS FEATURE_OPTIONS
    FEATURES
        cuda MANIVECTA_ENABLE_CUDA
)

vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        ${FEATURE_OPTIONS}
        -DMANIVECTA_BUILD_EXAMPLES=OFF
        -DMANIVECTA_BUILD_BENCHMARKS=OFF
        -DMANIVECTA_ENABLE_VULKAN=OFF
        -DMANIVECTA_BUILD_SANDBOX=OFF
        -DMANIVECTA_BUILD_DIFFTEST=OFF
        -DBUILD_TESTING=OFF
)

vcpkg_cmake_install()

# Relocate the installed CMake package (lib/cmake/Manivecta) into share/manivecta and
# fix up the imported target paths so find_package(Manivecta CONFIG) works for
# consumers in both static and shared triplets.
vcpkg_cmake_config_fixup(PACKAGE_NAME Manivecta CONFIG_PATH lib/cmake/Manivecta)
vcpkg_fixup_pkgconfig()

file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/include")
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug/share")

vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE")
