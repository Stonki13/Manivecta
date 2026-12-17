cmake_minimum_required(VERSION 3.20)
include(cmake/version.cmake)
MANIVECTA_read_version("${CMAKE_CURRENT_SOURCE_DIR}/include/manivecta/version.h" MANIVECTA_VERSION)
project(manivecta VERSION ${MANIVECTA_VERSION} LANGUAGES CXX)

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Threads REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Keep Windows shared-library executables beside manivecta.dll. This makes CTest
# and direct example launches work without requiring callers to modify PATH.
if(WIN32 AND BUILD_SHARED_LIBS)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/$<CONFIG>")
endif()

option(MANIVECTA_BUILD_EXAMPLES "Build example programs" ON)
option(MANIVECTA_BUILD_BENCHMARKS "Build the performance benchmark suite" ON)
option(MANIVECTA_BUILD_SANDBOX "Build the optional GLFW/Vulkan interactive sandbox" OFF)
option(MANIVECTA_BUILD_DIFFTEST "Build differential tests against Jolt Physics" OFF)
option(MANIVECTA_ENABLE_CUDA "Build the optional NVIDIA CUDA GPU backend if a toolkit is found" ON)
option(MANIVECTA_ENABLE_VULKAN
       "Build the optional cross-vendor Vulkan compute backend if an SDK is found" ON)
set(MANIVECTA_CUDA_ARCHITECTURES "native" CACHE STRING
    "CUDA architectures passed to CMake when the CUDA backend is enabled")
set(MANIVECTA_CUDA_FAST_COMPILE "min" CACHE STRING
    "CUDA 13+ device fast-compile mode (0, min, mid, or max)")
set_property(CACHE MANIVECTA_CUDA_FAST_COMPILE PROPERTY STRINGS 0 min mid max)
option(MANIVECTA_STRICT_FLOATING_POINT
       "Build the CPU reference path with reproducible floating-point semantics" OFF)
set(MANIVECTA_PACKAGE_NEEDS_CUDA OFF)
set(MANIVECTA_HAS_CUDA 0)
set(MANIVECTA_HAS_VULKAN 0)

add_library(manivecta
    src/world.cpp
    src/solver.cpp
    src/queries.cpp
    src/debug.cpp
    src/character.cpp
    src/ragdoll.cpp
    src/vehicle.cpp
    src/serialization.cpp
    src/serialization_v2.cpp
    src/rollback.cpp
    src/benchmark.cpp
    src/manivecta_c.cpp
    src/stable_api.cpp
    src/manifold.cpp
    src/sleep.cpp
    src/softbody.cpp
    src/sound.cpp
)
if(WIN32 AND BUILD_SHARED_LIBS)
    # The C++ API is header-declared rather than individually annotated with
    # MANIVECTA_API. Generate the import library from its public implementation
    # symbols so installed shared packages link correctly on Windows.
    set_target_properties(manivecta PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
target_include_directories(manivecta PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
add_library(manivecta::manivecta ALIAS manivecta)
target_link_libraries(manivecta PUBLIC Threads::Threads)

if(MANIVECTA_ENABLE_CUDA)
    include(CheckLanguage)
    check_language(CUDA)
    if(CMAKE_CUDA_COMPILER)
        enable_language(CUDA)
        set(CMAKE_CUDA_STANDARD 17)
        set_property(TARGET manivecta PROPERTY CUDA_ARCHITECTURES ${MANIVECTA_CUDA_ARCHITECTURES})
        target_sources(manivecta PRIVATE src/backend_cuda.cu)
        # backend_cuda.cu is template-heavy. CUDA 12+ can parallelize both its
        # device optimizer and ptxas without changing program semantics.
        if(CMAKE_CUDA_COMPILER_VERSION VERSION_GREATER_EQUAL 12.0)
            target_compile_options(manivecta PRIVATE
                $<$<COMPILE_LANGUAGE:CUDA>:--split-compile=0>
                $<$<COMPILE_LANGUAGE:CUDA>:-Xptxas=--split-compile=0>)
        endif()
        if(CMAKE_CUDA_COMPILER_VERSION VERSION_GREATER_EQUAL 13.0 AND
           NOT MANIVECTA_CUDA_FAST_COMPILE STREQUAL "0")
            target_compile_options(manivecta PRIVATE
                $<$<COMPILE_LANGUAGE:CUDA>:--Ofast-compile=${MANIVECTA_CUDA_FAST_COMPILE}>)
        endif()
        set(MANIVECTA_HAS_CUDA 1)
        find_package(CUDAToolkit REQUIRED)
        target_link_libraries(manivecta PUBLIC CUDA::cudart)
        set(MANIVECTA_PACKAGE_NEEDS_CUDA ON)
        message(STATUS "manivecta: CUDA backend enabled")
    else()
        message(STATUS "manivecta: no CUDA toolkit found, CPU backend only")
    endif()
endif()

# Optional cross-vendor Vulkan compute backend (NVIDIA/AMD/Intel). Requires a
# Vulkan SDK at build time (headers, loader, and glslc for GLSL -> SPIR-V);
# consumers without one build CPU/CUDA-only exactly as before. The integrate
# shader is compiled and embedded at build time so the installed library has
# no runtime file dependency.
if(MANIVECTA_ENABLE_VULKAN)
    find_package(Vulkan QUIET)
    if(Vulkan_FOUND AND Vulkan_GLSLC_EXECUTABLE)
        set(MANIVECTA_spv_dir ${CMAKE_CURRENT_BINARY_DIR}/generated)
        file(MAKE_DIRECTORY ${MANIVECTA_spv_dir})
        foreach(shader IN ITEMS integrate solve_contacts narrow_sphere integrate_transforms)
            add_custom_command(
                OUTPUT ${MANIVECTA_spv_dir}/${shader}_spv.h
                COMMAND ${Vulkan_GLSLC_EXECUTABLE} -O
                        ${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/${shader}.comp
                        -o ${MANIVECTA_spv_dir}/${shader}.spv
                COMMAND ${CMAKE_COMMAND}
                        -DINPUT=${MANIVECTA_spv_dir}/${shader}.spv
                        -DOUTPUT=${MANIVECTA_spv_dir}/${shader}_spv.h
                        -DSYMBOL=MANIVECTA_${shader}_spv
                        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_spirv.cmake
                DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/shaders/${shader}.comp
                        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/embed_spirv.cmake
                COMMENT "manivecta: compiling ${shader}.comp to embedded SPIR-V")
            target_sources(manivecta PRIVATE ${MANIVECTA_spv_dir}/${shader}_spv.h)
        endforeach()
        target_sources(manivecta PRIVATE src/backend_vulkan.cpp)
        target_include_directories(manivecta PRIVATE ${MANIVECTA_spv_dir})
        target_link_libraries(manivecta PRIVATE Vulkan::Vulkan)
        set(MANIVECTA_HAS_VULKAN 1)
        message(STATUS "manivecta: Vulkan compute backend enabled")
    else()
        message(STATUS "manivecta: no Vulkan SDK with glslc found, Vulkan backend disabled")
    endif()
endif()

# Consumers and implementation files must see an explicit value in CPU-only
# builds too. Undefined preprocessor symbols silently evaluate to zero and can
# conceal an accidental CUDA-only dependency.
target_compile_definitions(manivecta PUBLIC MANIVECTA_HAS_CUDA=${MANIVECTA_HAS_CUDA})
target_compile_definitions(manivecta PUBLIC MANIVECTA_HAS_VULKAN=${MANIVECTA_HAS_VULKAN})

# Symbol export/import for shared builds (see include/manivecta/version.h). The
# library itself is compiled with MANIVECTA_BUILDING_SHARED so its public symbols
# are exported; consumers linking the installed shared package receive
# MANIVECTA_USING_SHARED so the headers switch to dllimport. Both are gated on the
# resolved target type, so static builds (the default for Conan and for static
# vcpkg triplets) are unaffected and the same install rules serve both package
# managers and both library types.
if(BUILD_SHARED_LIBS)
    target_compile_definitions(manivecta PRIVATE MANIVECTA_BUILDING_SHARED)
    target_compile_definitions(manivecta INTERFACE MANIVECTA_USING_SHARED)
endif()

include(cmake/determinism.cmake)
MANIVECTA_configure_floating_point(manivecta ${MANIVECTA_STRICT_FLOATING_POINT})
include(cmake/platform.cmake)
MANIVECTA_configure_platform(manivecta)

if(MANIVECTA_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(MANIVECTA_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(MANIVECTA_BUILD_SANDBOX)
    add_subdirectory(examples/sandbox)
endif()

if(BUILD_TESTING)
    add_subdirectory(tests/unit)
    add_subdirectory(tests/cross_platform)
endif()

if(MANIVECTA_BUILD_DIFFTEST)
    add_subdirectory(tests/difftest)
endif()

install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/manivecta)
install(TARGETS manivecta EXPORT ManivectaTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/manivecta DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
configure_package_config_file(
    cmake/ManivectaConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/ManivectaConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Manivecta)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/ManivectaConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion)
install(EXPORT ManivectaTargets
    FILE ManivectaTargets.cmake
    NAMESPACE manivecta::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Manivecta)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/ManivectaConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/ManivectaConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Manivecta)
