include(FetchContent)

# GLFW for windowing + Vulkan surface creation.
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
# GLFW 3.4 enables Wayland when its scanner is present. Minimal Linux build
# images often omit that tool but still support GLFW's X11 backend, so choose
# the available backend rather than failing configuration for an optional demo.
if(UNIX AND NOT APPLE)
    find_program(MANIVECTA_WAYLAND_SCANNER wayland-scanner)
    if(NOT MANIVECTA_WAYLAND_SCANNER)
        set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
    endif()
endif()
FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG 3.4
    GIT_SHALLOW TRUE
)

# Vulkan-Headers only: the loader (vulkan-1.dll / libvulkan) is resolved at
# runtime, so no LunarG SDK or import library is needed to build or run.
# Only the C headers are used. Vulkan-Headers enables its C++20 module
# on GCC 14+ even with Unix Makefiles, which cannot generate module builds.
set(VULKAN_HEADERS_ENABLE_MODULE OFF CACHE BOOL "Build the Vulkan-Hpp module")
FetchContent_Declare(
    vulkan_headers
    GIT_REPOSITORY https://github.com/KhronosGroup/Vulkan-Headers.git
    GIT_TAG v1.3.290
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(glfw vulkan_headers)

add_executable(MANIVECTA_sandbox
    main.cpp
    window.cpp
    input.cpp
    renderer.cpp
)

target_include_directories(MANIVECTA_sandbox PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(MANIVECTA_sandbox PRIVATE
    manivecta
    glfw
    Vulkan::Headers)
target_compile_definitions(MANIVECTA_sandbox PRIVATE VK_NO_PROTOTYPES)
target_compile_features(MANIVECTA_sandbox PRIVATE cxx_std_17)

if(UNIX)
    target_link_libraries(MANIVECTA_sandbox PRIVATE ${CMAKE_DL_LIBS})
endif()

add_custom_command(TARGET MANIVECTA_sandbox POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_CURRENT_SOURCE_DIR}/scenes.json
        $<TARGET_FILE_DIR:MANIVECTA_sandbox>/scenes.json
)

if(BUILD_TESTING)
    add_test(NAME manivecta.sandbox COMMAND MANIVECTA_sandbox --selftest)
    set_tests_properties(manivecta.sandbox PROPERTIES
        WORKING_DIRECTORY $<TARGET_FILE_DIR:MANIVECTA_sandbox>)
endif()
