from conan import ConanFile
from conan.tools.cmake import CMake, CMakeToolchain, cmake_layout
from pathlib import Path
import re


class ManivectaConan(ConanFile):
    name = "manivecta"
    license = "MIT"
    url = "https://github.com/Stonki13/manivecta"
    description = (
        "C++17 3D rigid-body physics with CCD and optional NVIDIA CUDA acceleration"
    )
    topics = (
        "physics", "rigid-body", "game-development", "ccd", "cuda",
        "deterministic-simulation",
    )
    settings = "os", "arch", "compiler", "build_type"
    options = {"shared": [True, False], "fPIC": [True, False], "with_cuda": [True, False]}
    default_options = {"shared": False, "fPIC": True, "with_cuda": False}
    exports_sources = "CMakeLists.txt", "cmake/*", "include/*", "src/*", "LICENSE*"

    def set_version(self):
        with (Path(self.recipe_folder) / "include/manivecta/version.h").open(encoding="utf-8") as header:
            source = header.read()
        components = []
        for component in ("Major", "Minor", "Patch"):
            match = re.search(r"kVersion%s = ([0-9]+)" % component, source)
            if not match:
                raise ValueError("Manivecta version header is malformed")
            components.append(match.group(1))
        self.version = ".".join(components)

    def config_options(self):
        if self.settings.os == "Windows":
            del self.options.fPIC

    def layout(self):
        cmake_layout(self)

    def generate(self):
        toolchain = CMakeToolchain(self)
        toolchain.variables["BUILD_TESTING"] = False
        toolchain.variables["MANIVECTA_BUILD_BENCHMARKS"] = False
        toolchain.variables["MANIVECTA_ENABLE_VULKAN"] = False
        toolchain.variables["MANIVECTA_BUILD_EXAMPLES"] = False
        toolchain.variables["MANIVECTA_ENABLE_CUDA"] = bool(self.options.with_cuda)
        toolchain.variables["BUILD_SHARED_LIBS"] = bool(self.options.shared)
        toolchain.generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()

    def package(self):
        cmake = CMake(self)
        cmake.install()

    def package_info(self):
        self.cpp_info.set_property("cmake_file_name", "Manivecta")
        self.cpp_info.set_property("cmake_target_name", "manivecta::manivecta")
        self.cpp_info.libs = ["manivecta"]
        if self.settings.os == "Linux":
            self.cpp_info.system_libs = ["pthread"]
        if self.options.shared:
            self.cpp_info.defines.append("MANIVECTA_USING_SHARED")
