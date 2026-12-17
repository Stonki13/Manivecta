# Packaging And Releases

Manivecta installs a standard CMake package named `Manivecta`:

```powershell
cmake -S . -B build -DMANIVECTA_ENABLE_CUDA=OFF -DMANIVECTA_ENABLE_VULKAN=OFF -DMANIVECTA_BUILD_EXAMPLES=OFF
cmake --build build --config Release
cmake --install build --config Release --prefix install
```

A consumer then uses:

```cmake
find_package(Manivecta CONFIG REQUIRED)
target_link_libraries(my_game PRIVATE manivecta::manivecta)
```

The CI package-consumer smoke test configures and links this exact path after
every CPU platform build. `tests/package_consumer` is kept intentionally small
so it verifies package metadata, public includes, static linking, and a basic
simulation without depending on the source tree's include paths.

## Conan

`conanfile.py` is a Conan 2 source-build recipe. It derives the package version
from `include/manivecta/version.h`; it does not download opaque prebuilt binaries.

```powershell
conan create . --build=missing -o manivecta/*:with_cuda=False
```

The `with_cuda` option defaults to off, making the generated package portable
across Intel and AMD CPUs and systems without an NVIDIA toolkit. CUDA packages
require a compatible toolkit on both build and consumer machines.

## vcpkg

The repository root doubles as a vcpkg port: `vcpkg.json` is the manifest and
`portfile.cmake` builds and installs the library, the public headers, and the
CMake package config consumed through `find_package(Manivecta)`. The port derives
its version from the `vcpkg.json` `version` field, which must be kept in sync
with `kVersionMajor/Minor/Patch` in `include/manivecta/version.h` (vcpkg cannot read
the header at manifest-parse time).

Use the source-tree overlay from a clean checkout of the desired version.
For a reproducible 2.0 build, check out the signed `v2.0.0` tag first.
Run this command from the repository root in PowerShell.

```powershell
vcpkg install manivecta --classic "--overlay-ports=$PWD"
```

The overlay builds local sources and checks the header version against
the manifest. Local edits affect the build. The port does not download a
second copy or depend on a public registry entry. Use the vcpkg CMake
toolchain in your application and link the installed target.

```cmake
find_package(Manivecta CONFIG REQUIRED)
target_link_libraries(my_game PRIVATE manivecta::manivecta)
```

Notes:

- Static vs shared is selected by the active triplet's `VCPKG_LIBRARY_LINKAGE`;
  `vcpkg_cmake_configure` forwards `BUILD_SHARED_LIBS` and the build defines
  `MANIVECTA_BUILDING_SHARED` / `MANIVECTA_USING_SHARED` from the resolved target type,
  so both linkages export and import symbols correctly.
- The optional CUDA backend is opt-in via the `cuda` feature:
  `vcpkg install "manivecta[cuda]" --classic "--overlay-ports=$PWD"`. As with Conan, the default is CPU-only so the
  package stays portable across Intel and AMD machines without an NVIDIA toolkit.

## Tagged Releases

The `Release` workflow runs for `v*` tags or manual dispatch. It creates
CPU-only Windows x64, Linux x64, macOS x64, and macOS arm64 install trees,
archives each one and checks the installed library with a separate application.
Only a tag run publishes the four archives and SHA256SUMS to GitHub. Publishing to Conan Center or the public vcpkg registry
remains a separate maintainer action after a tagged artifact passes this
pipeline.
