# Changelog

All notable changes to Manivecta are documented here. The project follows
[Semantic Versioning](https://semver.org/). As of 1.0.0, the public API is
frozen for backward compatibility. Breaking changes require a major version bump.

## [2.0.0] - 2026-12-17

Manivecta 2.0 ships a C++17 library with deterministic CPU replay, rollback
tools and optional CUDA and Vulkan backends. The four binary packages are
CPU-only. Extract an archive and point `CMAKE_PREFIX_PATH` at its
`manivecta` directory. Build from source for GPU support.

[Quick start](https://github.com/Stonki13/Manivecta/tree/v2.0.0#try-a-cpu-simulation) · [Installation](https://github.com/Stonki13/Manivecta/blob/v2.0.0/docs/packaging.md)

### Packaging and validation

- Corrected case-sensitive Linux builds, package discovery and public examples.
- Fixed Conan source builds and switched the vcpkg overlay to the checked-out sources.
- The rollback example now restores a local checkpoint, replays a delayed input
  and checks that the resulting client and server hashes agree.
- The Jolt comparison now checks grounding and slope behaviour in four
  character scenes alongside eleven rigid-body scenes.

### Changed — project renamed from Velox to Manivecta (BREAKING)

The project is now **Manivecta**. This is a source-breaking change for every
existing consumer. Review the changes to physics defaults below before upgrading.

Migration — mechanical, and a case-sensitive find/replace covers almost all of it:

| Before | After |
|---|---|
| `#include <velox/velox.h>` | `#include <manivecta/manivecta.h>` |
| `#include <velox/…>` | `#include <manivecta/…>` |
| `namespace velox` / `velox::` | `namespace manivecta` / `manivecta::` |
| `velox_World`, `velox_Vec3`, `velox_World_Create`, … | `manivecta_World`, `manivecta_Vec3`, `manivecta_World_Create`, … |
| `VELOX_BACKEND_CPU`, `VELOX_SHAPE_SPHERE`, … | `MANIVECTA_BACKEND_CPU`, `MANIVECTA_SHAPE_SPHERE`, … |
| `VELOX_HAS_CUDA`, `VELOX_API`, `VELOX_HD` | `MANIVECTA_HAS_CUDA`, `MANIVECTA_API`, `MANIVECTA_HD` |
| `find_package(Velox)` / `velox::velox` | `find_package(Manivecta)` / `manivecta::manivecta` |
| `-DVELOX_ENABLE_CUDA=…`, `-DVELOX_BUILD_…` | `-DMANIVECTA_ENABLE_CUDA=…`, `-DMANIVECTA_BUILD_…` |

The C API keeps its two-case convention: lowercase `manivecta_` for types and
functions, uppercase `MANIVECTA_` for macros and enum constants.

No compatibility shims are provided — the old names are gone rather than
deprecated, which is why this is a major version bump.

### Fixed — resting contact regression (bodies sank through surfaces)

Three defects introduced in "10 novel features, realistic vehicle physics,
sandbox visuals, AI/ML design" are fixed. Symptom: a radius-0.5 sphere resting
on a ground plane settled at y=0.339 instead of y=0.500, and the soak test
reported bodies falling through the floor. 9 CTest suites and 13 stress checks
were failing; all now pass (58/58).

- **Adaptive time stepping** — bodies were assigned an integration rate from
  their speed, so a body at rest integrated only once every 8 substeps while
  the contact solver ran every substep. Penetration could never be resolved,
  and the failure was self-reinforcing (a sunk body is slow, and a slow body
  stops integrating). Now **disabled by default**; opt in with
  `World::setEnableAdaptiveTimeStepping(true)`.
- **Predictive contacts** — contacts carried forward with the narrow phase
  skipped re-derived `bias0` and their local anchors inconsistently, corrupting
  the solver's live-gap term. Now **disabled by default**; opt in with
  `World::setEnablePredictiveContacts(true)`.
- **Vehicle suspension damping** — the compression/rebound conditional was
  inverted (the suspension "down" vector points downward, so a positive
  compression rate is extension, not compression), applying compression damping
  during rebound and vice versa. This caused oscillation and the vehicle
  "static hang: no lateral drift" failure.

Both performance features are retained behind their flags rather than removed,
so they can be corrected and re-enabled later.

### Fixed — UTF-8 BOMs in source files

250 tracked files had acquired a UTF-8 BOM. GLSL forbids any token before
`#version`, so `glslc` rejected the compute shaders and the build failed; BOMs
in `.github/workflows/*.yml` can also break YAML parsing. All stripped.

### Added — Vehicle physics realism (research-backed)

- **Steering ratio** (16:1 default), **speed-dependent steering reduction**,
  and **Ackermann geometry** (70% default) for realistic road-wheel behaviour.
  Sources: Gillespie §6.1, Bosch §Steering Systems.
- **Asymmetric suspension damping**: separate compression (bump) and rebound
  damping coefficients. Compression is lighter (~60% of rebound), matching
  real monotube dampers. Sources: Bosch Chassis Handbook, Milliken Ch. 6.
- **Front/rear suspension frequency split** (2.1 Hz front, 2.3 Hz rear)
  with 55/45 weight distribution. Source: Gillespie Table 5-1.
- **Separate front/rear anti-roll bar stiffness** for understeer/oversteer
  balance tuning. Source: Gillespie §6.6.
- **Tire load sensitivity**: friction coefficient decreases sub-linearly
  with increasing normal load (μ ∝ Fz^−0.12). Source: Gillespie §5.7.
- **Improved tire slip curve**: ~35% post-peak grip loss with exponential
  decay toward sliding friction, replacing the previous 15% linear drop.
  Source: Pacejka Ch. 4.
- **Friction ellipse** (separate longitudinal/lateral μ budgets) replacing
  the circular friction limit. Source: Pacejka Ch. 5.
- **Engine braking** torque (compression drag off-throttle).
- **Aerodynamic drag and lift** (½ρC_dAv² model). Source: Hucho.
- **Rolling resistance** (C_rr = 0.012). Source: Bosch.
- **Front/rear brake bias** (65/35 default) with configurable per-axle
  brake torque. Source: Gillespie §7.5.
- **Handbrake** input wired to rear wheels.
- **LSD preload torque** now functional in the differential model.
- **Realistic engine torque curve**: rises to peak at configurable RPM,
  tapers ~15% by redline.
- **Drivetrain efficiency** factor (88% default).
- `WheelState` gains `slipAngle` and `slipRatio` telemetry fields.
- `VehicleConfig` gains: `steeringRatio`, `maxSteerAngle`,
  `speedSteerReduction`, `speedSteerRefSpeed`, `ackermannFactor`,
  `brakeBiasFront`, `brakeTorqueFront`, `brakeTorqueRear`,
  `dragCoefficient`, `frontalArea`, `liftCoefficient`,
  `rollingResistanceCoeff`, `tireLoadSensitivity`, `tireSlidingFriction`,
  `peakSlipAngle`, `peakSlipRatio`, `enginePeakRPM`,
  `engineBrakingTorque`, `drivetrainEfficiency`,
  `suspensionFrequencyFrontHz`, `suspensionFrequencyRearHz`,
  `compressionDampingRatio`, `reboundDampingRatio`,
  `antiRollStiffnessFront`, `antiRollStiffnessRear`.
- `WheelConfig` gains: `compressionDamping`, `isFront`.

### Changed — Vehicle defaults (realistic MX-5 class)

- `chassisMass`: 1500 → 900 kg.
- `engineMaxTorque`: 500 → 150 N·m.
- `engineMaxRPM`: 8000 → 7000.
- `defaultTireFriction`: 1.4 → 1.1 (dry asphalt sports tire).
- `suspensionFrequencyHz`: 1.35 → 2.1 Hz.
- `WheelConfig.radius`: 0.35 → 0.29 m.
- `WheelConfig.suspensionStiffness`: 45000 → 20000 N/m.
- Removed `angularDamping = 0.25` hack on chassis; replaced with real
  aerodynamic drag in `Step()`.

### Added — Sandbox visual improvements

- **Shadow mapping**: 2048×2048 depth-only shadow pass with 4-tap PCF
  soft shadows, hardware compare sampler, and depth bias.
- **Blinn-Phong specular highlights** on all lit surfaces.
- **Hemisphere ambient lighting** (sky-blue above, warm ground bounce below).
- **ACES filmic tone mapping** and **gamma correction** (linear → sRGB).
- **Improved ground grid**: two-scale (1 m + 5 m) with exponential distance
  fade and radial darkening.
- **Contact point markers**: bright yellow 3D crosses at active contacts
  when debug lines are enabled.
- **Improved sky**: matched tone mapping pipeline for consistent color.

## [1.0.0] - 2026-07-22

### Added

- **Persistent contact manifold infrastructure** with Sutherland-Hodgman clipping
  for stable resting contacts and feature-keyed warm starting.
- `Vec2` type added to `math.h` for 2D operations.
- `Manifold`, `ManifoldPoint`, and `ContactFeature` types for advanced collision handling.

### Changed

- **Version 1.0.0**: Public API is now frozen. Future breaking changes require
  a major version bump per semantic versioning.
- README and package metadata updated for the 1.0 release.
- CPU worker dispatch now retains per-job completion state and re-notifies a
  stalled participant; the release suite repeats the stress executable five
  times to cover CI-style process launches.

## [0.5.0] - 2026-07-21

### Added

- **C API wrapper** (`include/Manivecta/MANIVECTA_c.h`) for C-compatible FFI integrations.
- Recording and replay exposed through the C API.
- C API coverage for joints, motors, character control, vehicles, and ragdolls.

## [0.4.0] - 2026-07-21

### Added

- `TaskSystem` interface fully wired into CPU backend parallel dispatch
  (`dispatchChunks`, `parallelChunks`, `integrate`) for game engine integration.
- `Motor` joint type — position-controlled constraint with max force/torque clamping.
- `World::addMotorJoint()` public API.
- `BodyEvent` Created/Destroyed lifecycle events alongside existing Moved events.
- Unit tests for character controller, vehicle model, and ragdoll builder.

### Changed

- Marked stale design sketches (`design/character_controller.h`, `design/vehicle.h`,
  `design/serialization.h`) as superseded by production implementations.

## [0.3.0] - 2026-07-21

### Added

- Per-body property setters: `setSensor()`, `setGravityScale()`, `setLinearDamping()`,
  `setAngularDamping()`, `setCollisionFilter()`, `setEnableSleep()`, `setFixedRotation()`,
  `wakeBody()`, `sleepBody()` with corresponding getters.
- `World::explode()` — radial impulse with linear falloff for gameplay effects.
- `enableSleep` and `fixedRotation` flags on `Body` struct, respected by the solver.
- `TaskSystem` interface for external task system injection (game engine job schedulers).
- `BodyEvent` struct and `World::bodyEvents()` for body lifecycle tracking (Moved events).
- `MANIVECTA_API` symbol visibility macro for shared library builds (dllexport/dllimport/visibility).
- `alignas(64)` on `Body` and `Contact` structs for cache-line alignment.
- Benchmark regression detection script (`scripts/benchmark_regression.py`).
- Unit tests for World API (body creation, removal, property setters, snapshot, explosion),
  joints (ball, hinge, distance, spring, prismatic, break events), and queries
  (raycast, overlap, shape cast).

## [0.2.0] - 2026-07-21

### Added

- Granular performance telemetry in `StepStats`: `broadPhaseProxies`,
  `narrowPhaseTests`, `islandCount`, `broadPhaseMs`, `narrowPhaseMs`,
  `contactSolverMs`, `jointSolverMs`, `ccdRecoveryMs`.
- `Backend::lastIslandCount()` diagnostic accessor.
- Doctest-based unit test framework with tests for math, GJK, mass properties,
  narrowphase, and serialization round-trips.
- `RoundedBoxShape` and `EllipsoidShape` collider types with GJK support,
  mass properties, raycasting, debug drawing, compound child support,
  runtime mutation, and scaling.
- `GPUResidentMode` enum and `World::gpuResidentMode()` / `setGPUResidentMode()`
  for controlling GPU-resident stepping on the CUDA backend.
- `BenchmarkConfig`, `BenchmarkResult`, and `runBenchmark()` / `runBenchmarkSuite()`
  for standardized performance measurement.

## [0.1.0] - 2026-07-19

### Added

- Public version constants and `manivecta::versionString()`.
- `MANIVECTA_DEPRECATED(message)` for source-compatible API transitions.
- Opt-in strict CPU determinism mode and cross-platform trace CI.

### Changed

- The public version header is the source of the CMake package version.
