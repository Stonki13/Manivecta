# Manivecta Next-Gen Feature Roadmap

**Status:** DRAFT — pending AI/ML fork design agent
**Date:** 2026-07-25
**Sources:** Competitor gap analysis (8 engines), Academic survey (10 papers, SIGGRAPH 2022-2026)

---

## Key Finding

No physics engine offers more than 2 of 10 advanced capabilities. The intersection
of GPU-native + differentiable + adaptive + unified is **completely empty**.
Manivecta can own this space.

---

## Tier 1: Ship in v1.1 (high impact, moderate effort)

### 1. Physics-Driven Rendering LOD
- Per-body "stress score" from contact force, velocity, constraint error
- Rendering queries `getStressScores()` for automatic mesh LOD selection
- 30-70% rendering cost reduction in debris-heavy scenes
- **Effort:** Low — stress data already computed during solving
- **Papers:** Montazeri et al. 2019 (mechanics-aware appearance)

### 2. Predictive Contact Solving with Temporal Coherence
- Persistent contact cache with velocity-extrapolated prediction
- Classify contacts: persistent (reuse), entering (full solve), leaving (fade)
- Skip narrow phase for persistent contacts → 30-60% collision cost reduction
- Warm-started solver converges 2-5× faster
- **Effort:** Medium — extends existing manifold infrastructure
- **Papers:** Catto 2006 (warm starting), Erleben 2005 (contact persistence)

### 3. Per-Body Adaptive Time Stepping (Multi-Rate Integration)
- Each body gets its own dt based on local dynamics
- Rate clusters: fast bodies (projectiles) at dt/16, slow bodies at dt
- 3-10× speedup in mixed-activity scenes (explosions, debris)
- **Effort:** Medium — requires inter-rate contact interpolation
- **Papers:** Gear & Gupta 1983 (multi-rate ODE methods)

### 4. Physics-Based Sound Synthesis
- Modal vibration parameters from contact events → real-time audio
- Material profiles: (frequency, damping, gain) triples per material
- Impact energy → mode excitation → damped sinusoid synthesis
- **Effort:** Medium — separate audio thread, ~500 FLOPs/object/sample
- **Papers:** O'Brien et al. 2002, Jin et al. 2024 (DiffSound)

---

## Tier 2: Ship in v1.2 (high impact, higher effort)

### 5. Affine Body Dynamics (ABD)
- Replace SE(3) rigid body with 12-DOF affine transform + orthogonality potential
- Guaranteed non-penetration (IPC), stable stacking, no jitter
- 100-1000× faster than CPU IPC
- **Effort:** Medium-High — new solver core, but simplified penalty version feasible
- **Papers:** Lan et al., SIGGRAPH 2022 (arXiv:2201.10022)

### 6. GPU-Native SDF Contact Manifolds
- Replace GJK/EPA with SDF-based contact generation
- Analytic SDFs for primitives, voxel SDF for complex shapes
- Smooth, differentiable contact normals — no jittery contact switching
- Enables differentiability (Tier 3)
- **Effort:** High — new narrow phase, but primitives are trivial
- **Papers:** Beker et al. 2026 (arXiv:2604.17538), Mathew et al. 2026 (iDCOL)

### 7. Material Micro-Structure (Anisotropic Friction & Wear)
- Direction-dependent friction from surface micro-geometry
- Archard wear law: surfaces change over time
- Wood slides easier along grain; metal gets shinier where parried
- **Effort:** Medium — per-contact friction model change
- **Papers:** Archard 1953, Menezes et al. 2006

---

## Tier 3: Ship in v2.0 (transformative, highest effort)

### 8. Multigrid-Accelerated XPBD Unified Solver
- Single XPBD solver for rigid + soft + cloth + fluid
- Algebraic multigrid acceleration for stiff materials
- 3-10× fewer iterations than standard XPBD
- **Effort:** Very High — rethinks entire engine architecture
- **Papers:** Li et al. 2025 (MGPBD, arXiv:2505.13390), Macklin et al. 2016

### 9. End-to-End Differentiable Physics
- Gradients flow through entire pipeline: broadphase → narrowphase → solve → integrate
- Adjoint method for backward pass (~2-3× forward cost)
- Enables: parameter optimization, inverse problems, physics-informed learning
- Builds on SDF contacts (#6)
- **Effort:** Very High — every stage must be differentiable
- **Papers:** Yang et al. 2023 (Jade), Zhong et al. 2023, Ye et al. 2025

### 10. JGS2 GPU Solver for Deformables
- Jacobi-level parallelism with Newton-level convergence
- Precomputed correction matrices, cubature sampling at runtime
- Unlocks stiff deformable materials at interactive GPU rates
- **Effort:** High — new solver, but Jacobi-like kernel structure
- **Papers:** Lan et al., SIGGRAPH 2025 (arXiv:2506.06494)

---

## AI/ML Fork: "Manivecta AI" (separate repo)

*Pending design agent — will cover:*
- Differentiable physics via adjoint/unrolled backprop
- Python/PyTorch/JAX bindings
- GPU-batched simulation (1000s of parallel environments)
- URDF/MJCF import, actuator models, sensor simulation
- Gymnasium API, domain randomization, episode reset
- Competing with: MuJoCo, NVIDIA Warp, Isaac Gym, Brax

---

## Recommended Implementation Order

```
v1.1 (3-4 months):
  #1 Physics-Driven LOD     [2 weeks]  ← lowest effort, immediate demo value
  #2 Predictive Contacts    [4 weeks]  ← perf win + stability
  #3 Adaptive Time Stepping [4 weeks]  ← massive perf in debris scenes
  #4 Physics-Based Sound    [3 weeks]  ← unique differentiator

v1.2 (4-6 months):
  #5 Affine Body Dynamics   [6 weeks]  ← fundamentally better rigid body
  #6 SDF Contact Manifolds  [6 weeks]  ← enables differentiability
  #7 Material Micro-Structure [3 weeks] ← unique gameplay feel

v2.0 (6-12 months):
  #8 Multigrid XPBD         [12 weeks] ← unified solver
  #9 Differentiable Physics  [8 weeks]  ← builds on #6
  #10 JGS2 GPU Solver       [8 weeks]  ← GPU deformables

Manivecta AI (parallel track):
  Phase 1: Python bindings + batched sim
  Phase 2: Differentiable solver
  Phase 3: Robotics features (URDF, actuators, sensors)
  Phase 4: RL integration (Gymnasium, domain randomization)
```

---

## What Makes Manivecta Special (Positioning)

> "The only physics engine that is simultaneously GPU-native, differentiable,
> adaptive, and perceptually rich — with physics-driven LOD, physics-based
> sound, and material-level simulation that no other engine offers."

No competitor offers even 2 of these 10 features. Manivecta can own all 10.
