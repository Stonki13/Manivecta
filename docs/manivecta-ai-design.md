# Manivecta AI — Design Document

**Differentiable Physics Engine for AI/ML**
Fork of Manivecta 1.0.0 (C++17 rigid body engine with CUDA/Vulkan backends)

---

## Table of Contents

1. [Differentiable Physics](#1-differentiable-physics)
2. [Python Bindings](#2-python-bindings)
3. [GPU-Batched Simulation](#3-gpu-batched-simulation)
4. [Robotics Features](#4-robotics-features)
5. [RL Integration](#5-rl-integration)
6. [What to Keep/Remove from Manivecta](#6-what-to-keepremove-from-Manivecta)
7. [Architecture](#7-architecture)
8. [Phased Roadmap](#8-phased-roadmap)

---

## 1. Differentiable Physics

### 1.1 Strategy: Hybrid Unrolled + Implicit

Manivecta AI uses **unrolled backpropagation** as the primary gradient path (matching MJX and Brax), with an **implicit differentiation** option for long-horizon problems where unrolling is memory-prohibitive.

**Why unrolled first:** Manivecta's solver is iterative (sequential impulses with Baumgarte correction, 4–16 velocity iterations). Unrolling through these iterations via autodiff gives exact discrete gradients and is straightforward to implement with a tape-based approach. MJX validates this approach at scale — their Newton/CG solver is differentiated by tracing through all iterations with no custom VJPs.

**Why implicit as an option:** For trajectories >1000 steps, unrolled backprop requires O(T × state_size) memory for intermediate states. The adjoint method needs only O(state_size) by solving the KKT conditions at the fixed point. This matters for system identification and trajectory optimization over long horizons.

### 1.2 What Changes in the Solver

**Current Manivecta solver** (`solver.cpp`, `backend_cuda.cu`):
- Sequential impulse solver with warm starting
- Two-axis Coulomb friction or ConeBlockSolver
- Baumgarte positional correction
- Fixed or adaptive iteration count
- Graph-colored parallel solve on CUDA

**Changes for differentiability:**

```
┌─────────────────────────────────────────────────────────────┐
│                    DIFFERENTIABLE SOLVER                     │
├─────────────────────────────────────────────────────────────┤
│                                                             │
│  Forward pass (unchanged math, instrumented):               │
│    1. Integrate velocities (gravity + forces)               │
│    2. Find contacts (GJK/EPA → manifold)                    │
│    3. Build constraint Jacobian J, effective mass W         │
│    4. Iterate: sequential impulse + Baumgarte               │
│    5. Integrate transforms                                  │
│    → Record all intermediates on Tape                       │
│                                                             │
│  Backward pass (new):                                       │
│    1. Replay forward to restore intermediates               │
│    2. Reverse through transform integration                 │
│    3. Reverse through solver iterations (unrolled)          │
│    4. Reverse through contact Jacobian assembly             │
│    5. Reverse through collision detection (GJK/EPA)         │
│    6. Reverse through velocity integration                  │
│    → Accumulate ∂L/∂params for all differentiable inputs    │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

**Key solver changes:**

| Component | Current | Differentiable |
|-----------|---------|----------------|
| Contact activation | Boolean (gap < 0) | Hard mask with straight-through gradient (MJX approach): `active = gap < margin`, gradient flows through Jacobian but not through the activation decision |
| Friction | Two-axis Coulomb / ConeBlock | Pyramidal friction cone approximation (2×(dim-1) linear rows per contact), differentiable through linear constraint operations |
| Baumgarte correction | `bias = β/dt × C` | Unchanged — linear in constraint violation, trivially differentiable |
| Warm starting | Copy previous impulses | Detach from gradient graph at step boundary (prevents backprop through time across step calls unless explicitly requested) |
| Iteration count | Fixed/Adaptive | Fixed for differentiable mode (adaptive changes control flow, breaks unrolling) |
| Restitution | Velocity threshold | Smooth restitution: `e_eff = e × sigmoid(vn / v_threshold)` to avoid discontinuity at the bounce threshold |

**Contact Jacobian assembly (new differentiable path):**

```cpp
// Pseudocode: differentiable contact constraint assembly
// For each active contact c between bodies a, b:
struct DiffContactConstraint {
    Vec3 jacobian_linear_a;   // = normal
    Vec3 jacobian_angular_a;  // = cross(r_a, normal)
    Vec3 jacobian_linear_b;   // = -normal
    Vec3 jacobian_angular_b;  // = -cross(r_b, normal)
    float effective_mass;     // = 1 / (J M^{-1} J^T)
    float bias;               // Baumgarte + restitution
    float gap;                // signed distance (differentiable w.r.t. positions)
    bool active;              // gap < margin (NOT differentiable — hard mask)
};

// Effective mass is differentiable w.r.t. invMass, invInertia, orientation:
// W = J_a * invMass_a * J_a^T + J_a * invInertiaWorld_a * J_a^T
//   + J_b * invMass_b * J_b^T + J_b * invInertiaWorld_b * J_b^T
// All terms are smooth functions of body state.
```

### 1.3 What Changes in Collision Detection

**GJK/EPA differentiation:**

The GJK algorithm finds the closest points between two convex shapes. EPA expands the simplex to find penetration depth. Both are iterative with variable termination — problematic for autodiff.

**Approach (following MJX/Warp precedent):**

1. **GJK forward pass**: Run standard GJK, record the final simplex and support points.
2. **GJK backward pass**: The closest-point result is a function of the final simplex vertices, which are themselves support points of the shapes. The gradient of the closest point w.r.t. shape parameters (position, orientation, dimensions) flows through the support function:
   - `support(direction) = argmax_v dot(v, direction)` — the argmax is non-differentiable, but the *value* `dot(support, direction)` is differentiable w.r.t. the shape transform.
   - Use the **envelope theorem**: at the optimal support point, `∂support/∂transform` equals the derivative of the dot product evaluated at the winning vertex.
3. **EPA**: Penetration depth from EPA is the distance from the origin to the closest face of the expanded polytope. This is differentiable w.r.t. the face vertices (which are support points). The face selection (argmin over faces) is non-differentiable — use straight-through: gradient flows through the selected face's distance function, not through the face selection.

**Practical simplification for Phase 1:** Use **penalty-based contact forces** (spring-damper) for the differentiable path. This avoids GJK/EPA differentiation entirely:

```cpp
// Penalty contact force (trivially differentiable):
// F_normal = -k * softplus(-gap / alpha) * normal
// F_friction = -mu * F_normal_magnitude * tanh(v_tangent / epsilon)
// where alpha controls contact smoothness, epsilon controls friction smoothness
```

The constraint-based differentiable solver (unrolled through GJK/EPA) is Phase 3.

### 1.4 What Changes in Integration

**Current** (`Body::advanceTransform`, `Body::advanceOrientation`):
- Semi-implicit Euler: velocity updated first, then position
- Quaternion integration: `q' = normalize(q + 0.5 * dt * omega * q)`
- Gyroscopic implicit midpoint for anisotropic inertia (3 fixed-point iterations)

**Differentiable integration:**

All integration operations are already smooth functions of state — no changes needed for the math. The changes are structural:

```cpp
// Current: in-place mutation
void Body::advanceTransform(float dt) {
    position += velocity * dt;
    advanceOrientation(dt);
}

// Differentiable: pure function returning new state
MANIVECTA_HD BodyState integrateTransform(const BodyState& s, float dt) {
    BodyState next;
    next.position = s.position + s.velocity * dt;
    next.orientation = normalize(s.orientation + 0.5f * dt * quatMul(s.angularVelocity, s.orientation));
    next.velocity = s.velocity;      // unchanged in transform integration
    next.angularVelocity = s.angularVelocity;
    return next;
}
// Gradient: ∂next/∂s is a 12×12 Jacobian, trivially computed by autodiff
```

The gyroscopic implicit midpoint (3 iterations) is unrolled — 3 iterations is cheap and the fixed count makes unrolling exact.

### 1.5 How MJX and Warp Handle This

**MJX (JAX, unrolled):**
- Pure JAX reimplementation of MuJoCo
- Contact activation: hard boolean mask, zero derivative at switching
- Solver: Newton/CG with Cholesky factorization, differentiated through `jax.lax.while_loop`
- Line search: scan-based, explicitly "reverse-mode autodiff ok"
- No custom VJPs anywhere — all standard JAX autodiff
- Friction: pyramidal (linear rows) or elliptic (second-order cone with zone-specific Hessians)

**Warp (CUDA, tape-based adjoint):**
- Python `@wp.kernel` → JIT-compiled CUDA
- `wp.Tape()` records forward launches, `tape.backward(loss)` runs adjoint kernels
- Auto-generates adjoint CUDA code for every kernel via AST transformation
- Forward replay reproduces intermediates needed by adjoint
- Custom gradients via `@wp.func_grad(forward_fn)` with `wp.adjoint[input] += ...`
- Limitation: dynamic loops don't replay correctly in backward

**Manivecta AI approach:** Tape-based like Warp (natural fit for CUDA), but with the constraint-based solver structure of MJX. The `MANIVECTA_HD` code-sharing model means the same C++ runs on CPU and CUDA — we instrument it once and get gradients on both.

### 1.6 Gradient API Sketch

```cpp
// C++ gradient API
namespace manivecta::ai {

struct GradientConfig {
    enum class Mode { Unrolled, Implicit, Penalty };
    Mode mode = Mode::Unrolled;
    int maxUnrollSteps = 1000;       // max steps to unroll
    float contactSmoothness = 0.01f; // alpha for softplus contact
    float frictionSmoothness = 0.001f; // epsilon for tanh friction
    bool differentiateCollisions = false; // Phase 3: GJK/EPA gradients
};

struct DifferentiableWorld : public World {
    // Run forward step, recording intermediates
    void diffStep(float dt);

    // Backpropagate scalar loss through recorded trajectory
    // Returns gradients w.r.t. initial state and parameters
    struct Gradients {
        std::vector<Vec3> dPosition;      // ∂L/∂position per body
        std::vector<Vec3> dVelocity;      // ∂L/∂velocity per body
        std::vector<Quat> dOrientation;   // ∂L/∂orientation per body
        std::vector<Vec3> dAngularVel;    // ∂L/∂angularVelocity per body
        std::vector<float> dInvMass;      // ∂L/∂invMass per body
        std::vector<Vec3> dInvInertia;    // ∂L/∂invInertia per body
        std::vector<float> dFriction;     // ∂L/∂friction per body
        std::vector<float> dRestitution;  // ∂L/∂restitution per body
        Vec3 dGravity;                    // ∂L/∂gravity
    };

    Gradients backward(float dLoss);      // seed with scalar loss gradient
    void resetTape();                     // clear recorded trajectory
};

} // namespace manivecta::ai
```

---

## 2. Python Bindings

### 2.1 Binding Technology: nanobind

**Choice: nanobind** over pybind11.

Rationale:
- 5× smaller binaries, 3× faster compile times than pybind11
- Native support for `__cuda_array_interface__` and `__dlpack__` — zero-copy tensor exchange with PyTorch/JAX
- Better C++17 support (Manivecta is C++17)
- Active development, used by Mitsuba 3 and other performance-critical projects
- pybind11 compatibility layer available if needed

### 2.2 Tensor-Based State

The core abstraction: **all simulation state is exposed as contiguous GPU/CPU tensors** with a batch dimension for parallel environments.

```
State layout (N environments, B bodies per environment):

positions:      float32 [N, B, 3]     — world-space center of mass
orientations:   float32 [N, B, 4]     — quaternion (x, y, z, w)
velocities:     float32 [N, B, 3]     — linear velocity
angular_vel:    float32 [N, B, 3]     — angular velocity
forces:         float32 [N, B, 3]     — accumulated force
torques:        float32 [N, B, 3]     — accumulated torque
inv_mass:       float32 [N, B]        — inverse mass
inv_inertia:    float32 [N, B, 3]     — diagonal inverse principal moments
contact_points: float32 [N, C, 3]     — contact positions (padded)
contact_normals:float32 [N, C, 3]     — contact normals
contact_forces: float32 [N, C, 3]     — contact impulse / dt
joint_angles:   float32 [N, J]        — joint positions
joint_vel:      float32 [N, J]        — joint velocities
joint_torques:  float32 [N, J]        — actuator torques
```

### 2.3 Python API Surface

```python
import MANIVECTA_ai as vx

# ─── World creation ───
world = vx.World(backend="cuda", num_envs=4096)
world.gravity = torch.tensor([0.0, -9.81, 0.0])
world.dt = 1.0 / 60.0
world.substeps = 4

# ─── Scene construction (per-environment template) ───
# Bodies are added once; they're replicated across all envs
ground = world.add_static_plane(normal=[0, 1, 0], offset=0.0)
box = world.add_box(position=[0, 1, 0], half_extents=[0.5, 0.5, 0.5], mass=1.0)
sphere = world.add_sphere(position=[0, 3, 0], radius=0.3, mass=0.5)

# Joints
hinge = world.add_hinge_joint(body_a=box, body_b=ground,
                               anchor=[0, 0.5, 0], axis=[0, 0, 1])

# ─── State access (zero-copy GPU tensors) ───
# Returns torch.Tensor on CUDA, shape [num_envs, num_bodies, 3]
pos = world.body_positions          # [4096, 3, 3]
vel = world.body_velocities         # [4096, 3, 3]
quat = world.body_orientations      # [4096, 3, 4]

# ─── State mutation (in-place on GPU) ───
world.body_positions[:, 1, :] = torch.tensor([0, 2.0, 0])  # reset box height
world.body_velocities[:, 2, :] = torch.randn(4096, 3) * 0.1  # randomize sphere

# ─── Actions (actuator targets) ───
world.set_joint_targets(hinge, target_angles=torch.randn(4096, 1) * 0.5)
# or
world.apply_force(box, force=torch.randn(4096, 3))  # per-env force

# ─── Stepping ───
world.step()  # advances all 4096 envs by dt

# ─── Contacts ───
contacts = world.contacts  # vx.ContactBuffer
contacts.points   # [4096, max_contacts, 3]
contacts.normals  # [4096, max_contacts, 3]
contacts.forces   # [4096, max_contacts, 3]
contacts.active   # [4096, max_contacts] bool mask

# ─── Episode reset (no reallocation) ───
done_envs = torch.where(dones)[0]  # indices of finished episodes
world.reset_envs(done_envs)        # selective reset, no realloc
# or manual:
world.body_positions[done_envs] = world.default_positions
world.body_velocities[done_envs] = 0.0

# ─── Differentiable mode ───
world.enable_gradients()
with vx.GradientTape() as tape:
    for t in range(horizon):
        world.apply_force(box, actions[t])
        world.step()
    loss = (world.body_positions[:, box, :] - target).pow(2).sum()
grads = tape.gradient(loss, [actions, world.gravity])
# grads[0]: [horizon, 4096, 3] — ∂loss/∂action per timestep per env
# grads[1]: [3] — ∂loss/∂gravity
```

### 2.4 JAX Integration

```python
import MANIVECTA_ai as vx
import jax
import jax.numpy as jnp

# JAX-compatible state (DLPack zero-copy)
world = vx.World(backend="cuda", num_envs=4096, framework="jax")

@jax.jit
def policy(obs):
    return jnp.tanh(obs @ W + b)  # simple linear policy

@jax.jit
def step_fn(carry, _):
    state, world_handle = carry
    obs = world_handle.get_observations()
    actions = policy(obs)
    world_handle.set_actions(actions)
    world_handle.step()
    new_state = world_handle.get_state()
    reward = compute_reward(new_state)
    return (new_state, world_handle), reward

# Scan over horizon (JAX autodiff compatible)
final_carry, rewards = jax.lax.scan(step_fn, (init_state, world), None, length=100)
total_reward = rewards.sum()

# Gradient through the entire trajectory
grad_fn = jax.grad(lambda params: total_reward_with_params(params))
grads = grad_fn(policy_params)
```

### 2.5 Training Loop Example (PyTorch + PPO)

```python
import torch
import MANIVECTA_ai as vx

# ─── Setup ───
NUM_ENVS = 4096
HORIZON = 100
OBS_DIM = 48
ACT_DIM = 12

world = vx.World(backend="cuda", num_envs=NUM_ENVS)
world.load_urdf("franka_panda.urdf", position=[0, 0, 0])
world.set_actuator_mode("position")  # position-controlled joints

# Domain randomization
world.randomize(
    body_mass=vx.Uniform(0.8, 1.2),        # ±20% mass
    friction=vx.Uniform(0.5, 1.5),          # friction range
    gravity=vx.Gaussian(mean=-9.81, std=0.5),
    motor_strength=vx.Uniform(0.9, 1.1),
)

# Policy network (on GPU)
policy = torch.nn.Sequential(
    torch.nn.Linear(OBS_DIM, 256),
    torch.nn.ELU(),
    torch.nn.Linear(256, 256),
    torch.nn.ELU(),
    torch.nn.Linear(256, ACT_DIM),
).cuda()

optimizer = torch.optim.Adam(policy.parameters(), lr=3e-4)

# ─── Training loop (entirely on GPU) ───
for epoch in range(1000):
    obs_buf = torch.zeros(HORIZON, NUM_ENVS, OBS_DIM, device="cuda")
    act_buf = torch.zeros(HORIZON, NUM_ENVS, ACT_DIM, device="cuda")
    rew_buf = torch.zeros(HORIZON, NUM_ENVS, device="cuda")
    done_buf = torch.zeros(HORIZON, NUM_ENVS, dtype=torch.bool, device="cuda")

    obs = world.get_observations()  # [NUM_ENVS, OBS_DIM]

    for t in range(HORIZON):
        with torch.no_grad():
            action = policy(obs) + torch.randn_like(obs[:, :ACT_DIM]) * 0.1
            action = action.clamp(-1, 1)

        world.set_joint_targets(action)
        world.step()

        obs_buf[t] = obs
        act_buf[t] = action
        rew_buf[t] = compute_reward(world)
        done_buf[t] = compute_done(world)

        # Reset finished environments (no realloc)
        done_ids = torch.where(done_buf[t])[0]
        if len(done_ids) > 0:
            world.reset_envs(done_ids)

        obs = world.get_observations()

    # PPO update (standard, all tensors on GPU)
    advantages = compute_gae(rew_buf, done_buf)
    ppo_update(policy, optimizer, obs_buf, act_buf, advantages)
```

### 2.6 Binding Module Structure

```
MANIVECTA_ai/
├── __init__.py          # import MANIVECTA_ai as vx
├── _core.pyd            # nanobind C++ extension
│   ├── World bindings
│   ├── Body/Joint handle bindings
│   ├── Tensor state accessors (__cuda_array_interface__)
│   ├── GradientTape
│   └── URDF/MJCF loaders
├── gym.py               # Gymnasium wrapper
├── torch_utils.py       # PyTorch-specific helpers
├── jax_utils.py         # JAX-specific helpers (DLPack)
└── randomize.py         # Domain randomization configs
```

---

## 3. GPU-Batched Simulation

### 3.1 Data Layout Changes

**Current Manivecta layout (single world):**
```
bodies_:    std::vector<Body>     — AoS, one Body per body
contacts_:  std::vector<Contact>  — AoS, variable count per step
joints_:    std::vector<Joint>    — AoS, fixed count
```

**Manivecta AI layout (N environments, B bodies, J joints, C max contacts):**

```
┌──────────────────────────────────────────────────────────────────┐
│                    GPU MEMORY LAYOUT                             │
│                                                                  │
│  Body state: Structure of Arrays (SoA), env-major                │
│  ┌─────────────────────────────────────────────────────────┐     │
│  │ positions:      float3 [N × B × 3]   (contiguous)      │     │
│  │ orientations:   float4 [N × B × 4]   (quaternion)      │     │
│  │ velocities:     float3 [N × B × 3]                     │     │
│  │ angular_vel:    float3 [N × B × 3]                     │     │
│  │ forces:         float3 [N × B × 3]                     │     │
│  │ torques:        float3 [N × B × 3]                     │     │
│  │ inv_mass:       float  [N × B]                         │     │
│  │ inv_inertia:    float3 [N × B × 3]                     │     │
│  │ inertia_orient: float4 [N × B × 4]                     │     │
│  └─────────────────────────────────────────────────────────┘     │
│                                                                  │
│  Static body properties (shared across envs, read-only):         │
│  ┌─────────────────────────────────────────────────────────┐     │
│  │ shape_type:     uint8  [B]                              │     │
│  │ radius:         float  [B]                              │     │
│  │ half_extents:   float3 [B]                              │     │
│  │ capsule_hh:     float  [B]                              │     │
│  │ friction:       float  [B]                              │     │
│  │ restitution:    float  [B]                              │     │
│  │ collision_bits: uint32 [B]                              │     │
│  └─────────────────────────────────────────────────────────┘     │
│                                                                  │
│  Contacts (pre-allocated, padded):                               │
│  ┌─────────────────────────────────────────────────────────┐     │
│  │ contact_a:      uint32 [N × C]     (body index)        │     │
│  │ contact_b:      uint32 [N × C]     (body index)        │     │
│  │ contact_point:  float3 [N × C × 3]                    │     │
│  │ contact_normal: float3 [N × C × 3]                    │     │
│  │ contact_gap:    float  [N × C]                        │     │
│  │ contact_impulse:float  [N × C]                        │     │
│  │ contact_active: uint8  [N × C]                        │     │
│  │ contact_count:  uint32 [N]          (per-env count)    │     │
│  └─────────────────────────────────────────────────────────┘     │
│                                                                  │
│  Joints (fixed topology, shared structure):                      │
│  ┌─────────────────────────────────────────────────────────┐     │
│  │ joint_type:     uint8  [J]                              │     │
│  │ joint_body_a:   uint32 [J]                              │     │
│  │ joint_body_b:   uint32 [J]                              │     │
│  │ local_anchor_a: float3 [J]                              │     │
│  │ local_anchor_b: float3 [J]                              │     │
│  │ local_axis_a:   float3 [J]                              │     │
│  │ motor_target:   float  [N × J]     (per-env target)    │     │
│  │ motor_impulse:  float  [N × J]     (per-env state)     │     │
│  └─────────────────────────────────────────────────────────┘     │
│                                                                  │
└──────────────────────────────────────────────────────────────────┘
```

**Why SoA instead of AoS:** CUDA warps process 32 threads in lockstep. With AoS (`Body` is 64-byte aligned, ~300 bytes), one warp touching 32 bodies reads 32 × 300 = 9.6 KB — far exceeding the 128-byte cache line. With SoA, a kernel reading `positions[env][body].x` across 32 environments reads 32 × 4 = 128 bytes — one cache line, perfect coalescing.

### 3.2 Kernel Design for Batched Simulation

```
┌─────────────────────────────────────────────────────────────┐
│              BATCHED SIMULATION PIPELINE                     │
│                                                             │
│  One CUDA stream, N environments, launched per substep:     │
│                                                             │
│  1. integrateVelocitiesKernel                               │
│     Grid: (N × B) threads                                   │
│     Each thread: one body in one environment                │
│     v += dt * (gravity * gravityScale + F * invMass)        │
│     v *= exp(-damping * dt)                                 │
│                                                             │
│  2. broadPhaseKernel                                        │
│     Grid: (N × B) threads                                   │
│     Each thread: compute swept AABB for one body            │
│     → Write to sorted AABB array                           │
│     → Radix sort on Morton codes (CUB library)             │
│     → Scan for overlapping pairs                           │
│     → Write candidate pairs to pair buffer                 │
│                                                             │
│  3. narrowPhaseKernel                                       │
│     Grid: (N × numPairs) threads                            │
│     Each thread: GJK/EPA for one pair in one env           │
│     → Write contacts to contact buffer (atomic append)     │
│                                                             │
│  4. buildConstraintsKernel                                  │
│     Grid: (N × C) threads                                   │
│     Each thread: build Jacobian + effective mass for one    │
│     contact                                                 │
│                                                             │
│  5. solveVelocitiesKernel (iterated)                        │
│     Grid: (N × C) threads, graph-colored                    │
│     Each thread: sequential impulse for one contact         │
│     Color ordering ensures no two adjacent contacts share   │
│     a body → conflict-free parallel solve                   │
│     Repeat for velocityIterations (4-16)                    │
│                                                             │
│  6. solveJointsKernel (iterated)                            │
│     Grid: (N × J) threads                                   │
│     Each thread: one joint constraint in one env            │
│     Repeat for velocityIterations                           │
│                                                             │
│  7. integrateTransformsKernel                               │
│     Grid: (N × B) threads                                   │
│     Each thread: advance position + orientation             │
│                                                             │
│  8. updateContactStateKernel                                │
│     Grid: (N × C) threads                                   │
│     Classify Begin/Persist/End, write events                │
│                                                             │
└─────────────────────────────────────────────────────────────┘
```

### 3.3 How Isaac Gym and Brax Do It

**Isaac Gym / Isaac Lab:**
- PhysX GPU pipeline: all N environments solved in a single GPU dispatch
- `replicate_physics=True`: PhysX instances the same scene N times, sharing collision geometry
- Tensor API: `gym.acquire_actor_root_state_tensor()` returns a flat `[N × actors × 13]` tensor
- Selective reset: `gym.set_actor_root_state_tensor_indexed()` writes only to `env_ids` indices
- No CPU↔GPU transfer in the training loop — observations, actions, rewards all stay on GPU
- Decimation: RL policy runs at lower frequency than physics (e.g., policy at 30 Hz, physics at 120 Hz)

**Brax:**
- Pure JAX: `jax.vmap` over `State` pytree vectorizes the entire pipeline
- No explicit CUDA kernels — XLA compiles the vmapped function to GPU
- `Base.index_set(idx, other)` for per-environment state updates (reset)
- `Base.select(other, cond)` for conditional blending (done masking)
- Advantage: automatic differentiation through the entire pipeline via JAX
- Disadvantage: XLA compilation overhead, less control over memory layout

**Manivecta AI approach:** Explicit CUDA kernels (like Isaac Gym) for maximum throughput, with the `MANIVECTA_HD` code-sharing model ensuring the same narrow-phase/solver code runs on CPU (for debugging) and GPU (for training). The SoA layout is designed for warp-coalesced access patterns.

### 3.4 Environment Management

```cpp
// C++ batched world API
namespace manivecta::ai {

struct BatchConfig {
    uint32_t numEnvironments = 4096;
    uint32_t maxContactsPerEnv = 256;
    uint32_t maxBodiesPerEnv = 64;
    uint32_t maxJointsPerEnv = 32;
    bool replicatePhysics = true;  // share collision geometry across envs
};

class BatchedWorld {
public:
    explicit BatchedWorld(const BatchConfig& config, BackendType backend = BackendType::Cuda);

    // Scene template (defined once, replicated N times)
    BodyId addSphere(Vec3 position, float radius, float mass);
    BodyId addBox(Vec3 position, Vec3 halfExtents, float mass);
    JointId addHingeJoint(BodyId a, BodyId b, Vec3 anchor, Vec3 axis);
    // ... all Manivecta body/joint creation methods ...

    // Batched state access (raw GPU pointers for zero-copy tensor wrapping)
    float* bodyPositions();       // [N × B × 3]
    float* bodyOrientations();    // [N × B × 4]
    float* bodyVelocities();      // [N × B × 3]
    float* bodyAngularVel();      // [N × B × 3]
    float* contactPoints();       // [N × C × 3]
    float* contactForces();       // [N × C × 3]
    uint8_t* contactActive();     // [N × C]
    uint32_t* contactCounts();    // [N]

    // Batched operations
    void step(float dt);                          // advance all N envs
    void resetEnvironments(const uint32_t* envIds, uint32_t count);  // selective reset
    void setJointTargets(uint32_t jointSlot, const float* targets);  // [N] targets
    void applyForce(uint32_t bodySlot, const float* forces);         // [N × 3]

    // Domain randomization (applied at reset)
    void setMassRandomization(float low, float high);
    void setFrictionRandomization(float low, float high);
    void setGravityRandomization(float mean, float std);

private:
    BatchConfig config_;
    // SoA GPU buffers (pre-allocated, never reallocated)
    void* d_bodyState_;      // positions, orientations, velocities, etc.
    void* d_contactState_;   // contacts, padded to maxContactsPerEnv
    void* d_jointState_;     // joint targets, impulses
    void* d_staticProps_;    // shared shape/material properties (read-only)
};

} // namespace manivecta::ai
```

---

## 4. Robotics Features

### 4.1 URDF/MJCF Import

```cpp
// C++ import API
namespace manivecta::ai {

struct UrdfOptions {
    bool mergeFixedJoints = true;     // collapse fixed-joint chains into single bodies
    bool convexDecomposition = true;  // V-HACD for non-convex meshes
    float convexHullSimplification = 0.01f;
    Vec3 scale{1, 1, 1};             // global scale factor
    bool useMjcfLimits = true;        // prefer MJCF joint limits over URDF
};

struct MjcfOptions {
    bool useMjcfContacts = true;      // use MJCF contact definitions
    bool useMjcfActuators = true;     // use MJCF actuator definitions
    float defaultContactStiffness = 1e4f;
};

// Import into a BatchedWorld template
BodyId importUrdf(BatchedWorld& world, const std::string& path,
                  Vec3 position = {}, Quat orientation = {},
                  const UrdfOptions& options = {});

BodyId importMjcf(BatchedWorld& world, const std::string& path,
                  Vec3 position = {}, Quat orientation = {},
                  const MjcfOptions& options = {});

// Import result: a kinematic tree of bodies + joints
struct RobotModel {
    std::vector<BodyId> links;
    std::vector<JointId> joints;
    std::vector<std::string> linkNames;
    std::vector<std::string> jointNames;
    std::vector<JointType> jointTypes;
    BodyId rootLink;
    uint32_t dofCount;  // total degrees of freedom
};

} // namespace manivecta::ai
```

**URDF parsing pipeline:**
1. Parse XML → link tree with inertial, visual, collision elements
2. Merge fixed joints (reduce body count)
3. Convex-decompose non-convex collision meshes (V-HACD)
4. Map URDF joint types → Manivecta joint types:
   - `revolute` → `JointType::Hinge` (with limits)
   - `continuous` → `JointType::Hinge` (no limits)
   - `prismatic` → `JointType::Prismatic`
   - `fixed` → merge or `JointType::Fixed`
   - `floating` → `JointType::SixDof` (all axes free)
   - `planar` → `JointType::Prismatic` (2-axis)
5. Compute mass properties from inertial elements
6. Build Manivecta bodies + joints in the BatchedWorld template

### 4.2 Actuator Models

```cpp
namespace manivecta::ai {

enum class ActuatorMode : uint8_t {
    Torque,     // direct torque/force input
    Position,   // PD controller targeting position
    Velocity,   // PD controller targeting velocity
    Muscle,     // Hill-type muscle model (MJCF compatible)
};

struct ActuatorConfig {
    ActuatorMode mode = ActuatorMode::Torque;

    // Position/velocity PD gains
    float kp = 100.0f;           // proportional gain
    float kd = 10.0f;            // derivative gain

    // Torque limits
    float maxTorque = 100.0f;    // N·m (revolute) or N (prismatic)
    float maxVelocity = 10.0f;   // rad/s or m/s

    // Gear ratio (motor → joint)
    float gearRatio = 1.0f;

    // Motor model (optional)
    float motorInertia = 0.0f;   // reflected motor inertia
    float motorDamping = 0.0f;   // motor viscous damping
    float motorFriction = 0.0f;  // motor Coulomb friction

    // Muscle model (MJCF)
    float muscleTimeConst = 0.01f;  // activation time constant
    float muscleForceRange = 1.0f;  // max isometric force
    float muscleLengthRange = 1.0f; // optimal fiber length
};

// Per-environment actuator commands (batched)
// torque mode:    targets[N] = desired torque
// position mode:  targets[N] = desired joint angle
// velocity mode:  targets[N] = desired joint velocity
void setActuatorTargets(BatchedWorld& world, uint32_t jointSlot,
                        ActuatorMode mode, const float* targets);

// Read actuator state
// Returns [N × 3]: (position, velocity, torque) per environment
void getActuatorState(const BatchedWorld& world, uint32_t jointSlot,
                      float* out);  // [N × 3]

} // namespace manivecta::ai
```

**Actuator force computation (runs inside solver kernel):**

```cpp
// Pseudocode: actuator force for one joint in one environment
MANIVECTA_HD float computeActuatorForce(const ActuatorConfig& cfg,
                                     float target, float q, float qd) {
    float force;
    switch (cfg.mode) {
    case ActuatorMode::Torque:
        force = target * cfg.gearRatio;
        break;
    case ActuatorMode::Position:
        force = cfg.kp * (target - q) - cfg.kd * qd;
        break;
    case ActuatorMode::Velocity:
        force = cfg.kd * (target - qd);
        break;
    }
    return vclamp(force, -cfg.maxTorque, cfg.maxTorque);
}
```

### 4.3 Soft Contacts

Manivecta already has XPBD soft bodies (`softbody.h`). For robotics, we need **soft contact** (compliant contact model), not soft bodies.

```cpp
namespace manivecta::ai {

struct SoftContactConfig {
    // Kelvin-Voigt contact model:
    // F_n = k * penetration + c * penetration_velocity
    float stiffness = 1e4f;       // N/m — contact stiffness
    float damping = 1e2f;         // N·s/m — contact damping
    float frictionStiffness = 1e3f; // tangential stiffness

    // Smooth contact activation (for differentiability)
    float activationMargin = 0.01f;  // distance at which contact begins
    float smoothness = 0.001f;       // softplus smoothness parameter

    // Hunt-Crossley damping (optional, more physical):
    // F_n = k * x^n + c * x^n * x_dot  (n = 1.5 for Hertzian)
    bool useHuntCrossley = false;
    float hertzExponent = 1.5f;
};

} // namespace manivecta::ai
```

### 4.4 Sensor Simulation

```cpp
namespace manivecta::ai {

// IMU sensor: reports acceleration + angular velocity at a body frame
struct ImuSensor {
    BodyId body;
    Vec3 localPosition;    // offset from body CoM
    Quat localOrientation; // sensor frame rotation

    // Output (per environment):
    // linear_acceleration[3] — includes gravity
    // angular_velocity[3]
    // orientation[4] — world-to-sensor quaternion
};

// Force/torque sensor: reports wrench at a joint or contact frame
struct ForceTorqueSensor {
    enum class Frame { Joint, Body, World };
    BodyId body;
    JointId joint;         // optional: measure at joint frame
    Frame frame = Frame::Joint;

    // Output (per environment):
    // force[3] — N
    // torque[3] — N·m
};

// Batched sensor readout
// imu_accel:    [N × num_imus × 3]
// imu_gyro:     [N × num_imus × 3]
// ft_force:     [N × num_fts × 3]
// ft_torque:    [N × num_fts × 3]
void readSensors(const BatchedWorld& world,
                 float* imuAccel, float* imuGyro,
                 float* ftForce, float* ftTorque);

} // namespace manivecta::ai
```

**IMU computation (runs as a post-step kernel):**

```cpp
// Pseudocode: IMU reading for one sensor in one environment
MANIVECTA_HD void computeImu(const Body& body, const ImuSensor& sensor,
                          Vec3 gravity, Vec3& accelOut, Vec3& gyroOut) {
    // Angular velocity in sensor frame
    Vec3 omegaWorld = body.angularVelocity;
    Quat sensorWorld = mul(body.orientation, sensor.localOrientation);
    gyroOut = rotateInv(sensorWorld, omegaWorld);

    // Linear acceleration at sensor position (CoM + offset)
    Vec3 r = rotate(body.orientation, sensor.localPosition);
    Vec3 alpha = body.invInertiaMul(body.torque - cross(omegaWorld, body.inertiaMul(omegaWorld)));
    Vec3 accelWorld = body.force * body.invMass  // CoM acceleration
                    + cross(alpha, r)             // tangential
                    + cross(omegaWorld, cross(omegaWorld, r));  // centripetal
    // Add gravity (IMU measures specific force = acceleration - gravity)
    accelOut = rotateInv(sensorWorld, accelWorld - gravity);
}
```

---

## 5. RL Integration

### 5.1 Gymnasium API

```python
import MANIVECTA_ai as vx
import gymnasium as gym
from gymnasium import spaces
import numpy as np

class ManivectaEnv(gym.Env):
    """Gymnasium wrapper for Manivecta AI batched environments."""

    metadata = {"render_modes": ["human", "rgb_array"]}

    def __init__(self, num_envs=4096, render_mode=None):
        super().__init__()
        self.num_envs = num_envs
        self.world = vx.World(backend="cuda", num_envs=num_envs)

        # Build scene
        self._build_scene()

        # Gymnasium spaces
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf,
            shape=(self.obs_dim,), dtype=np.float32
        )
        self.action_space = spaces.Box(
            low=-1.0, high=1.0,
            shape=(self.act_dim,), dtype=np.float32
        )

    def step(self, action):
        """Vectorized step — all envs advance simultaneously."""
        # action: torch.Tensor [num_envs, act_dim]
        self.world.set_joint_targets(action)

        # Decimation: 4 physics steps per RL step
        for _ in range(4):
            self.world.step()

        obs = self._get_observations()       # [num_envs, obs_dim]
        reward = self._get_rewards()         # [num_envs]
        terminated = self._get_terminated()  # [num_envs] bool
        truncated = self._get_truncated()    # [num_envs] bool
        info = self._get_info()              # dict of [num_envs, ...] tensors

        # Auto-reset terminated/truncated environments
        done = terminated | truncated
        done_ids = torch.where(done)[0]
        if len(done_ids) > 0:
            self._reset_envs(done_ids)
            # Return final observation for done envs (Gymnasium convention)
            obs[done_ids] = self._get_final_obs(done_ids)

        return obs, reward, terminated, truncated, info

    def reset(self, seed=None, options=None):
        """Reset all environments."""
        super().reset(seed=seed)
        self.world.reset_all()
        obs = self._get_observations()
        info = self._get_info()
        return obs, info

    def _reset_envs(self, env_ids):
        """Selective reset — no reallocation."""
        self.world.reset_envs(env_ids)
        # Apply domain randomization to reset envs
        self.world.randomize_envs(env_ids)
```

### 5.2 Reward Hooks

```python
# Reward computation stays on GPU — no CPU transfer
class RewardManager:
    """Declarative reward terms, all computed as batched tensor ops."""

    def __init__(self, world: vx.World):
        self.world = world
        self.terms = []

    def add_term(self, name, weight, fn):
        """Register a reward term.

        fn: (world) -> torch.Tensor [num_envs] — per-environment reward
        """
        self.terms.append((name, weight, fn))

    def compute(self) -> torch.Tensor:
        """Sum all reward terms. Returns [num_envs]."""
        total = torch.zeros(self.world.num_envs, device="cuda")
        for name, weight, fn in self.terms:
            total += weight * fn(self.world)
        return total

# Example: humanoid locomotion rewards
rewards = RewardManager(world)
rewards.add_term("track_lin_vel", 1.0,
    lambda w: torch.exp(-torch.norm(
        w.body_velocities[:, root, :2] - command[:, :2], dim=1)))
rewards.add_term("track_ang_vel", 0.5,
    lambda w: torch.exp(-torch.norm(
        w.body_angular_velocities[:, root, 2:3] - command[:, 2:3], dim=1)))
rewards.add_term("alive", 0.5,
    lambda w: torch.ones(w.num_envs, device="cuda"))
rewards.add_term("joint_torque", -0.0001,
    lambda w: torch.norm(w.joint_torques, dim=1))
rewards.add_term("action_rate", -0.01,
    lambda w: torch.norm(w.actions - w.prev_actions, dim=1))
```

### 5.3 Domain Randomization

```cpp
// C++ domain randomization config
namespace manivecta::ai {

struct RandomizationConfig {
    // Applied at environment reset (per-env independent)
    struct Range { float low, high; };
    struct Gaussian { float mean, std; };

    // Body properties
    Range massScale = {0.8f, 1.2f};         // multiply body mass
    Range frictionScale = {0.5f, 1.5f};     // multiply friction
    Range restitutionScale = {0.0f, 1.0f};  // multiply restitution

    // Joint properties
    Range jointDampingScale = {0.5f, 2.0f};
    Range jointFrictionScale = {0.0f, 2.0f};
    Range motorStrengthScale = {0.9f, 1.1f};

    // World properties
    Gaussian gravityZ = {-9.81f, 0.5f};     // gravity z-component
    Range pushForce = {0.0f, 50.0f};        // random external push

    // Observation noise
    Gaussian positionNoise = {0.0f, 0.01f};  // meters
    Gaussian velocityNoise = {0.0f, 0.1f};   // m/s
    Gaussian imuNoise = {0.0f, 0.05f};       // m/s²

    // Latency compensation
    uint32_t maxActionDelay = 2;  // random action delay in steps
};

// Apply randomization to specific environments
void randomizeEnvironments(BatchedWorld& world,
                           const uint32_t* envIds, uint32_t count,
                           const RandomizationConfig& config,
                           uint64_t seed);

} // namespace manivecta::ai
```

### 5.4 Episode Reset Without Reallocation

The key insight from Isaac Gym: **all buffers are pre-allocated to maximum capacity**. Reset writes new values into existing GPU memory — no `cudaMalloc`, no `std::vector` resize.

```cpp
// Reset implementation (CUDA kernel)
__global__ void resetEnvironmentsKernel(
    float* __restrict__ positions,      // [N × B × 3]
    float* __restrict__ orientations,   // [N × B × 4]
    float* __restrict__ velocities,     // [N × B × 3]
    float* __restrict__ angularVel,     // [N × B × 3]
    const float* __restrict__ defaultPos,    // [B × 3]
    const float* __restrict__ defaultQuat,   // [B × 4]
    const uint32_t* __restrict__ envIds,     // [numReset]
    uint32_t numReset,
    uint32_t numBodies,
    curandState* rngStates
) {
    uint32_t tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid >= numReset * numBodies) return;

    uint32_t envIdx = envIds[tid / numBodies];
    uint32_t bodyIdx = tid % numBodies;
    uint32_t base = (envIdx * numBodies + bodyIdx);

    // Write default state + randomization
    curandState rng = rngStates[tid];
    positions[base * 3 + 0] = defaultPos[bodyIdx * 3 + 0] + curand_normal(&rng) * 0.01f;
    positions[base * 3 + 1] = defaultPos[bodyIdx * 3 + 1] + curand_normal(&rng) * 0.01f;
    positions[base * 3 + 2] = defaultPos[bodyIdx * 3 + 2] + curand_normal(&rng) * 0.01f;

    orientations[base * 4 + 0] = defaultQuat[bodyIdx * 4 + 0];
    orientations[base * 4 + 1] = defaultQuat[bodyIdx * 4 + 1];
    orientations[base * 4 + 2] = defaultQuat[bodyIdx * 4 + 2];
    orientations[base * 4 + 3] = defaultQuat[bodyIdx * 4 + 3];

    velocities[base * 3 + 0] = 0.0f;
    velocities[base * 3 + 1] = 0.0f;
    velocities[base * 3 + 2] = 0.0f;

    angularVel[base * 3 + 0] = 0.0f;
    angularVel[base * 3 + 1] = 0.0f;
    angularVel[base * 3 + 2] = 0.0f;

    rngStates[tid] = rng;
}
```

---

## 6. What to Keep/Remove from Manivecta

### 6.1 Keep (Core Value)

| Component | Files | Why Keep |
|-----------|-------|----------|
| **Rigid body core** | `body.h`, `Body` struct | Data-oriented, GPU-ready, `alignas(64)`, SoA-friendly. The `MANIVECTA_HD` annotations already support CUDA. |
| **GJK/EPA** | `src/gjk.h`, `src/narrowphase.h` | Production-quality convex collision. `MANIVECTA_HD` means it runs on GPU unchanged. |
| **Joint system** | `joint.h`, `src/joint_solver.h` | 14 joint types covering all robotics needs (hinge, prismatic, ball, 6DOF). Motor/limit support already present. |
| **CCD** | `ccd.h` | Conservative advancement for fast-moving bodies. Critical for robotic manipulation (gripper closing on thin objects). |
| **Math library** | `math.h` | `MANIVECTA_HD`, deterministic quaternion canonicalization, overflow-safe normalize. Already GPU-ready. |
| **CUDA backend** | `backend_cuda.cu` | Graph-colored parallel solver, device-resident mode, error recovery. Foundation for batched sim. |
| **Collision filtering** | `collision_filter.h` | Three-tier filtering with `MANIVECTA_HD` GPU-safe evaluation. Needed for robot self-collision exclusion. |
| **Mesh/compound shapes** | `MeshSoup`, `CompoundChild` | GPU-traversable BVH, compound bodies for robot links with multiple collision geometries. |
| **Solver options** | `solver.h` | Friction models, iteration policies, presets. ConeBlockSolver is a good foundation for differentiable friction. |
| **Serialization** | `serialization.cpp` | Snapshot/rollback for episode reset and gradient checkpointing. |
| **Memory pool** | `memory_pool.h` | Pre-allocation strategy aligns with "no realloc at reset" requirement. |

### 6.2 Remove / Don't Port

| Component | Files | Why Remove |
|-----------|-------|------------|
| **Character controller** | `character.h/cpp` | Game-specific capsule controller. RL agents learn locomotion from scratch. |
| **Vehicle system** | `vehicle.h/cpp` | Game-specific raycast vehicle with engine/gearbox/tire models. Not needed for general robotics. |
| **Ragdoll builder** | `ragdoll.h/cpp` | Game-specific bone/joint builder. URDF/MJCF import replaces this. |
| **Sleep system** | `sleep.h/cpp` | Sleeping bodies skip integration — incompatible with batched sim where all envs must advance in lockstep. Remove entirely. |
| **Debug draw** | `debug.h/cpp` | Wireframe rendering. Replace with tensor-based visualization (e.g., write to a render buffer). |
| **Soft bodies** | `softbody.h/cpp` | XPBD cloth/soft sphere. Not needed for rigid-body robotics. Can revisit for soft robotics in a future version. |
| **Game collision layers** | `CollisionLayers` namespace | `Character`, `Vehicle`, `Projectile`, `Water`, `Debris` — game-specific. Replace with generic robot-aware layers. |
| **Thread safety policies** | `thread_safety.h` (partial) | `Strict/Relaxed/Concurrent` policies for game engine integration. Batched sim is single-threaded (GPU does the work). Keep `SpinLock` and `AtomicCounter` for internal use. |
| **C API** | `MANIVECTA_c.cpp`, `stable_api.cpp` | C ABI for game engine plugins. Python bindings replace this. |

### 6.3 Replace / Modify

| Component | Current | Replacement |
|-----------|---------|-------------|
| **World** | Single-world, `std::vector<Body>` AoS | `BatchedWorld` with SoA GPU buffers, N environments |
| **Backend interface** | `Backend::integrate(vector<Body>&, ...)` | `BatchedBackend::integrate(float* positions, float* velocities, uint32_t N, uint32_t B, ...)` — raw pointers, batch dimensions |
| **Body creation** | `addSphere()` returns `BodyId` | Template-based: define scene once, replicate N times. No per-env body creation. |
| **Contact storage** | `std::vector<Contact>`, variable count | Pre-allocated `[N × maxContacts]` buffer with active mask |
| **Snapshot/rollback** | `WorldSnapshot` with full state copy | Per-env reset via indexed write (no full-state copy) |
| **Solver** | Sequential impulse, in-place mutation | Differentiable solver with tape recording; pure-function integration |
| **Event system** | `ContactEvent`, `BodyEvent`, `JointBreakEvent` | Tensor-based contact buffers. Events computed as tensor diffs between steps. |
| **Queries** | `rayCast`, `overlapSphere`, etc. | Keep for scene setup; not used in training loop. Add batched raycast for sensor sim (lidar). |

---

## 7. Architecture

### 7.1 Module Structure

```
Manivecta-ai/
├── CMakeLists.txt
├── cmake/
│   ├── version.cmake
│   ├── cuda.cmake              # CUDA toolkit detection, arch flags
│   └── nanobind.cmake          # nanobind submodule + Python detection
│
├── include/Manivecta/              # Kept from Manivecta (core engine)
│   ├── math.h                  # MANIVECTA_HD math (unchanged)
│   ├── body.h                  # Body struct (unchanged)
│   ├── joint.h                 # Joint struct (unchanged)
│   ├── ccd.h                   # CCD (unchanged)
│   ├── collision_filter.h      # Filtering (unchanged)
│   ├── solver.h                # SolverOptions (unchanged)
│   ├── backend.h               # Backend interface (extended)
│   ├── queries.h               # Scene queries (unchanged)
│   └── version.h               # Version bump to 2.0.0
│
├── include/Manivecta/ai/           # NEW: AI/ML layer
│   ├── batched_world.h         # BatchedWorld — N-env simulation
│   ├── batched_backend.h       # BatchedBackend interface
│   ├── differentiable.h        # GradientTape, GradientConfig
│   ├── actuators.h             # ActuatorConfig, ActuatorMode
│   ├── sensors.h               # ImuSensor, ForceTorqueSensor
│   ├── robot_model.h           # RobotModel, URDF/MJCF import
│   ├── randomize.h             # RandomizationConfig
│   └── contact_buffer.h        # Pre-allocated contact tensor
│
├── src/                        # Kept from Manivecta (core engine)
│   ├── solver.cpp              # CPU reference solver
│   ├── narrowphase.h           # GJK/EPA (MANIVECTA_HD)
│   ├── gjk.h                   # GJK algorithm (MANIVECTA_HD)
│   ├── joint_solver.h          # Joint solver (MANIVECTA_HD)
│   ├── manifold.cpp            # Contact manifold generation
│   ├── broadphase.h            # AABB tree
│   ├── mass_properties.h       # Inertia computation
│   └── queries.cpp             # Scene queries
│
├── src/ai/                     # NEW: AI/ML implementation
│   ├── batched_world.cpp       # BatchedWorld implementation
│   ├── batched_cuda.cu         # Batched CUDA kernels
│   ├── differentiable.cpp      # Gradient tape, backward pass
│   ├── diff_kernels.cu         # Differentiable CUDA kernels
│   ├── actuators.cu            # Actuator force kernels
│   ├── sensors.cu              # Sensor computation kernels
│   ├── urdf_parser.cpp         # URDF XML parsing
│   ├── mjcf_parser.cpp         # MJCF XML parsing
│   ├── robot_model.cpp         # Kinematic tree construction
│   └── randomize.cu            # Domain randomization kernels
│
├── python/                     # NEW: Python bindings
│   ├── CMakeLists.txt          # nanobind extension build
│   ├── bindings.cpp            # nanobind module definition
│   ├── tensor_state.cpp        # __cuda_array_interface__ / DLPack
│   ├── gradient_tape.cpp       # GradientTape bindings
│   └── urdf_bindings.cpp       # URDF/MJCF loader bindings
│
├── python/MANIVECTA_ai/            # Python package
│   ├── __init__.py
│   ├── gym.py                  # Gymnasium wrapper
│   ├── torch_utils.py          # PyTorch helpers
│   ├── jax_utils.py            # JAX helpers
│   └── randomize.py            # Python-side randomization config
│
├── examples/
│   ├── 01_pendulum_swingup.py  # Basic: single pendulum, torque control
│   ├── 02_ant_locomotion.py    # RL: ant walking with PPO
│   ├── 03_franka_reach.py      # Robotics: Franka Panda reaching
│   ├── 04_diff_pendulum.py     # Differentiable: gradient through pendulum
│   └── 05_domain_random.py     # Domain randomization demo
│
├── tests/
│   ├── test_batched_world.cpp
│   ├── test_differentiable.cpp
│   ├── test_urdf_import.cpp
│   ├── test_actuators.cpp
│   └── test_python.py
│
└── third_party/
    ├── nanobind/               # git submodule
    ├── tinyxml2/               # URDF/MJCF XML parsing
    └── vhacd/                  # Convex decomposition (optional)
```

### 7.2 Build System

```cmake
# CMakeLists.txt (top-level)
cmake_minimum_required(VERSION 3.20)
project(Manivecta-ai VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ─── Options ───
option(MANIVECTA_AI_ENABLE_CUDA "Build CUDA batched backend" ON)
option(MANIVECTA_AI_ENABLE_PYTHON "Build Python bindings" ON)
option(MANIVECTA_AI_ENABLE_DIFFERENTIABLE "Build differentiable solver" ON)
option(MANIVECTA_AI_BUILD_EXAMPLES "Build example programs" ON)

# ─── Core engine (from Manivecta) ───
add_library(MANIVECTA_core STATIC
    src/solver.cpp
    src/manifold.cpp
    src/queries.cpp
    src/serialization.cpp
)
target_include_directories(MANIVECTA_core PUBLIC include)
target_link_libraries(MANIVECTA_core PUBLIC Threads::Threads)

# ─── AI/ML layer ───
add_library(MANIVECTA_ai STATIC
    src/ai/batched_world.cpp
    src/ai/differentiable.cpp
    src/ai/urdf_parser.cpp
    src/ai/mjcf_parser.cpp
    src/ai/robot_model.cpp
)
target_include_directories(MANIVECTA_ai PUBLIC include)
target_link_libraries(MANIVECTA_ai PUBLIC MANIVECTA_core)

# ─── CUDA kernels ───
if(MANIVECTA_AI_ENABLE_CUDA)
    enable_language(CUDA)
    target_sources(MANIVECTA_ai PRIVATE
        src/ai/batched_cuda.cu
        src/ai/actuators.cu
        src/ai/sensors.cu
        src/ai/randomize.cu
    )
    if(MANIVECTA_AI_ENABLE_DIFFERENTIABLE)
        target_sources(MANIVECTA_ai PRIVATE src/ai/diff_kernels.cu)
    endif()
    find_package(CUDAToolkit REQUIRED)
    target_link_libraries(MANIVECTA_ai PUBLIC CUDA::cudart)
    target_compile_definitions(MANIVECTA_ai PUBLIC MANIVECTA_AI_HAS_CUDA=1)
endif()

# ─── Python bindings ───
if(MANIVECTA_AI_ENABLE_PYTHON)
    add_subdirectory(third_party/nanobind)
    nanobind_add_module(_manivecta_ai_core
        python/bindings.cpp
        python/tensor_state.cpp
        python/gradient_tape.cpp
        python/urdf_bindings.cpp
    )
    target_link_libraries(_manivecta_ai_core PRIVATE MANIVECTA_ai)
    # Install into MANIVECTA_ai/ package
    install(TARGETS _manivecta_ai_core DESTINATION MANIVECTA_ai)
    install(DIRECTORY python/MANIVECTA_ai/ DESTINATION MANIVECTA_ai)
endif()
```

### 7.3 CUDA Kernel Design for Batched Sim

**Thread mapping:**

```
Environment-major layout:
  Thread (env, body) → global thread ID = env * numBodies + body

Grid dimensions:
  integrateVelocities:    dim3(ceil(N*B / 256), 1, 1), block(256)
  broadPhaseAabb:         dim3(ceil(N*B / 256), 1, 1), block(256)
  narrowPhase:            dim3(ceil(N*maxPairs / 256), 1, 1), block(256)
  buildConstraints:       dim3(ceil(N*C / 256), 1, 1), block(256)
  solveVelocities:        dim3(ceil(N*C / 256), 1, 1), block(256)
                          × velocityIterations × numColors
  solveJoints:            dim3(ceil(N*J / 256), 1, 1), block(256)
                          × velocityIterations
  integrateTransforms:    dim3(ceil(N*B / 256), 1, 1), block(256)
```

**Graph coloring for contact solve:**

The existing Manivecta CUDA backend uses graph coloring to solve contacts in parallel without conflicts. This extends naturally to batched sim:

```
For each environment independently:
  1. Build contact graph (bodies = nodes, contacts = edges)
  2. Greedy color the graph (typically 4-8 colors for rigid body scenes)
  3. For each color:
     - Launch kernel over all contacts of that color across all N envs
     - No two contacts of the same color share a body → no write conflicts
     - Each thread reads body state, computes impulse, writes back
```

**Memory access pattern (coalesced):**

```
positions[env * numBodies * 3 + body * 3 + component]

Warp of 32 threads processing 32 consecutive (env, body) pairs:
  Thread 0: env=0, body=0 → reads positions[0..2]
  Thread 1: env=0, body=1 → reads positions[3..5]
  ...
  Thread 31: env=0, body=31 → reads positions[93..95]

  → 32 × 3 × 4 = 384 bytes = 3 cache lines (128B each)
  → Coalesced within each component (x, y, z are contiguous)
```

### 7.4 Batched Backend Interface

```cpp
// New backend interface for batched simulation
namespace manivecta::ai {

class BatchedBackend {
public:
    virtual ~BatchedBackend() = default;
    virtual const char* name() const = 0;

    // All methods operate on N environments × B bodies simultaneously.
    // Pointers are to pre-allocated GPU (or CPU) buffers.

    virtual void integrateVelocities(
        float* positions,       // [N × B × 3]
        float* velocities,      // [N × B × 3]
        float* angularVel,      // [N × B × 3]
        const float* forces,    // [N × B × 3]
        const float* torques,   // [N × B × 3]
        const float* invMass,   // [N × B]
        const float* invInertia,// [N × B × 3]
        const float* gravity,   // [3]
        float dt,
        uint32_t N, uint32_t B
    ) = 0;

    virtual void findContacts(
        const float* positions,      // [N × B × 3]
        const float* orientations,   // [N × B × 4]
        const uint8_t* shapeTypes,   // [B] (shared)
        const float* shapeParams,    // [B × 4] (radius, halfExtents, etc.)
        uint32_t* contactA,          // [N × C] output
        uint32_t* contactB,          // [N × C] output
        float* contactPoints,        // [N × C × 3] output
        float* contactNormals,       // [N × C × 3] output
        float* contactGaps,          // [N × C] output
        uint32_t* contactCounts,     // [N] output
        uint32_t N, uint32_t B, uint32_t C
    ) = 0;

    virtual void solveVelocities(
        float* velocities,           // [N × B × 3] in/out
        float* angularVel,           // [N × B × 3] in/out
        const uint32_t* contactA,    // [N × C]
        const uint32_t* contactB,    // [N × C]
        const float* contactNormals, // [N × C × 3]
        const float* contactPoints,  // [N × C × 3]
        const float* contactGaps,    // [N × C]
        const uint8_t* contactActive,// [N × C]
        const float* invMass,        // [N × B]
        const float* invInertia,     // [N × B × 3]
        const float* orientations,   // [N × B × 4]
        const float* friction,       // [B] (shared)
        const float* restitution,    // [B] (shared)
        const SolverOptions& options,
        float dt,
        uint32_t N, uint32_t B, uint32_t C
    ) = 0;

    virtual void integrateTransforms(
        float* positions,        // [N × B × 3] in/out
        float* orientations,     // [N × B × 4] in/out
        const float* velocities, // [N × B × 3]
        const float* angularVel, // [N × B × 3]
        float dt,
        uint32_t N, uint32_t B
    ) = 0;
};

BatchedBackend* createCpuBatchedBackend();
BatchedBackend* createCudaBatchedBackend();

} // namespace manivecta::ai
```

---

## 8. Phased Roadmap

### Phase 1: Batched Simulation MVP (8–10 weeks)

**Goal:** Run 4096 parallel environments on CUDA with Python bindings. No differentiability yet.

**Deliverables:**
- [ ] `BatchedWorld` with SoA GPU buffers (positions, orientations, velocities, contacts)
- [ ] Batched CUDA kernels: integrate, broadphase (sort-sweep), narrowphase (GJK/EPA), solve (graph-colored), transform integrate
- [ ] Pre-allocated contact buffer with active mask (no per-step allocation)
- [ ] Selective environment reset via indexed kernel (no reallocation)
- [ ] nanobind Python bindings with `__cuda_array_interface__` for zero-copy PyTorch tensor access
- [ ] Basic Gymnasium wrapper (`ManivectaEnv`)
- [ ] Example: 4096-env ant locomotion with PPO (rl_games or rsl_rl)
- [ ] CPU fallback backend for debugging (same `MANIVECTA_HD` code)

**Key risk:** Broad-phase for batched sim. Current Manivecta uses an incremental AABB tree per world. For batched sim, need a sort-and-sweep or spatial hashing approach that works across N independent scenes. Solution: treat each environment as an independent scene, run N parallel broad-phases (one per env) using the same kernel with env-strided indexing.

**Validation:** Match single-world Manivecta results for N=1. Benchmark: 4096 envs × 20 bodies × 60 Hz on RTX 4090.

### Phase 2: Robotics Features (6–8 weeks)

**Goal:** Import real robots, add actuators and sensors.

**Deliverables:**
- [ ] URDF parser (tinyxml2): links, joints, collision geometry, mass properties
- [ ] MJCF parser: contacts, actuators, tendons, equality constraints
- [ ] Convex decomposition for non-convex meshes (V-HACD integration)
- [ ] Actuator models: torque, position PD, velocity PD, with torque limits
- [ ] IMU sensor (acceleration + gyro at body frame)
- [ ] Force/torque sensor (wrench at joint frame)
- [ ] Joint limit enforcement (inequality constraints in solver)
- [ ] Self-collision filtering (adjacent link exclusion, collision groups)
- [ ] Domain randomization: mass, friction, gravity, motor strength, observation noise
- [ ] Example: Franka Panda reaching task with position control

**Key risk:** URDF/MJCF coverage. Real-world URDFs are messy (missing inertia, non-convex meshes, weird joint axes). Mitigation: validate against MuJoCo's model zoo (50+ tested models).

**Validation:** Compare joint torques and contact forces against MuJoCo for the same URDF at matched timesteps.

### Phase 3: Differentiable Solver (8–10 weeks)

**Goal:** Gradient computation through the simulation pipeline.

**Deliverables:**
- [ ] `GradientTape` C++ class: records forward-pass intermediates (body states, contacts, Jacobians, solver iterates)
- [ ] Backward pass through integration (trivial — smooth functions)
- [ ] Backward pass through solver iterations (unrolled sequential impulses)
- [ ] Backward pass through contact Jacobian assembly (effective mass, bias)
- [ ] Penalty contact mode: softplus normal force + tanh friction (trivially differentiable, no GJK/EPA gradients needed)
- [ ] Constraint-based mode: unrolled through Newton/CG iterations (MJX-style)
- [ ] Python `GradientTape` context manager with PyTorch autograd integration
- [ ] JAX integration via DLPack + `jax.custom_vjp` wrapping the C++ forward/backward
- [ ] Gradient validation: finite-difference check on pendulum, box push, multi-body chain
- [ ] Example: differentiable pendulum swing-up (optimize torque trajectory)

**Key risk:** Gradient quality through contact switching. Hard activation mask (MJX approach) gives zero gradient at the contact boundary. Mitigation: penalty mode provides smooth gradients everywhere; constraint mode provides accurate physics with approximate gradients.

**Validation:** Compare gradients against finite differences for simple scenes (1-3 bodies, 1-10 steps). Target: relative error < 1e-3 for penalty mode, < 1e-2 for constraint mode.

### Phase 4: Full Differentiable Sim + Advanced Features (8–10 weeks)

**Goal:** Production-ready differentiable physics with advanced features.

**Deliverables:**
- [ ] GJK/EPA gradient computation (support function envelope theorem)
- [ ] Implicit differentiation mode (KKT conditions at fixed point)
- [ ] Adjoint method for long-horizon trajectories (O(state_size) memory)
- [ ] Differentiable joint limits and friction cones
- [ ] Batched differentiable sim: gradients through N parallel environments
- [ ] System identification example: learn mass/friction from observed trajectories
- [ ] Trajectory optimization example: MPC through differentiable sim
- [ ] Vulkan batched backend (cross-vendor GPU support)
- [ ] Multi-GPU support (NCCL for gradient all-reduce across GPU-bound envs)
- [ ] Comprehensive benchmark suite vs MJX, Warp, Isaac Gym
- [ ] Documentation: API reference, tutorials, migration guide from Isaac Gym/MJX

**Key risk:** GJK/EPA gradients are mathematically involved and the support function argmax is non-differentiable. Mitigation: the envelope theorem gives correct gradients at the optimal support point; validate against finite differences on simple shapes (sphere-sphere, box-plane) before generalizing.

**Validation:** End-to-end: learn a manipulation policy using differentiable sim gradients (analytic policy gradient) and compare sample efficiency against PPO (zeroth-order) on the same task.

---

## Appendix A: Comparison with Existing Systems

| Feature | Manivecta AI | MJX | Warp | Isaac Gym | Brax |
|---------|----------|-----|------|-----------|------|
| Language | C++17/CUDA | JAX (Python) | Python→CUDA | PhysX (C++) | JAX (Python) |
| Differentiable | Unrolled + Implicit | Unrolled | Tape-based adjoint | No | Unrolled (via JAX) |
| Batched sim | CUDA kernels, SoA | jax.vmap | Per-kernel | PhysX GPU | jax.vmap |
| Max envs | 10K+ (GPU memory) | 10K+ (TPU/GPU) | N/A (single scene) | 4K+ | 10K+ |
| Contact model | Constraint + Penalty | Constraint (Newton/CG) | Penalty | Constraint (TGS) | Constraint + PBD |
| Friction | Pyramidal + ConeBlock | Pyramidal + Elliptic | Penalty | Pyramidal | Pyramidal |
| URDF/MJCF | Both | MJCF (via MuJoCo) | No | URDF + USD | MJCF (via MJX) |
| Python API | nanobind, PyTorch/JAX | JAX native | Python native | Gymnasium | JAX native |
| CCD | Yes (conservative adv.) | No | No | No | No |
| Joint types | 14 | ~8 (MuJoCo) | N/A | ~6 | ~6 |

## Appendix B: Key Equations

**Sequential impulse (velocity solve):**
```
For each contact c with normal n, point p, bodies a, b:
  J = [n, (r_a × n), -n, -(r_b × n)]     — Jacobian row
  W = J M⁻¹ Jᵀ                             — effective mass (scalar)
  v_rel = J v                               — relative normal velocity
  bias = β/dt × max(0, -gap) + e × v_n0    — Baumgarte + restitution
  λ = clamp(-(v_rel + bias) / W, -λ_acc, ∞) — impulse (clamped to accumulated ≥ 0)
  v += M⁻¹ Jᵀ λ                             — apply impulse
```

**Differentiable effective mass:**
```
W = nᵀ (invMass_a + invMass_b) n
  + (r_a × n)ᵀ invInertiaWorld_a (r_a × n)
  + (r_b × n)ᵀ invInertiaWorld_b (r_b × n)

∂W/∂position_a = ... (through r_a = p - position_a)
∂W/∂orientation_a = ... (through invInertiaWorld = R invInertia_body Rᵀ)
∂W/∂invMass_a = nᵀ n = 1
```

**Penalty contact (differentiable):**
```
F_n = -k × softplus(-gap / α) × n
F_t = -μ × |F_n| × tanh(v_t / ε)

∂F_n/∂gap = k × sigmoid(-gap / α) / α    — smooth everywhere
∂F_t/∂v_t = -μ × |F_n| × sech²(v_t / ε) / ε  — smooth everywhere
```
