#ifndef MANIVECTA_C_H
#define MANIVECTA_C_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file MANIVECTA_c.h
 * @brief C language binding for the Manivecta physics engine.
 *
 * This header exposes a flat, opaque-handle API for embedding Manivecta in C
 * programs or foreign-language runtimes (C#, Python, Rust, ...). It wraps a
 * subset of the C++ `manivecta::World` surface. All state lives behind the opaque
 * @ref manivecta_World handle; bodies and joints are referenced by integer ids.
 *
 * @note The C API is not thread-safe. Serialize all calls to a given world
 *       from a single thread, mirroring the C++ `ThreadSafetyPolicy::Strict`
 *       default.
 *
 * @code{.c}
 * manivecta_World* world = manivecta_World_Create(MANIVECTA_BACKEND_CPU);
 * manivecta_World_SetGravity(world, (manivecta_Vec3){0.0f, -9.81f, 0.0f});
 * manivecta_World_AddStaticPlane(world, (manivecta_Vec3){0, 1, 0}, 0.0f);
 * manivecta_BodyId ball = manivecta_World_AddSphere(world, (manivecta_Vec3){0, 5, 0}, 0.5f, 1.0f);
 * for (int i = 0; i < 600; ++i) {
 *     manivecta_World_Step(world, 1.0f / 60.0f);
 *     manivecta_Vec3 p = manivecta_Body_GetPosition(world, ball);
 * }
 * manivecta_World_Destroy(world);
 * @endcode
 */

/** @brief Opaque physics world. Create with @ref manivecta_World_Create. */
typedef struct manivecta_World manivecta_World;
/** @brief Stable handle to a body (packed slot + generation). */
typedef uint64_t manivecta_BodyId;
/** @brief Stable handle to a joint (packed slot + generation). */
typedef uint64_t manivecta_JointId;

/** @brief Three-component single-precision vector. */
typedef struct { float x, y, z; } manivecta_Vec3;
/** @brief Quaternion orientation `(x, y, z, w)`. */
typedef struct { float x, y, z, w; } manivecta_Quat;

/** @brief Solver backend selection. */
typedef enum {
    MANIVECTA_BACKEND_AUTO = 0,  ///< CUDA when available, otherwise CPU.
    MANIVECTA_BACKEND_CPU = 1,   ///< Portable CPU reference backend.
    MANIVECTA_BACKEND_CUDA = 2,  ///< NVIDIA CUDA backend (creation fails if unavailable).
    MANIVECTA_BACKEND_VULKAN = 3 ///< Cross-vendor Vulkan compute backend (creation fails if unavailable).
} manivecta_BackendType;

/** @brief Collider primitive family. */
typedef enum {
    MANIVECTA_SHAPE_SPHERE = 0,
    MANIVECTA_SHAPE_BOX = 1,
    MANIVECTA_SHAPE_CAPSULE = 2,
    MANIVECTA_SHAPE_CYLINDER = 3,
    MANIVECTA_SHAPE_CONE = 4,
    MANIVECTA_SHAPE_HULL = 5,
    MANIVECTA_SHAPE_MESH = 6,
    MANIVECTA_SHAPE_PLANE = 7,
    MANIVECTA_SHAPE_COMPOUND = 8,
    MANIVECTA_SHAPE_ROUNDED_BOX = 9,
    MANIVECTA_SHAPE_ELLIPSOID = 10
} manivecta_ShapeType;

/** @brief Result of a raycast query. */
typedef struct {
    bool hit;             ///< True when the ray intersected a body.
    manivecta_BodyId body;    ///< Handle of the body that was hit.
    float distance;       ///< Distance along the ray to the hit point.
    manivecta_Vec3 point;     ///< World-space hit point.
    manivecta_Vec3 normal;    ///< Outward surface normal at the hit point.
} manivecta_RayHit;

/** @name World management
 *  @{
 */

/**
 * @brief Create a physics world.
 * @param backend Solver backend to use (@ref manivecta_BackendType).
 * @return Owning pointer to the new world; release with @ref manivecta_World_Destroy.
 */
manivecta_World* manivecta_World_Create(manivecta_BackendType backend);

/**
 * @brief Destroy a world and free all of its resources.
 * @param world World created by @ref manivecta_World_Create.
 */
void manivecta_World_Destroy(manivecta_World* world);

/**
 * @brief Advance the simulation by one fixed timestep.
 * @param world Target world.
 * @param dt    Timestep in seconds (use a fixed value, e.g. `1/60`).
 */
void manivecta_World_Step(manivecta_World* world, float dt);

/**
 * @brief Set the world gravity vector.
 * @param world   Target world.
 * @param gravity Gravity acceleration (m/s²), e.g. `{0, -9.81, 0}`.
 */
void manivecta_World_SetGravity(manivecta_World* world, manivecta_Vec3 gravity);

/**
 * @brief Set the number of solver substeps per @ref manivecta_World_Step call.
 * @param world    Target world.
 * @param substeps Substep count; more substeps yield stiffer stacks.
 */
void manivecta_World_SetSubsteps(manivecta_World* world, int substeps);
/** @} */

/** @name Body creation
 *  @{
 */

/**
 * @brief Add a dynamic sphere.
 * @param world    Target world.
 * @param position Initial world-space center.
 * @param radius   Sphere radius.
 * @param mass     Mass in kilograms (positive for a dynamic body).
 * @return Handle to the new body.
 */
manivecta_BodyId manivecta_World_AddSphere(manivecta_World* world, manivecta_Vec3 position, float radius, float mass);

/**
 * @brief Add a dynamic box.
 * @param world       Target world.
 * @param position    Initial world-space center.
 * @param halfExtents Half extents along each local axis.
 * @param mass        Mass in kilograms.
 * @return Handle to the new body.
 */
manivecta_BodyId manivecta_World_AddBox(manivecta_World* world, manivecta_Vec3 position, manivecta_Vec3 halfExtents, float mass);

/**
 * @brief Add a dynamic capsule.
 * @param world      Target world.
 * @param position   Initial world-space center.
 * @param radius     Capsule radius.
 * @param halfHeight Half height of the cylindrical section.
 * @param mass       Mass in kilograms.
 * @return Handle to the new body.
 */
manivecta_BodyId manivecta_World_AddCapsule(manivecta_World* world, manivecta_Vec3 position, float radius, float halfHeight, float mass);

/**
 * @brief Add a dynamic cylinder.
 * @param world      Target world.
 * @param position   Initial world-space center.
 * @param radius     Cylinder radius.
 * @param halfHeight Half height along the cylinder axis.
 * @param mass       Mass in kilograms.
 * @return Handle to the new body.
 */
manivecta_BodyId manivecta_World_AddCylinder(manivecta_World* world, manivecta_Vec3 position, float radius, float halfHeight, float mass);

/**
 * @brief Add a dynamic cone.
 * @param world    Target world.
 * @param position Initial world-space center.
 * @param radius   Base radius.
 * @param height   Total height.
 * @param mass     Mass in kilograms.
 * @return Handle to the new body.
 */
manivecta_BodyId manivecta_World_AddCone(manivecta_World* world, manivecta_Vec3 position, float radius, float height, float mass);

/**
 * @brief Add a static infinite plane.
 * @param world  Target world.
 * @param normal Plane normal (need not be normalized).
 * @param offset Signed distance from the origin along @p normal.
 * @return Handle to the new static body.
 */
manivecta_BodyId manivecta_World_AddStaticPlane(manivecta_World* world, manivecta_Vec3 normal, float offset);
/** @} */

/**
 * @brief Remove a body and any joints attached to it.
 * @param world Target world.
 * @param body  Handle of the body to remove.
 */
void manivecta_World_RemoveBody(manivecta_World* world, manivecta_BodyId body);

/** @name Body property access
 *  @{
 */

/**
 * @brief Get a body's world-space position.
 * @param world Target world.
 * @param body  Body handle.
 * @return Current center-of-mass position.
 */
manivecta_Vec3 manivecta_Body_GetPosition(manivecta_World* world, manivecta_BodyId body);

/**
 * @brief Get a body's world-space orientation.
 * @param world Target world.
 * @param body  Body handle.
 * @return Current orientation quaternion.
 */
manivecta_Quat manivecta_Body_GetOrientation(manivecta_World* world, manivecta_BodyId body);

/**
 * @brief Get a body's linear velocity.
 * @param world Target world.
 * @param body  Body handle.
 * @return Linear velocity (m/s).
 */
manivecta_Vec3 manivecta_Body_GetVelocity(manivecta_World* world, manivecta_BodyId body);

/**
 * @brief Get a body's angular velocity.
 * @param world Target world.
 * @param body  Body handle.
 * @return Angular velocity (rad/s).
 */
manivecta_Vec3 manivecta_Body_GetAngularVelocity(manivecta_World* world, manivecta_BodyId body);

/**
 * @brief Teleport a body to a new position.
 * @param world    Target world.
 * @param body     Body handle.
 * @param position New world-space center.
 */
void manivecta_Body_SetPosition(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 position);

/**
 * @brief Set a body's orientation.
 * @param world       Target world.
 * @param body        Body handle.
 * @param orientation New orientation quaternion.
 */
void manivecta_Body_SetOrientation(manivecta_World* world, manivecta_BodyId body, manivecta_Quat orientation);

/**
 * @brief Set a body's linear velocity.
 * @param world    Target world.
 * @param body     Body handle.
 * @param velocity New linear velocity (m/s).
 */
void manivecta_Body_SetVelocity(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 velocity);

/**
 * @brief Set a body's angular velocity.
 * @param world           Target world.
 * @param body            Body handle.
 * @param angularVelocity New angular velocity (rad/s).
 */
void manivecta_Body_SetAngularVelocity(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 angularVelocity);

/**
 * @brief Accumulate a force applied at the center of mass.
 * @param world Target world.
 * @param body  Body handle.
 * @param force Force vector (N); integrated over the next step.
 */
void manivecta_Body_ApplyForce(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 force);

/**
 * @brief Accumulate a torque about the center of mass.
 * @param world  Target world.
 * @param body   Body handle.
 * @param torque Torque vector (N*m).
 */
void manivecta_Body_ApplyTorque(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 torque);

/**
 * @brief Apply an instantaneous linear impulse at the center of mass.
 * @param world   Target world.
 * @param body    Body handle.
 * @param impulse Impulse vector (N*s).
 */
void manivecta_Body_ApplyImpulse(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 impulse);

/**
 * @brief Get a body's mass.
 * @param world Target world.
 * @param body  Body handle.
 * @return Mass in kilograms (`0` for a static body).
 */
float manivecta_Body_GetMass(manivecta_World* world, manivecta_BodyId body);

/**
 * @brief Set a body's mass.
 * @param world Target world.
 * @param body  Body handle.
 * @param mass  New mass in kilograms.
 */
void manivecta_Body_SetMass(manivecta_World* world, manivecta_BodyId body, float mass);

/**
 * @brief Get a body's collider shape type.
 * @param world Target world.
 * @param body  Body handle.
 * @return The @ref manivecta_ShapeType of the body's collider.
 */
manivecta_ShapeType manivecta_Body_GetShapeType(manivecta_World* world, manivecta_BodyId body);
/** @} */

/** @name Queries
 *  @{
 */

/**
 * @brief Cast a ray and return the nearest hit.
 * @param world       Target world.
 * @param origin      Ray origin (world space).
 * @param direction   Ray direction (need not be normalized).
 * @param maxDistance Maximum ray length.
 * @return A @ref manivecta_RayHit; check its `hit` field before use.
 */
manivecta_RayHit manivecta_World_Raycast(manivecta_World* world, manivecta_Vec3 origin, manivecta_Vec3 direction, float maxDistance);
/** @} */

/** @name Joints
 *  @{
 */

/**
 * @brief Connect two bodies with a ball-and-socket joint.
 * @param world  Target world.
 * @param bodyA  First body handle.
 * @param bodyB  Second body handle (may be static).
 * @param anchor World-space anchor point.
 * @return Handle to the new joint.
 */
manivecta_JointId manivecta_World_AddBallJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchor);

/**
 * @brief Connect two bodies with a hinge (revolute) joint.
 * @param world  Target world.
 * @param bodyA  First body handle.
 * @param bodyB  Second body handle (may be static).
 * @param anchor World-space anchor point.
 * @param axis   World-space hinge axis.
 * @return Handle to the new joint.
 */
manivecta_JointId manivecta_World_AddHingeJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchor, manivecta_Vec3 axis);

/**
 * @brief Connect two bodies with a fixed-distance joint.
 * @param world   Target world.
 * @param bodyA   First body handle.
 * @param bodyB   Second body handle (may be static).
 * @param anchorA World-space anchor on body A.
 * @param anchorB World-space anchor on body B.
 * @return Handle to the new joint.
 */
manivecta_JointId manivecta_World_AddDistanceJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB);

/**
 * @brief Connect two bodies with a motor joint.
 *
 * Drives body B towards a target transform relative to body A, clamping the
 * corrective impulses each step.
 * @param world     Target world.
 * @param bodyA     First body handle.
 * @param bodyB     Second body handle.
 * @param anchorA   World-space anchor on body A.
 * @param anchorB   World-space anchor on body B.
 * @param maxForce  Maximum corrective linear force.
 * @param maxTorque Maximum corrective angular torque.
 * @return Handle to the new joint.
 */
manivecta_JointId manivecta_World_AddMotorJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB, float maxForce, float maxTorque);

/**
 * @brief Remove a joint.
 * @param world Target world.
 * @param joint Handle of the joint to remove.
 */
void manivecta_World_RemoveJoint(manivecta_World* world, manivecta_JointId joint);
/** @} */

/**
 * @brief Apply a radial impulse to all dynamic bodies within a radius.
 *
 * Falloff is linear: full impulse at the center, zero at the radius boundary.
 * @param world   Target world.
 * @param origin  Explosion center (world space).
 * @param radius  Effect radius.
 * @param impulse Impulse magnitude at the center.
 */
void manivecta_World_Explode(manivecta_World* world, manivecta_Vec3 origin, float radius, float impulse);

/** @name Recording/Replay
 *  @{
 */

/** @brief Opaque deterministic-replay recording. */
typedef struct manivecta_ReplayRecording manivecta_ReplayRecording;

/**
 * @brief Create a replay recording.
 * @return Owning pointer; release with @ref manivecta_ReplayRecording_Destroy.
 */
manivecta_ReplayRecording* manivecta_ReplayRecording_Create(void);

/**
 * @brief Destroy a replay recording and free its resources.
 * @param recording Recording created by @ref manivecta_ReplayRecording_Create.
 */
void manivecta_ReplayRecording_Destroy(manivecta_ReplayRecording* recording);

/**
 * @brief Begin recording a world's trajectory.
 * @param recording Target recording.
 * @param world     World whose state is captured.
 * @param dt        Fixed timestep that will be used for each recorded frame.
 */
void manivecta_ReplayRecording_Begin(manivecta_ReplayRecording* recording, manivecta_World* world, float dt);

/**
 * @brief Capture one frame of the world into the recording.
 * @param recording Target recording (must have been started with @ref manivecta_ReplayRecording_Begin).
 * @param world     World to capture.
 */
void manivecta_ReplayRecording_RecordFrame(manivecta_ReplayRecording* recording, manivecta_World* world);

/**
 * @brief Replay the recording and count frames that diverge beyond tolerance.
 * @param recording          Target recording.
 * @param positionTolerance  Allowed per-body position error.
 * @param velocityTolerance  Allowed per-body velocity error.
 * @return Number of frames that exceeded either tolerance (`0` = exact replay).
 */
uint64_t manivecta_ReplayRecording_Verify(manivecta_ReplayRecording* recording, float positionTolerance, float velocityTolerance);
/** @} */

#ifdef __cplusplus
}
#endif

#endif // MANIVECTA_C_H
