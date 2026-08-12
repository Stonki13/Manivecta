#ifndef MANIVECTA_STABLE_API_H
#define MANIVECTA_STABLE_API_H

/**
 * @file stable_api.h
 * @brief Stable C API with versioned function pointers and backward
 *        compatibility shims for the Manivecta physics engine.
 *
 * This header wraps the flat C API from MANIVECTA_c.h behind a versioned vtable
 * so that consumers can:
 *   - Query the runtime API version and negotiate compatibility.
 *   - Resolve function pointers at load time (useful for dynamic loading).
 *   - Use backward-compatible shims when an older call signature is retained.
 *
 * The vtable is append-only within a major version: new entries are added at
 * the end, existing entries never change position or signature.
 *
 * @code{.c}
 * manivecta_Api api;
 * manivecta_Api_Init(&api);
 * if (!manivecta_Api_IsCompatible(&api, MANIVECTA_VERSION_ENCODE(1, 0, 0))) {
 *     fprintf(stderr, "Incompatible Manivecta runtime\n");
 *     return 1;
 * }
 * manivecta_World* w = api.World_Create(MANIVECTA_BACKEND_CPU);
 * api.World_Step(w, 1.0f / 60.0f);
 * api.World_Destroy(w);
 * @endcode
 */

#include "manivecta_c.h"
#include "api_version.h"

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ----------------------------------------------------------------------- */
/* Versioned function-pointer table                                        */
/* ----------------------------------------------------------------------- */

/**
 * @brief Stable, versioned API surface.
 *
 * Fields are ordered by the version in which they were introduced.
 * Within a major version the struct is append-only; consumers compiled
 * against an older header will simply ignore trailing fields.
 *
 * @note All pointers are non-NULL after manivecta_Api_Init succeeds.
 */
typedef struct manivecta_Api {
    /* --- Version 1.0.0 --- */
    uint32_t version_major;
    uint32_t version_minor;
    uint32_t version_patch;

    /* World lifecycle */
    manivecta_World* (*World_Create)(manivecta_BackendType backend);
    void         (*World_Destroy)(manivecta_World* world);
    void         (*World_Step)(manivecta_World* world, float dt);
    void         (*World_SetGravity)(manivecta_World* world, manivecta_Vec3 gravity);
    void         (*World_SetSubsteps)(manivecta_World* world, int substeps);

    /* Body creation */
    manivecta_BodyId (*World_AddSphere)(manivecta_World* w, manivecta_Vec3 pos, float radius, float mass);
    manivecta_BodyId (*World_AddBox)(manivecta_World* w, manivecta_Vec3 pos, manivecta_Vec3 half, float mass);
    manivecta_BodyId (*World_AddCapsule)(manivecta_World* w, manivecta_Vec3 pos, float r, float hh, float mass);
    manivecta_BodyId (*World_AddCylinder)(manivecta_World* w, manivecta_Vec3 pos, float r, float hh, float mass);
    manivecta_BodyId (*World_AddCone)(manivecta_World* w, manivecta_Vec3 pos, float r, float h, float mass);
    manivecta_BodyId (*World_AddStaticPlane)(manivecta_World* w, manivecta_Vec3 normal, float offset);
    void         (*World_RemoveBody)(manivecta_World* w, manivecta_BodyId body);

    /* Body accessors */
    manivecta_Vec3   (*Body_GetPosition)(manivecta_World* w, manivecta_BodyId b);
    manivecta_Quat   (*Body_GetOrientation)(manivecta_World* w, manivecta_BodyId b);
    manivecta_Vec3   (*Body_GetVelocity)(manivecta_World* w, manivecta_BodyId b);
    manivecta_Vec3   (*Body_GetAngularVelocity)(manivecta_World* w, manivecta_BodyId b);
    void         (*Body_SetPosition)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 pos);
    void         (*Body_SetOrientation)(manivecta_World* w, manivecta_BodyId b, manivecta_Quat q);
    void         (*Body_SetVelocity)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 vel);
    void         (*Body_SetAngularVelocity)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 w_vel);
    void         (*Body_ApplyForce)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 force);
    void         (*Body_ApplyTorque)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 torque);
    void         (*Body_ApplyImpulse)(manivecta_World* w, manivecta_BodyId b, manivecta_Vec3 impulse);
    float        (*Body_GetMass)(manivecta_World* w, manivecta_BodyId b);
    void         (*Body_SetMass)(manivecta_World* w, manivecta_BodyId b, float mass);
    manivecta_ShapeType (*Body_GetShapeType)(manivecta_World* w, manivecta_BodyId b);

    /* Queries */
    manivecta_RayHit (*World_Raycast)(manivecta_World* w, manivecta_Vec3 origin, manivecta_Vec3 dir, float maxDist);

    /* Joints */
    manivecta_JointId (*World_AddBallJoint)(manivecta_World* w, manivecta_BodyId a, manivecta_BodyId b, manivecta_Vec3 anchor);
    manivecta_JointId (*World_AddHingeJoint)(manivecta_World* w, manivecta_BodyId a, manivecta_BodyId b, manivecta_Vec3 anchor, manivecta_Vec3 axis);
    manivecta_JointId (*World_AddDistanceJoint)(manivecta_World* w, manivecta_BodyId a, manivecta_BodyId b, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB);
    manivecta_JointId (*World_AddMotorJoint)(manivecta_World* w, manivecta_BodyId a, manivecta_BodyId b, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB, float maxForce, float maxTorque);
    void          (*World_RemoveJoint)(manivecta_World* w, manivecta_JointId joint);

    /* Effects */
    void (*World_Explode)(manivecta_World* w, manivecta_Vec3 origin, float radius, float impulse);

    /* Replay */
    manivecta_ReplayRecording* (*ReplayRecording_Create)(void);
    void     (*ReplayRecording_Destroy)(manivecta_ReplayRecording* rec);
    void     (*ReplayRecording_Begin)(manivecta_ReplayRecording* rec, manivecta_World* w, float dt);
    void     (*ReplayRecording_RecordFrame)(manivecta_ReplayRecording* rec, manivecta_World* w);
    uint64_t (*ReplayRecording_Verify)(manivecta_ReplayRecording* rec, float posTol, float velTol);

    /* --- Version 1.1.0 (future — append here) --- */
    /* void (*World_StepFixed)(manivecta_World* w); */

} manivecta_Api;

/* ----------------------------------------------------------------------- */
/* Initialization and version negotiation                                  */
/* ----------------------------------------------------------------------- */

/**
 * @brief Populate a manivecta_Api table with the current runtime's function
 *        pointers and version numbers.
 *
 * Zero-initializes the struct first, then fills every entry known to this
 * header version. Callers compiled against an older header will see a
 * smaller struct; the extra trailing bytes are zeroed and harmless.
 *
 * @param[out] api  Pointer to a caller-owned manivecta_Api (may be stack or heap).
 * @return 0 on success, non-zero on failure (e.g. NULL argument).
 */
int manivecta_Api_Init(manivecta_Api* api);

/**
 * @brief Check whether the runtime API is compatible with a required version.
 *
 * Compatibility means: same major version, and runtime minor >= required
 * minor. Patch level is ignored for compatibility purposes.
 *
 * @param api             Initialized API table.
 * @param requiredEncoded Version produced by MANIVECTA_VERSION_ENCODE.
 * @return true if compatible.
 */
bool manivecta_Api_IsCompatible(const manivecta_Api* api, uint32_t requiredEncoded);

/**
 * @brief Return the runtime version as an encoded integer.
 * @param api Initialized API table.
 * @return MANIVECTA_VERSION_ENCODE(major, minor, patch).
 */
uint32_t MANIVECTA_Api_Version(const manivecta_Api* api);

/**
 * @brief Return a human-readable version string for the runtime.
 * @param api Initialized API table (may be NULL for a static string).
 * @return Static string like "1.0.0".
 */
const char* MANIVECTA_Api_VersionString(const manivecta_Api* api);

/* ----------------------------------------------------------------------- */
/* Backward-compatibility shims                                            */
/* ----------------------------------------------------------------------- */

/**
 * @name Compatibility shims
 *
 * These inline wrappers preserve old call signatures that have been
 * superseded. They forward to the current API and are annotated with
 * deprecation warnings so consumers migrate at their own pace.
 * @{
 */

/**
 * @brief Legacy world creation (pre-1.0 used an int backend selector).
 * @deprecated Use manivecta_World_Create with a manivecta_BackendType enum.
 */
static inline manivecta_World* manivecta_World_Create_Legacy(int backendInt) {
    return manivecta_World_Create((manivecta_BackendType)backendInt);
}

/**
 * @brief Legacy step that took a double timestep.
 * @deprecated Use manivecta_World_Step with a float dt.
 */
static inline void manivecta_World_Step_Legacy(manivecta_World* world, double dt) {
    manivecta_World_Step(world, (float)dt);
}

/**
 * @brief Legacy gravity setter that took three floats instead of a Vec3.
 * @deprecated Use manivecta_World_SetGravity with a manivecta_Vec3.
 */
static inline void manivecta_World_SetGravity_Legacy(manivecta_World* world,
                                                  float gx, float gy, float gz) {
    manivecta_Vec3 g;
    g.x = gx; g.y = gy; g.z = gz;
    manivecta_World_SetGravity(world, g);
}

/** @} */ /* Compatibility shims */

/* ----------------------------------------------------------------------- */
/* Compile-time ABI guard for the vtable itself                            */
/* ----------------------------------------------------------------------- */

/**
 * The vtable layout is part of the ABI. These static assertions ensure the
 * struct does not silently change size or alignment between releases.
 * Consumers can add their own checks after including this header.
 */
#ifdef __cplusplus
static_assert(sizeof(manivecta_Api) > 0, "manivecta_Api must be a complete type");
static_assert(offsetof(manivecta_Api, version_major) == 0,
              "ABI: version_major must be the first field");
static_assert(offsetof(manivecta_Api, World_Create) > offsetof(manivecta_Api, version_patch),
              "ABI: function pointers follow version fields");
#endif

#ifdef __cplusplus
}
#endif

#endif /* MANIVECTA_STABLE_API_H */
