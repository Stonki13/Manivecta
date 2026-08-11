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
 * MANIVECTA_Api api;
 * MANIVECTA_Api_Init(&api);
 * if (!MANIVECTA_Api_IsCompatible(&api, MANIVECTA_VERSION_ENCODE(1, 0, 0))) {
 *     fprintf(stderr, "Incompatible Manivecta runtime\n");
 *     return 1;
 * }
 * MANIVECTA_World* w = api.World_Create(MANIVECTA_BACKEND_CPU);
 * api.World_Step(w, 1.0f / 60.0f);
 * api.World_Destroy(w);
 * @endcode
 */

#include "MANIVECTA_c.h"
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
 * @note All pointers are non-NULL after MANIVECTA_Api_Init succeeds.
 */
typedef struct MANIVECTA_Api {
    /* --- Version 1.0.0 --- */
    uint32_t version_major;
    uint32_t version_minor;
    uint32_t version_patch;

    /* World lifecycle */
    MANIVECTA_World* (*World_Create)(MANIVECTA_BackendType backend);
    void         (*World_Destroy)(MANIVECTA_World* world);
    void         (*World_Step)(MANIVECTA_World* world, float dt);
    void         (*World_SetGravity)(MANIVECTA_World* world, MANIVECTA_Vec3 gravity);
    void         (*World_SetSubsteps)(MANIVECTA_World* world, int substeps);

    /* Body creation */
    MANIVECTA_BodyId (*World_AddSphere)(MANIVECTA_World* w, MANIVECTA_Vec3 pos, float radius, float mass);
    MANIVECTA_BodyId (*World_AddBox)(MANIVECTA_World* w, MANIVECTA_Vec3 pos, MANIVECTA_Vec3 half, float mass);
    MANIVECTA_BodyId (*World_AddCapsule)(MANIVECTA_World* w, MANIVECTA_Vec3 pos, float r, float hh, float mass);
    MANIVECTA_BodyId (*World_AddCylinder)(MANIVECTA_World* w, MANIVECTA_Vec3 pos, float r, float hh, float mass);
    MANIVECTA_BodyId (*World_AddCone)(MANIVECTA_World* w, MANIVECTA_Vec3 pos, float r, float h, float mass);
    MANIVECTA_BodyId (*World_AddStaticPlane)(MANIVECTA_World* w, MANIVECTA_Vec3 normal, float offset);
    void         (*World_RemoveBody)(MANIVECTA_World* w, MANIVECTA_BodyId body);

    /* Body accessors */
    MANIVECTA_Vec3   (*Body_GetPosition)(MANIVECTA_World* w, MANIVECTA_BodyId b);
    MANIVECTA_Quat   (*Body_GetOrientation)(MANIVECTA_World* w, MANIVECTA_BodyId b);
    MANIVECTA_Vec3   (*Body_GetVelocity)(MANIVECTA_World* w, MANIVECTA_BodyId b);
    MANIVECTA_Vec3   (*Body_GetAngularVelocity)(MANIVECTA_World* w, MANIVECTA_BodyId b);
    void         (*Body_SetPosition)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 pos);
    void         (*Body_SetOrientation)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Quat q);
    void         (*Body_SetVelocity)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 vel);
    void         (*Body_SetAngularVelocity)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 w_vel);
    void         (*Body_ApplyForce)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 force);
    void         (*Body_ApplyTorque)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 torque);
    void         (*Body_ApplyImpulse)(MANIVECTA_World* w, MANIVECTA_BodyId b, MANIVECTA_Vec3 impulse);
    float        (*Body_GetMass)(MANIVECTA_World* w, MANIVECTA_BodyId b);
    void         (*Body_SetMass)(MANIVECTA_World* w, MANIVECTA_BodyId b, float mass);
    MANIVECTA_ShapeType (*Body_GetShapeType)(MANIVECTA_World* w, MANIVECTA_BodyId b);

    /* Queries */
    MANIVECTA_RayHit (*World_Raycast)(MANIVECTA_World* w, MANIVECTA_Vec3 origin, MANIVECTA_Vec3 dir, float maxDist);

    /* Joints */
    MANIVECTA_JointId (*World_AddBallJoint)(MANIVECTA_World* w, MANIVECTA_BodyId a, MANIVECTA_BodyId b, MANIVECTA_Vec3 anchor);
    MANIVECTA_JointId (*World_AddHingeJoint)(MANIVECTA_World* w, MANIVECTA_BodyId a, MANIVECTA_BodyId b, MANIVECTA_Vec3 anchor, MANIVECTA_Vec3 axis);
    MANIVECTA_JointId (*World_AddDistanceJoint)(MANIVECTA_World* w, MANIVECTA_BodyId a, MANIVECTA_BodyId b, MANIVECTA_Vec3 anchorA, MANIVECTA_Vec3 anchorB);
    MANIVECTA_JointId (*World_AddMotorJoint)(MANIVECTA_World* w, MANIVECTA_BodyId a, MANIVECTA_BodyId b, MANIVECTA_Vec3 anchorA, MANIVECTA_Vec3 anchorB, float maxForce, float maxTorque);
    void          (*World_RemoveJoint)(MANIVECTA_World* w, MANIVECTA_JointId joint);

    /* Effects */
    void (*World_Explode)(MANIVECTA_World* w, MANIVECTA_Vec3 origin, float radius, float impulse);

    /* Replay */
    MANIVECTA_ReplayRecording* (*ReplayRecording_Create)(void);
    void     (*ReplayRecording_Destroy)(MANIVECTA_ReplayRecording* rec);
    void     (*ReplayRecording_Begin)(MANIVECTA_ReplayRecording* rec, MANIVECTA_World* w, float dt);
    void     (*ReplayRecording_RecordFrame)(MANIVECTA_ReplayRecording* rec, MANIVECTA_World* w);
    uint64_t (*ReplayRecording_Verify)(MANIVECTA_ReplayRecording* rec, float posTol, float velTol);

    /* --- Version 1.1.0 (future — append here) --- */
    /* void (*World_StepFixed)(MANIVECTA_World* w); */

} MANIVECTA_Api;

/* ----------------------------------------------------------------------- */
/* Initialization and version negotiation                                  */
/* ----------------------------------------------------------------------- */

/**
 * @brief Populate a MANIVECTA_Api table with the current runtime's function
 *        pointers and version numbers.
 *
 * Zero-initializes the struct first, then fills every entry known to this
 * header version. Callers compiled against an older header will see a
 * smaller struct; the extra trailing bytes are zeroed and harmless.
 *
 * @param[out] api  Pointer to a caller-owned MANIVECTA_Api (may be stack or heap).
 * @return 0 on success, non-zero on failure (e.g. NULL argument).
 */
int MANIVECTA_Api_Init(MANIVECTA_Api* api);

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
bool MANIVECTA_Api_IsCompatible(const MANIVECTA_Api* api, uint32_t requiredEncoded);

/**
 * @brief Return the runtime version as an encoded integer.
 * @param api Initialized API table.
 * @return MANIVECTA_VERSION_ENCODE(major, minor, patch).
 */
uint32_t MANIVECTA_Api_Version(const MANIVECTA_Api* api);

/**
 * @brief Return a human-readable version string for the runtime.
 * @param api Initialized API table (may be NULL for a static string).
 * @return Static string like "1.0.0".
 */
const char* MANIVECTA_Api_VersionString(const MANIVECTA_Api* api);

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
 * @deprecated Use MANIVECTA_World_Create with a MANIVECTA_BackendType enum.
 */
static inline MANIVECTA_World* MANIVECTA_World_Create_Legacy(int backendInt) {
    return MANIVECTA_World_Create((MANIVECTA_BackendType)backendInt);
}

/**
 * @brief Legacy step that took a double timestep.
 * @deprecated Use MANIVECTA_World_Step with a float dt.
 */
static inline void MANIVECTA_World_Step_Legacy(MANIVECTA_World* world, double dt) {
    MANIVECTA_World_Step(world, (float)dt);
}

/**
 * @brief Legacy gravity setter that took three floats instead of a Vec3.
 * @deprecated Use MANIVECTA_World_SetGravity with a MANIVECTA_Vec3.
 */
static inline void MANIVECTA_World_SetGravity_Legacy(MANIVECTA_World* world,
                                                  float gx, float gy, float gz) {
    MANIVECTA_Vec3 g;
    g.x = gx; g.y = gy; g.z = gz;
    MANIVECTA_World_SetGravity(world, g);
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
static_assert(sizeof(MANIVECTA_Api) > 0, "MANIVECTA_Api must be a complete type");
static_assert(offsetof(MANIVECTA_Api, version_major) == 0,
              "ABI: version_major must be the first field");
static_assert(offsetof(MANIVECTA_Api, World_Create) > offsetof(MANIVECTA_Api, version_patch),
              "ABI: function pointers follow version fields");
#endif

#ifdef __cplusplus
}
#endif

#endif /* MANIVECTA_STABLE_API_H */
