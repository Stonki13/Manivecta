/**
 * @file stable_api.cpp
 * @brief Implementation of the versioned stable C API (MANIVECTA_Api_Init, etc.).
 */

#include <manivecta/stable_api.h>
#include <cstring>

extern "C" {

int MANIVECTA_Api_Init(MANIVECTA_Api* api) {
    if (!api) return -1;

    // Zero the entire struct so any trailing fields unknown to this header
    // version are NULL / 0 rather than garbage.
    std::memset(api, 0, sizeof(MANIVECTA_Api));

    api->version_major = MANIVECTA_VERSION_MAJOR;
    api->version_minor = MANIVECTA_VERSION_MINOR;
    api->version_patch = MANIVECTA_VERSION_PATCH;

    /* World lifecycle */
    api->World_Create      = MANIVECTA_World_Create;
    api->World_Destroy     = MANIVECTA_World_Destroy;
    api->World_Step        = MANIVECTA_World_Step;
    api->World_SetGravity  = MANIVECTA_World_SetGravity;
    api->World_SetSubsteps = MANIVECTA_World_SetSubsteps;

    /* Body creation */
    api->World_AddSphere      = MANIVECTA_World_AddSphere;
    api->World_AddBox         = MANIVECTA_World_AddBox;
    api->World_AddCapsule     = MANIVECTA_World_AddCapsule;
    api->World_AddCylinder    = MANIVECTA_World_AddCylinder;
    api->World_AddCone        = MANIVECTA_World_AddCone;
    api->World_AddStaticPlane = MANIVECTA_World_AddStaticPlane;
    api->World_RemoveBody     = MANIVECTA_World_RemoveBody;

    /* Body accessors */
    api->Body_GetPosition       = MANIVECTA_Body_GetPosition;
    api->Body_GetOrientation    = MANIVECTA_Body_GetOrientation;
    api->Body_GetVelocity       = MANIVECTA_Body_GetVelocity;
    api->Body_GetAngularVelocity = MANIVECTA_Body_GetAngularVelocity;
    api->Body_SetPosition       = MANIVECTA_Body_SetPosition;
    api->Body_SetOrientation    = MANIVECTA_Body_SetOrientation;
    api->Body_SetVelocity       = MANIVECTA_Body_SetVelocity;
    api->Body_SetAngularVelocity = MANIVECTA_Body_SetAngularVelocity;
    api->Body_ApplyForce        = MANIVECTA_Body_ApplyForce;
    api->Body_ApplyTorque       = MANIVECTA_Body_ApplyTorque;
    api->Body_ApplyImpulse      = MANIVECTA_Body_ApplyImpulse;
    api->Body_GetMass           = MANIVECTA_Body_GetMass;
    api->Body_SetMass           = MANIVECTA_Body_SetMass;
    api->Body_GetShapeType      = MANIVECTA_Body_GetShapeType;

    /* Queries */
    api->World_Raycast = MANIVECTA_World_Raycast;

    /* Joints */
    api->World_AddBallJoint     = MANIVECTA_World_AddBallJoint;
    api->World_AddHingeJoint    = MANIVECTA_World_AddHingeJoint;
    api->World_AddDistanceJoint = MANIVECTA_World_AddDistanceJoint;
    api->World_AddMotorJoint    = MANIVECTA_World_AddMotorJoint;
    api->World_RemoveJoint      = MANIVECTA_World_RemoveJoint;

    /* Effects */
    api->World_Explode = MANIVECTA_World_Explode;

    /* Replay */
    api->ReplayRecording_Create     = MANIVECTA_ReplayRecording_Create;
    api->ReplayRecording_Destroy    = MANIVECTA_ReplayRecording_Destroy;
    api->ReplayRecording_Begin      = MANIVECTA_ReplayRecording_Begin;
    api->ReplayRecording_RecordFrame = MANIVECTA_ReplayRecording_RecordFrame;
    api->ReplayRecording_Verify     = MANIVECTA_ReplayRecording_Verify;

    return 0;
}

bool MANIVECTA_Api_IsCompatible(const MANIVECTA_Api* api, uint32_t requiredEncoded) {
    if (!api) return false;

    uint32_t reqMajor = requiredEncoded / 10000u;
    uint32_t reqMinor = (requiredEncoded / 100u) % 100u;

    // Same major, runtime minor >= required minor.
    if (api->version_major != reqMajor) return false;
    if (api->version_minor < reqMinor) return false;
    return true;
}

uint32_t MANIVECTA_Api_Version(const MANIVECTA_Api* api) {
    if (!api) return 0;
    return MANIVECTA_VERSION_ENCODE(api->version_major, api->version_minor, api->version_patch);
}

const char* MANIVECTA_Api_VersionString(const MANIVECTA_Api* /*api*/) {
    return MANIVECTA_VERSION_STRING;
}

} // extern "C"
