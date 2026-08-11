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
    api->World_Create      = manivecta_World_Create;
    api->World_Destroy     = manivecta_World_Destroy;
    api->World_Step        = manivecta_World_Step;
    api->World_SetGravity  = manivecta_World_SetGravity;
    api->World_SetSubsteps = manivecta_World_SetSubsteps;

    /* Body creation */
    api->World_AddSphere      = manivecta_World_AddSphere;
    api->World_AddBox         = manivecta_World_AddBox;
    api->World_AddCapsule     = manivecta_World_AddCapsule;
    api->World_AddCylinder    = manivecta_World_AddCylinder;
    api->World_AddCone        = manivecta_World_AddCone;
    api->World_AddStaticPlane = manivecta_World_AddStaticPlane;
    api->World_RemoveBody     = manivecta_World_RemoveBody;

    /* Body accessors */
    api->Body_GetPosition       = manivecta_Body_GetPosition;
    api->Body_GetOrientation    = manivecta_Body_GetOrientation;
    api->Body_GetVelocity       = manivecta_Body_GetVelocity;
    api->Body_GetAngularVelocity = manivecta_Body_GetAngularVelocity;
    api->Body_SetPosition       = manivecta_Body_SetPosition;
    api->Body_SetOrientation    = manivecta_Body_SetOrientation;
    api->Body_SetVelocity       = manivecta_Body_SetVelocity;
    api->Body_SetAngularVelocity = manivecta_Body_SetAngularVelocity;
    api->Body_ApplyForce        = manivecta_Body_ApplyForce;
    api->Body_ApplyTorque       = manivecta_Body_ApplyTorque;
    api->Body_ApplyImpulse      = manivecta_Body_ApplyImpulse;
    api->Body_GetMass           = manivecta_Body_GetMass;
    api->Body_SetMass           = manivecta_Body_SetMass;
    api->Body_GetShapeType      = manivecta_Body_GetShapeType;

    /* Queries */
    api->World_Raycast = manivecta_World_Raycast;

    /* Joints */
    api->World_AddBallJoint     = manivecta_World_AddBallJoint;
    api->World_AddHingeJoint    = manivecta_World_AddHingeJoint;
    api->World_AddDistanceJoint = manivecta_World_AddDistanceJoint;
    api->World_AddMotorJoint    = manivecta_World_AddMotorJoint;
    api->World_RemoveJoint      = manivecta_World_RemoveJoint;

    /* Effects */
    api->World_Explode = manivecta_World_Explode;

    /* Replay */
    api->ReplayRecording_Create     = manivecta_ReplayRecording_Create;
    api->ReplayRecording_Destroy    = manivecta_ReplayRecording_Destroy;
    api->ReplayRecording_Begin      = manivecta_ReplayRecording_Begin;
    api->ReplayRecording_RecordFrame = manivecta_ReplayRecording_RecordFrame;
    api->ReplayRecording_Verify     = manivecta_ReplayRecording_Verify;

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
