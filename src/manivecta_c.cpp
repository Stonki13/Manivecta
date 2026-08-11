#include <manivecta/manivecta_c.h>
#include "manivecta/manivecta.h"
#include <new>

using namespace manivecta;

// Helper conversions
static Vec3 toVec3(MANIVECTA_Vec3 v) { return {v.x, v.y, v.z}; }
static MANIVECTA_Vec3 fromVec3(Vec3 v) { return {v.x, v.y, v.z}; }
static Quat toQuat(MANIVECTA_Quat q) { return {q.x, q.y, q.z, q.w}; }
static MANIVECTA_Quat fromQuat(Quat q) { return {q.x, q.y, q.z, q.w}; }
static BodyId toBodyId(MANIVECTA_BodyId id) { BodyId b; b.value = id; return b; }
static MANIVECTA_BodyId fromBodyId(BodyId id) { return id.value; }
static JointId toJointId(MANIVECTA_JointId id) { JointId j; j.value = id; return j; }
static MANIVECTA_JointId fromJointId(JointId id) { return id.value; }

// World management
MANIVECTA_World* MANIVECTA_World_Create(MANIVECTA_BackendType backend) {
    BackendType b = backend == MANIVECTA_BACKEND_CUDA ? BackendType::Cuda :
                    backend == MANIVECTA_BACKEND_VULKAN ? BackendType::Vulkan :
                    backend == MANIVECTA_BACKEND_CPU ? BackendType::Cpu : BackendType::Auto;
    try {
        World* w = new World(b);
        return reinterpret_cast<MANIVECTA_World*>(w);
    } catch (...) {
        return nullptr;
    }
}

void MANIVECTA_World_Destroy(MANIVECTA_World* world) {
    delete reinterpret_cast<World*>(world);
}

void MANIVECTA_World_Step(MANIVECTA_World* world, float dt) {
    try {
        reinterpret_cast<World*>(world)->step(dt);
    } catch (...) {
        // C API cannot propagate exceptions - swallow them
        // Callers should use the C++ API for error handling
    }
}

void MANIVECTA_World_SetGravity(MANIVECTA_World* world, MANIVECTA_Vec3 gravity) {
    reinterpret_cast<World*>(world)->gravity = toVec3(gravity);
}

void MANIVECTA_World_SetSubsteps(MANIVECTA_World* world, int substeps) {
    reinterpret_cast<World*>(world)->substeps = substeps;
}

// Body creation
MANIVECTA_BodyId MANIVECTA_World_AddSphere(MANIVECTA_World* world, MANIVECTA_Vec3 position, float radius, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addSphere(toVec3(position), radius, mass));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

MANIVECTA_BodyId MANIVECTA_World_AddBox(MANIVECTA_World* world, MANIVECTA_Vec3 position, MANIVECTA_Vec3 halfExtents, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addBox(toVec3(position), toVec3(halfExtents), mass));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

MANIVECTA_BodyId MANIVECTA_World_AddCapsule(MANIVECTA_World* world, MANIVECTA_Vec3 position, float radius, float halfHeight, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCapsule(toVec3(position), radius, halfHeight, mass));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

MANIVECTA_BodyId MANIVECTA_World_AddCylinder(MANIVECTA_World* world, MANIVECTA_Vec3 position, float radius, float halfHeight, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCylinder(toVec3(position), radius, halfHeight, mass));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

MANIVECTA_BodyId MANIVECTA_World_AddCone(MANIVECTA_World* world, MANIVECTA_Vec3 position, float radius, float height, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCone(toVec3(position), radius, height, mass));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

MANIVECTA_BodyId MANIVECTA_World_AddStaticPlane(MANIVECTA_World* world, MANIVECTA_Vec3 normal, float offset) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addStaticPlane(toVec3(normal), offset));
    } catch (...) {
        return MANIVECTA_BodyId{0};
    }
}

void MANIVECTA_World_RemoveBody(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    try {
        reinterpret_cast<World*>(world)->removeBody(toBodyId(body));
    } catch (...) {
        // Ignore errors in C API
    }
}

// Body property access
MANIVECTA_Vec3 MANIVECTA_Body_GetPosition(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).position);
}

MANIVECTA_Quat MANIVECTA_Body_GetOrientation(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    return fromQuat(reinterpret_cast<World*>(world)->body(toBodyId(body)).orientation);
}

MANIVECTA_Vec3 MANIVECTA_Body_GetVelocity(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).velocity);
}

MANIVECTA_Vec3 MANIVECTA_Body_GetAngularVelocity(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).angularVelocity);
}

void MANIVECTA_Body_SetPosition(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 position) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).position = toVec3(position);
}

void MANIVECTA_Body_SetOrientation(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Quat orientation) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).orientation = toQuat(orientation);
}

void MANIVECTA_Body_SetVelocity(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 velocity) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).velocity = toVec3(velocity);
}

void MANIVECTA_Body_SetAngularVelocity(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 angularVelocity) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).angularVelocity = toVec3(angularVelocity);
}

void MANIVECTA_Body_ApplyForce(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 force) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).force += toVec3(force);
}

void MANIVECTA_Body_ApplyTorque(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 torque) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).torque += toVec3(torque);
}

void MANIVECTA_Body_ApplyImpulse(MANIVECTA_World* world, MANIVECTA_BodyId body, MANIVECTA_Vec3 impulse) {
    Body& b = reinterpret_cast<World*>(world)->body(toBodyId(body));
    b.velocity += toVec3(impulse) * b.invMass;
}

float MANIVECTA_Body_GetMass(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    float invMass = reinterpret_cast<World*>(world)->body(toBodyId(body)).invMass;
    return invMass > 0.0f ? 1.0f / invMass : 0.0f;
}

void MANIVECTA_Body_SetMass(MANIVECTA_World* world, MANIVECTA_BodyId body, float mass) {
    try {
        Body& b = reinterpret_cast<World*>(world)->body(toBodyId(body));
        b.invMass = mass > 0.0f ? 1.0f / mass : 0.0f;
        // Note: inertia is not refreshed here - use setMassProperties for full control
    } catch (...) {
        // Ignore errors in C API
    }
}

MANIVECTA_ShapeType MANIVECTA_Body_GetShapeType(MANIVECTA_World* world, MANIVECTA_BodyId body) {
    return static_cast<MANIVECTA_ShapeType>(reinterpret_cast<World*>(world)->body(toBodyId(body)).shape);
}

// Queries
MANIVECTA_RayHit MANIVECTA_World_Raycast(MANIVECTA_World* world, MANIVECTA_Vec3 origin, MANIVECTA_Vec3 direction, float maxDistance) {
    RayHit hit = reinterpret_cast<World*>(world)->rayCast(toVec3(origin), toVec3(direction), maxDistance);
    MANIVECTA_RayHit result;
    result.hit = hit.hit;
    result.body = fromBodyId(hit.body);
    result.distance = hit.t;
    result.point = fromVec3(hit.point);
    result.normal = fromVec3(hit.normal);
    return result;
}

// Joints
MANIVECTA_JointId MANIVECTA_World_AddBallJoint(MANIVECTA_World* world, MANIVECTA_BodyId bodyA, MANIVECTA_BodyId bodyB, MANIVECTA_Vec3 anchor) {
    return fromJointId(reinterpret_cast<World*>(world)->addBallJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchor)));
}

MANIVECTA_JointId MANIVECTA_World_AddHingeJoint(MANIVECTA_World* world, MANIVECTA_BodyId bodyA, MANIVECTA_BodyId bodyB, MANIVECTA_Vec3 anchor, MANIVECTA_Vec3 axis) {
    return fromJointId(reinterpret_cast<World*>(world)->addHingeJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchor), toVec3(axis)));
}

MANIVECTA_JointId MANIVECTA_World_AddDistanceJoint(MANIVECTA_World* world, MANIVECTA_BodyId bodyA, MANIVECTA_BodyId bodyB, MANIVECTA_Vec3 anchorA, MANIVECTA_Vec3 anchorB) {
    return fromJointId(reinterpret_cast<World*>(world)->addDistanceJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchorA), toVec3(anchorB)));
}

MANIVECTA_JointId MANIVECTA_World_AddMotorJoint(MANIVECTA_World* world, MANIVECTA_BodyId bodyA, MANIVECTA_BodyId bodyB, MANIVECTA_Vec3 anchorA, MANIVECTA_Vec3 anchorB, float maxForce, float maxTorque) {
    return fromJointId(reinterpret_cast<World*>(world)->addMotorJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchorA), toVec3(anchorB), maxForce, maxTorque));
}

void MANIVECTA_World_RemoveJoint(MANIVECTA_World* world, MANIVECTA_JointId joint) {
    reinterpret_cast<World*>(world)->removeJoint(toJointId(joint));
}

// Explosion effect
void MANIVECTA_World_Explode(MANIVECTA_World* world, MANIVECTA_Vec3 origin, float radius, float impulse) {
    reinterpret_cast<World*>(world)->explode(toVec3(origin), radius, impulse);
}

// Recording/Replay
MANIVECTA_ReplayRecording* MANIVECTA_ReplayRecording_Create(void) {
    try {
        ReplayRecording* r = new ReplayRecording();
        return reinterpret_cast<MANIVECTA_ReplayRecording*>(r);
    } catch (...) {
        return nullptr;
    }
}

void MANIVECTA_ReplayRecording_Destroy(MANIVECTA_ReplayRecording* recording) {
    delete reinterpret_cast<ReplayRecording*>(recording);
}

void MANIVECTA_ReplayRecording_Begin(MANIVECTA_ReplayRecording* recording, MANIVECTA_World* world, float dt) {
    beginReplay(*reinterpret_cast<ReplayRecording*>(recording), *reinterpret_cast<World*>(world), dt);
}

void MANIVECTA_ReplayRecording_RecordFrame(MANIVECTA_ReplayRecording* recording, MANIVECTA_World* world) {
    recordReplayFrame(*reinterpret_cast<ReplayRecording*>(recording), *reinterpret_cast<World*>(world));
}

uint64_t MANIVECTA_ReplayRecording_Verify(MANIVECTA_ReplayRecording* recording, float positionTolerance, float velocityTolerance) {
    return verifyReplay(*reinterpret_cast<ReplayRecording*>(recording), positionTolerance, velocityTolerance);
}
