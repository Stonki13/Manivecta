#include <manivecta/manivecta_c.h>
#include "manivecta/manivecta.h"
#include <new>

using namespace manivecta;

// Helper conversions
static Vec3 toVec3(manivecta_Vec3 v) { return {v.x, v.y, v.z}; }
static manivecta_Vec3 fromVec3(Vec3 v) { return {v.x, v.y, v.z}; }
static Quat toQuat(manivecta_Quat q) { return {q.x, q.y, q.z, q.w}; }
static manivecta_Quat fromQuat(Quat q) { return {q.x, q.y, q.z, q.w}; }
static BodyId toBodyId(manivecta_BodyId id) { BodyId b; b.value = id; return b; }
static manivecta_BodyId fromBodyId(BodyId id) { return id.value; }
static JointId toJointId(manivecta_JointId id) { JointId j; j.value = id; return j; }
static manivecta_JointId fromJointId(JointId id) { return id.value; }

// World management
manivecta_World* manivecta_World_Create(manivecta_BackendType backend) {
    BackendType b = backend == MANIVECTA_BACKEND_CUDA ? BackendType::Cuda :
                    backend == MANIVECTA_BACKEND_VULKAN ? BackendType::Vulkan :
                    backend == MANIVECTA_BACKEND_CPU ? BackendType::Cpu : BackendType::Auto;
    try {
        World* w = new World(b);
        return reinterpret_cast<manivecta_World*>(w);
    } catch (...) {
        return nullptr;
    }
}

void manivecta_World_Destroy(manivecta_World* world) {
    delete reinterpret_cast<World*>(world);
}

void manivecta_World_Step(manivecta_World* world, float dt) {
    try {
        reinterpret_cast<World*>(world)->step(dt);
    } catch (...) {
        // C API cannot propagate exceptions - swallow them
        // Callers should use the C++ API for error handling
    }
}

void manivecta_World_SetGravity(manivecta_World* world, manivecta_Vec3 gravity) {
    reinterpret_cast<World*>(world)->gravity = toVec3(gravity);
}

void manivecta_World_SetSubsteps(manivecta_World* world, int substeps) {
    reinterpret_cast<World*>(world)->substeps = substeps;
}

// Body creation
manivecta_BodyId manivecta_World_AddSphere(manivecta_World* world, manivecta_Vec3 position, float radius, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addSphere(toVec3(position), radius, mass));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

manivecta_BodyId manivecta_World_AddBox(manivecta_World* world, manivecta_Vec3 position, manivecta_Vec3 halfExtents, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addBox(toVec3(position), toVec3(halfExtents), mass));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

manivecta_BodyId manivecta_World_AddCapsule(manivecta_World* world, manivecta_Vec3 position, float radius, float halfHeight, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCapsule(toVec3(position), radius, halfHeight, mass));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

manivecta_BodyId manivecta_World_AddCylinder(manivecta_World* world, manivecta_Vec3 position, float radius, float halfHeight, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCylinder(toVec3(position), radius, halfHeight, mass));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

manivecta_BodyId manivecta_World_AddCone(manivecta_World* world, manivecta_Vec3 position, float radius, float height, float mass) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addCone(toVec3(position), radius, height, mass));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

manivecta_BodyId manivecta_World_AddStaticPlane(manivecta_World* world, manivecta_Vec3 normal, float offset) {
    try {
        return fromBodyId(reinterpret_cast<World*>(world)->addStaticPlane(toVec3(normal), offset));
    } catch (...) {
        return manivecta_BodyId{0};
    }
}

void manivecta_World_RemoveBody(manivecta_World* world, manivecta_BodyId body) {
    try {
        reinterpret_cast<World*>(world)->removeBody(toBodyId(body));
    } catch (...) {
        // Ignore errors in C API
    }
}

// Body property access
manivecta_Vec3 manivecta_Body_GetPosition(manivecta_World* world, manivecta_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).position);
}

manivecta_Quat manivecta_Body_GetOrientation(manivecta_World* world, manivecta_BodyId body) {
    return fromQuat(reinterpret_cast<World*>(world)->body(toBodyId(body)).orientation);
}

manivecta_Vec3 manivecta_Body_GetVelocity(manivecta_World* world, manivecta_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).velocity);
}

manivecta_Vec3 manivecta_Body_GetAngularVelocity(manivecta_World* world, manivecta_BodyId body) {
    return fromVec3(reinterpret_cast<World*>(world)->body(toBodyId(body)).angularVelocity);
}

void manivecta_Body_SetPosition(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 position) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).position = toVec3(position);
}

void manivecta_Body_SetOrientation(manivecta_World* world, manivecta_BodyId body, manivecta_Quat orientation) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).orientation = toQuat(orientation);
}

void manivecta_Body_SetVelocity(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 velocity) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).velocity = toVec3(velocity);
}

void manivecta_Body_SetAngularVelocity(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 angularVelocity) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).angularVelocity = toVec3(angularVelocity);
}

void manivecta_Body_ApplyForce(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 force) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).force += toVec3(force);
}

void manivecta_Body_ApplyTorque(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 torque) {
    reinterpret_cast<World*>(world)->body(toBodyId(body)).torque += toVec3(torque);
}

void manivecta_Body_ApplyImpulse(manivecta_World* world, manivecta_BodyId body, manivecta_Vec3 impulse) {
    Body& b = reinterpret_cast<World*>(world)->body(toBodyId(body));
    b.velocity += toVec3(impulse) * b.invMass;
}

float manivecta_Body_GetMass(manivecta_World* world, manivecta_BodyId body) {
    float invMass = reinterpret_cast<World*>(world)->body(toBodyId(body)).invMass;
    return invMass > 0.0f ? 1.0f / invMass : 0.0f;
}

void manivecta_Body_SetMass(manivecta_World* world, manivecta_BodyId body, float mass) {
    try {
        Body& b = reinterpret_cast<World*>(world)->body(toBodyId(body));
        b.invMass = mass > 0.0f ? 1.0f / mass : 0.0f;
        // Note: inertia is not refreshed here - use setMassProperties for full control
    } catch (...) {
        // Ignore errors in C API
    }
}

manivecta_ShapeType manivecta_Body_GetShapeType(manivecta_World* world, manivecta_BodyId body) {
    return static_cast<manivecta_ShapeType>(reinterpret_cast<World*>(world)->body(toBodyId(body)).shape);
}

// Queries
manivecta_RayHit manivecta_World_Raycast(manivecta_World* world, manivecta_Vec3 origin, manivecta_Vec3 direction, float maxDistance) {
    RayHit hit = reinterpret_cast<World*>(world)->rayCast(toVec3(origin), toVec3(direction), maxDistance);
    manivecta_RayHit result;
    result.hit = hit.hit;
    result.body = fromBodyId(hit.body);
    result.distance = hit.t;
    result.point = fromVec3(hit.point);
    result.normal = fromVec3(hit.normal);
    return result;
}

// Joints
manivecta_JointId manivecta_World_AddBallJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchor) {
    return fromJointId(reinterpret_cast<World*>(world)->addBallJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchor)));
}

manivecta_JointId manivecta_World_AddHingeJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchor, manivecta_Vec3 axis) {
    return fromJointId(reinterpret_cast<World*>(world)->addHingeJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchor), toVec3(axis)));
}

manivecta_JointId manivecta_World_AddDistanceJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB) {
    return fromJointId(reinterpret_cast<World*>(world)->addDistanceJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchorA), toVec3(anchorB)));
}

manivecta_JointId manivecta_World_AddMotorJoint(manivecta_World* world, manivecta_BodyId bodyA, manivecta_BodyId bodyB, manivecta_Vec3 anchorA, manivecta_Vec3 anchorB, float maxForce, float maxTorque) {
    return fromJointId(reinterpret_cast<World*>(world)->addMotorJoint(toBodyId(bodyA), toBodyId(bodyB), toVec3(anchorA), toVec3(anchorB), maxForce, maxTorque));
}

void manivecta_World_RemoveJoint(manivecta_World* world, manivecta_JointId joint) {
    reinterpret_cast<World*>(world)->removeJoint(toJointId(joint));
}

// Explosion effect
void manivecta_World_Explode(manivecta_World* world, manivecta_Vec3 origin, float radius, float impulse) {
    reinterpret_cast<World*>(world)->explode(toVec3(origin), radius, impulse);
}

// Recording/Replay
manivecta_ReplayRecording* manivecta_ReplayRecording_Create(void) {
    try {
        ReplayRecording* r = new ReplayRecording();
        return reinterpret_cast<manivecta_ReplayRecording*>(r);
    } catch (...) {
        return nullptr;
    }
}

void manivecta_ReplayRecording_Destroy(manivecta_ReplayRecording* recording) {
    delete reinterpret_cast<ReplayRecording*>(recording);
}

void manivecta_ReplayRecording_Begin(manivecta_ReplayRecording* recording, manivecta_World* world, float dt) {
    beginReplay(*reinterpret_cast<ReplayRecording*>(recording), *reinterpret_cast<World*>(world), dt);
}

void manivecta_ReplayRecording_RecordFrame(manivecta_ReplayRecording* recording, manivecta_World* world) {
    recordReplayFrame(*reinterpret_cast<ReplayRecording*>(recording), *reinterpret_cast<World*>(world));
}

uint64_t manivecta_ReplayRecording_Verify(manivecta_ReplayRecording* recording, float positionTolerance, float velocityTolerance) {
    return verifyReplay(*reinterpret_cast<ReplayRecording*>(recording), positionTolerance, velocityTolerance);
}
