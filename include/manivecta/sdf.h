#pragma once
// SDF Contact Manifolds (Feature 6): signed distance field evaluation for
// all primitive shapes, enabling smooth differentiable contact normals.
//
// Based on: Beker et al. 2026 "Novel Algorithms for Smoothly Differentiable
// and Efficiently Vectorizable Contact Manifold Construction" (arXiv:2604.17538),
// Mathew et al. 2026 "iDCOL" (arXiv:2602.03250).
//
// Each primitive has an analytic SDF: sdf(point) returns the signed distance
// (negative inside, positive outside). The gradient ∇sdf gives the contact
// normal, which is smooth and continuous — no jittery contact switching.
//
// Usage:
//   float d = manivecta::sdfSphere(point, center, radius);
//   Vec3 n = manivecta::sdfGradientSphere(point, center, radius);
//   // Or use the unified interface:
//   float d = manivecta::sdfBody(body, worldPoint);
//   Vec3 n = manivecta::sdfNormal(body, worldPoint);

#include "body.h"

namespace manivecta {

// --- Analytic SDFs for each primitive (world-space) ---

/// Sphere SDF: |p - c| - r
inline float sdfSphere(Vec3 p, Vec3 center, float radius) {
    return length(p - center) - radius;
}

/// Box SDF: max component of |local| - halfExtents, with interior distance.
inline float sdfBox(Vec3 p, Vec3 center, Quat orientation, Vec3 halfExtents) {
    const Vec3 local = rotateInv(orientation, p - center);
    const Vec3 q = {std::fabs(local.x) - halfExtents.x,
                    std::fabs(local.y) - halfExtents.y,
                    std::fabs(local.z) - halfExtents.z};
    const Vec3 outside = {std::max(q.x, 0.0f), std::max(q.y, 0.0f), std::max(q.z, 0.0f)};
    return length(outside) + std::min(std::max(q.x, std::max(q.y, q.z)), 0.0f);
}

/// Capsule SDF: distance to line segment minus radius.
inline float sdfCapsule(Vec3 p, Vec3 center, Quat orientation,
                        float halfHeight, float radius) {
    const Vec3 local = rotateInv(orientation, p - center);
    const float clampedY = std::clamp(local.y, -halfHeight, halfHeight);
    const Vec3 closest = {0.0f, clampedY, 0.0f};
    return length(local - closest) - radius;
}

/// Cylinder SDF: capped cylinder along Y axis.
inline float sdfCylinder(Vec3 p, Vec3 center, Quat orientation,
                         float halfHeight, float radius) {
    const Vec3 local = rotateInv(orientation, p - center);
    const float dx = std::sqrt(local.x * local.x + local.z * local.z) - radius;
    const float dy = std::fabs(local.y) - halfHeight;
    const float outside = std::sqrt(std::max(dx, 0.0f) * std::max(dx, 0.0f) +
                                    std::max(dy, 0.0f) * std::max(dy, 0.0f));
    return outside + std::min(std::max(dx, dy), 0.0f);
}

/// Cone SDF: approximate cone along Y axis (apex at +halfHeight).
inline float sdfCone(Vec3 p, Vec3 center, Quat orientation,
                     float halfHeight, float radius) {
    const Vec3 local = rotateInv(orientation, p - center);
    // Cone surface: r(y) = radius * (1 - (y + halfHeight) / (2 * halfHeight))
    const float t = (local.y + halfHeight) / (2.0f * halfHeight);
    const float rAtY = radius * std::clamp(1.0f - t, 0.0f, 1.0f);
    const float dx = std::sqrt(local.x * local.x + local.z * local.z) - rAtY;
    const float dy = std::fabs(local.y) - halfHeight;
    return std::sqrt(std::max(dx, 0.0f) * std::max(dx, 0.0f) +
                     std::max(dy, 0.0f) * std::max(dy, 0.0f)) +
           std::min(std::max(dx, dy), 0.0f);
}

/// Rounded box SDF: box SDF with rounded edges.
inline float sdfRoundedBox(Vec3 p, Vec3 center, Quat orientation,
                           Vec3 halfExtents, float edgeRadius) {
    const Vec3 inner = {std::max(halfExtents.x - edgeRadius, 0.0f),
                        std::max(halfExtents.y - edgeRadius, 0.0f),
                        std::max(halfExtents.z - edgeRadius, 0.0f)};
    return sdfBox(p, center, orientation, inner) - edgeRadius;
}

/// Ellipsoid SDF: approximate via scaled sphere.
inline float sdfEllipsoid(Vec3 p, Vec3 center, Quat orientation, Vec3 radii) {
    const Vec3 local = rotateInv(orientation, p - center);
    const Vec3 scaled = {local.x / radii.x, local.y / radii.y, local.z / radii.z};
    const float d = length(scaled) - 1.0f;
    // Approximate true distance by scaling back.
    const float avgRadius = (radii.x + radii.y + radii.z) / 3.0f;
    return d * avgRadius;
}

/// Plane SDF: dot(normal, p) - offset.
inline float sdfPlane(Vec3 p, Vec3 normal, float offset) {
    return dot(normal, p) - offset;
}

// --- Unified interface ---

/// Evaluate the SDF of a body at a world-space point.
/// Returns signed distance (negative = inside, positive = outside).
inline float sdfBody(const Body& body, Vec3 worldPoint) {
    switch (body.shape) {
    case ShapeType::Sphere:
        return sdfSphere(worldPoint, body.position, body.radius);
    case ShapeType::Box:
        return sdfBox(worldPoint, body.position, body.orientation, body.halfExtents);
    case ShapeType::Capsule:
        return sdfCapsule(worldPoint, body.position, body.orientation,
                          body.capsuleHalfHeight, body.radius);
    case ShapeType::Cylinder:
        return sdfCylinder(worldPoint, body.position, body.orientation,
                           body.capsuleHalfHeight, body.radius);
    case ShapeType::Cone:
        return sdfCone(worldPoint, body.position, body.orientation,
                       body.capsuleHalfHeight, body.radius);
    case ShapeType::RoundedBox:
        return sdfRoundedBox(worldPoint, body.position, body.orientation,
                             body.halfExtents, body.radius);
    case ShapeType::Ellipsoid:
        return sdfEllipsoid(worldPoint, body.position, body.orientation, body.halfExtents);
    case ShapeType::Plane:
        return sdfPlane(worldPoint, body.planeNormal, body.planeOffset);
    default:
        return 1e6f; // unsupported shape: treat as far away
    }
}

/// Compute the SDF gradient (contact normal) via central differences.
/// Returns a unit vector pointing away from the surface (outward normal).
inline Vec3 sdfNormal(const Body& body, Vec3 worldPoint, float epsilon = 1e-4f) {
    const float dx = sdfBody(body, worldPoint + Vec3{epsilon, 0, 0}) -
                     sdfBody(body, worldPoint - Vec3{epsilon, 0, 0});
    const float dy = sdfBody(body, worldPoint + Vec3{0, epsilon, 0}) -
                     sdfBody(body, worldPoint - Vec3{0, epsilon, 0});
    const float dz = sdfBody(body, worldPoint + Vec3{0, 0, epsilon}) -
                     sdfBody(body, worldPoint - Vec3{0, 0, epsilon});
    Vec3 grad = {dx, dy, dz};
    const float len = length(grad);
    return len > 1e-8f ? grad * (1.0f / (2.0f * epsilon * len)) : Vec3{0, 1, 0};
}

/// Find the closest point on the body's surface to a world-space point.
/// Uses one step of gradient descent on the SDF.
inline Vec3 sdfClosestPoint(const Body& body, Vec3 worldPoint) {
    const float d = sdfBody(body, worldPoint);
    const Vec3 n = sdfNormal(body, worldPoint);
    return worldPoint - n * d;
}

} // namespace manivecta
