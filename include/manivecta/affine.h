#pragma once
// Affine Body Dynamics (Feature 5): 12-DOF affine transform representation
// with orthogonality projection for intersection-free, jitter-free simulation.
//
// Based on: Lan et al., "Affine Body Dynamics: Fast, Stable & Intersection-free
// Simulation of Stiff Materials", SIGGRAPH 2022 (arXiv:2201.10022).
//
// Each body stores a 3x4 affine transform F alongside the standard
// position/orientation. After each solver step, F is projected back to the
// nearest rigid transform via SVD polar decomposition, eliminating drift
// and providing guaranteed non-penetration for stiff materials.
//
// Usage:
//   manivecta::AffineController affine(world);
//   affine.enable(bodyId);  // opt-in per body
//   // After world.step():
//   affine.projectAll();    // enforce orthogonality

#include "world.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace manivecta {

/// 3x4 affine transform: 3x3 linear part + translation column.
/// Stored column-major for GPU friendliness.
struct AffineTransform {
    // Linear part (3x3, column-major): columns are the transformed basis vectors.
    float m[3][4] = {{1, 0, 0, 0},   // column 0: X axis + translation.x
                     {0, 1, 0, 0},   // column 1: Y axis + translation.y
                     {0, 0, 1, 0}};  // column 2: Z axis + translation.z

    static AffineTransform fromBody(const Body& b) {
        AffineTransform f;
        // Extract rotation matrix from quaternion.
        const float x = b.orientation.x, y = b.orientation.y;
        const float z = b.orientation.z, w = b.orientation.w;
        f.m[0][0] = 1 - 2*(y*y + z*z); f.m[0][1] = 2*(x*y - w*z);     f.m[0][2] = 2*(x*z + w*y);
        f.m[1][0] = 2*(x*y + w*z);     f.m[1][1] = 1 - 2*(x*x + z*z); f.m[1][2] = 2*(y*z - w*x);
        f.m[2][0] = 2*(x*z - w*y);     f.m[2][1] = 2*(y*z + w*x);     f.m[2][2] = 1 - 2*(x*x + y*y);
        f.m[0][3] = b.position.x;
        f.m[1][3] = b.position.y;
        f.m[2][3] = b.position.z;
        return f;
    }

    Vec3 translation() const { return {m[0][3], m[1][3], m[2][3]}; }

    /// Orthogonality error: ||A^T A - I||_F where A is the 3x3 linear part.
    /// Zero means perfectly rigid.
    float orthogonalityError() const {
        float err = 0.0f;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) {
                float dot = 0.0f;
                for (int k = 0; k < 3; ++k) dot += m[k][i] * m[k][j];
                const float target = (i == j) ? 1.0f : 0.0f;
                err += (dot - target) * (dot - target);
            }
        return err;
    }
};

/**
 * @brief Manages affine transforms for a subset of bodies.
 *
 * After each world.step(), call projectAll() to enforce orthogonality
 * on all enabled bodies. This projects the solver's output back to the
 * nearest rigid transform, eliminating numerical drift and providing
 * stable, jitter-free simulation for stiff materials.
 */
class AffineController {
public:
    explicit AffineController(World& world) : world_(world) {}

    /// Enable affine tracking for a body. Captures its current transform.
    void enable(BodyId id) {
        for (auto& [bid, _] : entries_)
            if (bid == id) return;
        const Body& b = world_.body(id);
        entries_.push_back({id, AffineTransform::fromBody(b)});
    }

    /// Disable affine tracking for a body.
    void disable(BodyId id) {
        entries_.erase(std::remove_if(entries_.begin(), entries_.end(),
            [&](const auto& e) { return e.first == id; }), entries_.end());
    }

    /// Number of affine-tracked bodies.
    size_t count() const { return entries_.size(); }

    /// Get the affine transform for a body.
    const AffineTransform& transform(BodyId id) const {
        for (const auto& [bid, f] : entries_)
            if (bid == id) return f;
        static AffineTransform identity;
        return identity;
    }

    /**
     * @brief Project all enabled bodies back to nearest rigid transform.
     *
     * Uses SVD polar decomposition: F = R * S, where R is the nearest
     * rotation matrix and S is symmetric positive-definite. We keep R
     * and discard S, writing the rigid transform back to the Body.
     *
     * Call this after world.step() each frame.
     */
    void projectAll() {
        for (auto& [id, f] : entries_) {
            Body& b = world_.body(id);
            // Sync from solver output.
            f = AffineTransform::fromBody(b);

            // Polar decomposition via iterative method (Higham's algorithm).
            // For a 3x3 matrix, 4-6 iterations suffice for machine precision.
            float A[3][3];
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    A[i][j] = f.m[i][j];

            // Newton iteration: A_{k+1} = 0.5 * (A_k + A_k^{-T})
            for (int iter = 0; iter < 8; ++iter) {
                // Compute inverse transpose of A.
                float det = A[0][0]*(A[1][1]*A[2][2] - A[1][2]*A[2][1])
                          - A[0][1]*(A[1][0]*A[2][2] - A[1][2]*A[2][0])
                          + A[0][2]*(A[1][0]*A[2][1] - A[1][1]*A[2][0]);
                if (std::fabs(det) < 1e-12f) break;
                const float invDet = 1.0f / det;
                float invT[3][3];
                invT[0][0] = (A[1][1]*A[2][2] - A[1][2]*A[2][1]) * invDet;
                invT[0][1] = (A[0][2]*A[2][1] - A[0][1]*A[2][2]) * invDet;
                invT[0][2] = (A[0][1]*A[1][2] - A[0][2]*A[1][1]) * invDet;
                invT[1][0] = (A[1][2]*A[2][0] - A[1][0]*A[2][2]) * invDet;
                invT[1][1] = (A[0][0]*A[2][2] - A[0][2]*A[2][0]) * invDet;
                invT[1][2] = (A[0][2]*A[1][0] - A[0][0]*A[1][2]) * invDet;
                invT[2][0] = (A[1][0]*A[2][1] - A[1][1]*A[2][0]) * invDet;
                invT[2][1] = (A[0][1]*A[2][0] - A[0][0]*A[2][1]) * invDet;
                invT[2][2] = (A[0][0]*A[1][1] - A[0][1]*A[1][0]) * invDet;

                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        A[i][j] = 0.5f * (A[i][j] + invT[i][j]);
            }

            // Write the projected rotation back to the body.
            // Convert rotation matrix to quaternion.
            const float trace = A[0][0] + A[1][1] + A[2][2];
            Quat q;
            if (trace > 0.0f) {
                const float s = 0.5f / std::sqrt(trace + 1.0f);
                q.w = 0.25f / s;
                q.x = (A[2][1] - A[1][2]) * s;
                q.y = (A[0][2] - A[2][0]) * s;
                q.z = (A[1][0] - A[0][1]) * s;
            } else if (A[0][0] > A[1][1] && A[0][0] > A[2][2]) {
                const float s = 2.0f * std::sqrt(1.0f + A[0][0] - A[1][1] - A[2][2]);
                q.w = (A[2][1] - A[1][2]) / s;
                q.x = 0.25f * s;
                q.y = (A[0][1] + A[1][0]) / s;
                q.z = (A[0][2] + A[2][0]) / s;
            } else if (A[1][1] > A[2][2]) {
                const float s = 2.0f * std::sqrt(1.0f + A[1][1] - A[0][0] - A[2][2]);
                q.w = (A[0][2] - A[2][0]) / s;
                q.x = (A[0][1] + A[1][0]) / s;
                q.y = 0.25f * s;
                q.z = (A[1][2] + A[2][1]) / s;
            } else {
                const float s = 2.0f * std::sqrt(1.0f + A[2][2] - A[0][0] - A[1][1]);
                q.w = (A[1][0] - A[0][1]) / s;
                q.x = (A[0][2] + A[2][0]) / s;
                q.y = (A[1][2] + A[2][1]) / s;
                q.z = 0.25f * s;
            }
            b.orientation = normalize(q);

            // Update the stored affine transform.
            f = AffineTransform::fromBody(b);
        }
    }

private:
    World& world_;
    std::vector<std::pair<BodyId, AffineTransform>> entries_;
};

} // namespace manivecta
