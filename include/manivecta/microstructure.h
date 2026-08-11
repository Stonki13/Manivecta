#pragma once
// Material Micro-Structure (Feature 7): direction-dependent friction from
// surface micro-geometry, plus Archard wear law for evolving surfaces.
//
// Based on: Archard 1953 "Contact and Rubbing of Flat Surfaces",
// Menezes et al. 2006 "Effect of Surface Texture on Friction",
// Bilotto et al. 2026 "Inverse Design of Metainterfaces" (arXiv:2605.11012).
//
// Each material has a micro-structure descriptor: roughness, grain direction,
// and accumulated wear. Friction is direction-dependent: μ(θ) varies with
// the sliding direction relative to the grain. Surfaces wear over time
// (Archard's law), changing friction and optionally the rendering normal map.
//
// Usage:
//   manivecta::MicroStructure wood;
//   wood.roughness = 0.6f;
//   wood.grainDirection = {1, 0, 0};  // wood grain along X
//   wood.grainStrength = 0.4f;        // 40% friction anisotropy
//   // In contact processing:
//   float mu = manivecta::anisotropicFriction(wood, slideDir, baseMu);
//   manivecta::applyWear(wood, normalForce, slideDistance, hardness);

#include "math.h"

#include <algorithm>
#include <cmath>

namespace manivecta {

/// Surface micro-structure descriptor for anisotropic friction and wear.
struct MicroStructure {
    float roughness = 0.3f;         ///< RMS surface height (0=mirror, 1=very rough).
    Vec3 grainDirection{1, 0, 0};   ///< Principal grain/texture direction (normalized).
    float grainStrength = 0.0f;     ///< Anisotropy amount: 0=isotropic, 1=full anisotropy.
    float wearDepth = 0.0f;         ///< Accumulated material removal (meters).
    float correlationLength = 0.01f; ///< Surface feature size (meters).
};

/**
 * @brief Compute direction-dependent friction coefficient.
 *
 * Coulomb friction with anisotropy: μ(θ) = μ_base × (1 - strength × cos²(θ)),
 * where θ is the angle between the sliding direction and the grain.
 * Sliding along the grain has lower friction; across the grain has higher.
 *
 * @param micro  Surface micro-structure.
 * @param slideDir  Unit sliding direction in the contact tangent plane.
 * @param baseMu  Isotropic base friction coefficient.
 * @return Direction-adjusted friction coefficient.
 */
inline float anisotropicFriction(const MicroStructure& micro, Vec3 slideDir, float baseMu) {
    if (micro.grainStrength < 0.001f) return baseMu;

    const Vec3 grain = normalize(micro.grainDirection);
    const float cosTheta = std::fabs(dot(normalize(slideDir), grain));
    // cos²θ: 1 when sliding along grain (low friction), 0 across (high).
    const float anisotropy = 1.0f - micro.grainStrength * cosTheta * cosTheta;
    // Roughness adds a small velocity-independent offset.
    const float roughnessFactor = 1.0f + micro.roughness * 0.15f;
    return baseMu * anisotropy * roughnessFactor;
}

/**
 * @brief Apply Archard's wear law to a surface.
 *
 * Material removal: Δh = K × F_n × d / H, where K is the wear coefficient,
 * F_n is normal force, d is sliding distance, and H is hardness.
 * Wear increases roughness and reduces grain strength (polishing effect).
 *
 * @param micro  Surface micro-structure (modified in place).
 * @param normalForce  Contact normal force (N).
 * @param slideDistance  Tangential sliding distance this step (m).
 * @param hardness  Material hardness (Pa). Steel ~2 GPa, wood ~50 MPa.
 * @param wearCoeff  Archard wear coefficient K (dimensionless). Steel ~1e-8, rubber ~1e-6.
 */
inline void applyWear(MicroStructure& micro, float normalForce, float slideDistance,
                      float hardness, float wearCoeff = 1e-8f) {
    if (normalForce < 0.01f || slideDistance < 1e-6f || hardness < 1.0f) return;

    const float deltaH = wearCoeff * normalForce * slideDistance / hardness;
    micro.wearDepth += deltaH;

    // Worn surfaces become smoother (polishing) and lose grain direction.
    const float polishRate = 1.0f / (1.0f + micro.wearDepth * 1000.0f);
    micro.roughness = std::max(0.01f, micro.roughness * polishRate);
    micro.grainStrength *= polishRate;
}

/**
 * @brief Compute the friction force vector with anisotropic friction.
 *
 * Returns the tangential friction force given the normal force magnitude,
 * sliding direction, and micro-structure. The friction cone is elliptical
 * when grainStrength > 0.
 *
 * @param micro  Surface micro-structure.
 * @param normalForceMag  Magnitude of the normal force (N).
 * @param slideDir  Unit sliding direction in the tangent plane.
 * @param baseMu  Isotropic base friction coefficient.
 * @return Friction force vector (opposing slide direction).
 */
inline Vec3 anisotropicFrictionForce(const MicroStructure& micro, float normalForceMag,
                                     Vec3 slideDir, float baseMu) {
    const float mu = anisotropicFriction(micro, slideDir, baseMu);
    return -slideDir * (mu * normalForceMag);
}

} // namespace manivecta
