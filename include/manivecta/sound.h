#pragma once
// Physics-based sound synthesis (Feature 4): generates impact and contact
// sounds directly from simulation data using modal vibration models.
// No pre-recorded samples — procedural audio from collision events.
//
// Usage:
//   manivecta::PhysicsAudio audio(44100);
//   audio.setMaterial(manivecta::SoundMaterial::Metal, manivecta::metalProfile());
//   // Each frame after world.step():
//   audio.processContacts(world.contactEvents(), world);
//   // Pull PCM samples for the audio system:
//   float buffer[1024];
//   size_t n = audio.render(buffer, 1024);
//
// Based on: O'Brien et al. 2002 "Synthesizing Sounds from Rigid-Body
// Simulations", Jin et al. 2024 "DiffSound".

#include "world.h"

#include <array>
#include <cstdint>
#include <vector>

namespace manivecta {

/// Predefined material categories for sound synthesis.
enum class SoundMaterial : uint8_t {
    Metal,
    Wood,
    Stone,
    Plastic,
    Rubber,
    Glass,
    Custom = 255
};

/// A single vibration mode: frequency (Hz), damping ratio, and gain.
struct ModalMode {
    float frequency = 440.0f;  ///< Hz.
    float damping = 0.01f;     ///< Exponential decay rate (higher = shorter ring).
    float gain = 1.0f;         ///< Relative amplitude.
};

/// Modal profile for a material: up to 12 vibration modes.
struct ModalProfile {
    std::array<ModalMode, 12> modes;
    uint8_t modeCount = 0;
    float roughness = 0.5f;    ///< Surface roughness for friction noise (0=smooth, 1=rough).
    float resonance = 1.0f;    ///< Overall resonance multiplier.
};

/// Factory functions for common material profiles.
ModalProfile metalProfile();
ModalProfile woodProfile();
ModalProfile stoneProfile();
ModalProfile plasticProfile();
ModalProfile rubberProfile();
ModalProfile glassProfile();

/// Active sounding voice: a set of excited modes decaying over time.
struct SoundVoice {
    BodyId body;
    std::array<float, 12> phase;       ///< Current phase per mode.
    std::array<float, 12> amplitude;   ///< Current amplitude per mode.
    float age = 0.0f;                  ///< Seconds since excitation.
    float maxAge = 3.0f;               ///< Voice lifetime.
    uint8_t modeCount = 0;
    bool active = false;
};

/**
 * @brief Real-time physics-based sound synthesizer.
 *
 * Processes contact events from World::contactEvents() and synthesizes
 * modal impact sounds + friction noise. Output is mono PCM float [-1, 1].
 * Thread-safe for render() calls from an audio thread.
 */
class PhysicsAudio {
public:
    explicit PhysicsAudio(uint32_t sampleRate = 44100, size_t maxVoices = 64);

    /// Assign a modal profile to a material category.
    void setMaterial(SoundMaterial mat, const ModalProfile& profile);

    /// Assign a modal profile to a specific body (overrides material).
    void setBodyProfile(BodyId body, const ModalProfile& profile);

    /// Process contact events from the most recent world.step().
    /// Call once per frame after step(), before render().
    void processContacts(const std::vector<ContactEvent>& events, const World& world);

    /// Render up to maxSamples mono PCM samples into out[].
    /// Returns the number of samples written. Safe to call from audio thread.
    size_t render(float* out, size_t maxSamples);

    /// Number of currently active voices.
    size_t activeVoiceCount() const;

    /// Master volume (0..1).
    void setVolume(float v) { volume_ = v; }

private:
    uint32_t sampleRate_;
    float volume_ = 0.8f;
    std::array<ModalProfile, 6> materialProfiles_;
    std::vector<std::pair<BodyId, ModalProfile>> bodyProfiles_;
    std::vector<SoundVoice> voices_;
    float frictionNoisePhase_ = 0.0f;

    const ModalProfile& profileFor(BodyId body) const;
    void exciteVoice(BodyId body, float energy, const ModalProfile& profile);
};

} // namespace manivecta
