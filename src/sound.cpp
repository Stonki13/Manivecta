#include "manivecta/sound.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace manivecta {

namespace {
constexpr float kPi = 3.14159265358979323846f;
}

// --- Material profile factories ---

ModalProfile metalProfile() {
    ModalProfile p;
    p.modeCount = 8;
    p.roughness = 0.15f;
    p.resonance = 1.4f;
    // Metallic: high-frequency inharmonic partials, long ring.
    p.modes[0] = {520.0f, 0.008f, 1.0f};
    p.modes[1] = {1140.0f, 0.010f, 0.7f};
    p.modes[2] = {1870.0f, 0.012f, 0.5f};
    p.modes[3] = {2650.0f, 0.015f, 0.35f};
    p.modes[4] = {3500.0f, 0.018f, 0.25f};
    p.modes[5] = {4400.0f, 0.022f, 0.18f};
    p.modes[6] = {5500.0f, 0.028f, 0.12f};
    p.modes[7] = {6800.0f, 0.035f, 0.08f};
    return p;
}

ModalProfile woodProfile() {
    ModalProfile p;
    p.modeCount = 6;
    p.roughness = 0.45f;
    p.resonance = 0.9f;
    // Wood: warm, low-frequency, fast decay.
    p.modes[0] = {180.0f, 0.035f, 1.0f};
    p.modes[1] = {340.0f, 0.040f, 0.6f};
    p.modes[2] = {520.0f, 0.050f, 0.4f};
    p.modes[3] = {780.0f, 0.060f, 0.25f};
    p.modes[4] = {1100.0f, 0.075f, 0.15f};
    p.modes[5] = {1500.0f, 0.090f, 0.08f};
    return p;
}

ModalProfile stoneProfile() {
    ModalProfile p;
    p.modeCount = 5;
    p.roughness = 0.7f;
    p.resonance = 0.6f;
    // Stone: dull thud, very fast decay, low frequencies.
    p.modes[0] = {120.0f, 0.060f, 1.0f};
    p.modes[1] = {250.0f, 0.070f, 0.5f};
    p.modes[2] = {420.0f, 0.085f, 0.3f};
    p.modes[3] = {650.0f, 0.100f, 0.15f};
    p.modes[4] = {950.0f, 0.120f, 0.08f};
    return p;
}

ModalProfile plasticProfile() {
    ModalProfile p;
    p.modeCount = 5;
    p.roughness = 0.3f;
    p.resonance = 0.8f;
    // Plastic: mid-frequency, moderate decay, slightly hollow.
    p.modes[0] = {350.0f, 0.030f, 1.0f};
    p.modes[1] = {680.0f, 0.035f, 0.6f};
    p.modes[2] = {1050.0f, 0.045f, 0.4f};
    p.modes[3] = {1500.0f, 0.055f, 0.25f};
    p.modes[4] = {2100.0f, 0.070f, 0.12f};
    return p;
}

ModalProfile rubberProfile() {
    ModalProfile p;
    p.modeCount = 3;
    p.roughness = 0.8f;
    p.resonance = 0.3f;
    // Rubber: very low, very fast decay, almost no ring.
    p.modes[0] = {90.0f, 0.100f, 1.0f};
    p.modes[1] = {180.0f, 0.120f, 0.4f};
    p.modes[2] = {300.0f, 0.150f, 0.15f};
    return p;
}

ModalProfile glassProfile() {
    ModalProfile p;
    p.modeCount = 7;
    p.roughness = 0.05f;
    p.resonance = 1.6f;
    // Glass: high-pitched, very long ring, clear harmonics.
    p.modes[0] = {800.0f, 0.005f, 1.0f};
    p.modes[1] = {1600.0f, 0.006f, 0.8f};
    p.modes[2] = {2400.0f, 0.007f, 0.6f};
    p.modes[3] = {3200.0f, 0.009f, 0.45f};
    p.modes[4] = {4200.0f, 0.011f, 0.3f};
    p.modes[5] = {5400.0f, 0.014f, 0.2f};
    p.modes[6] = {7000.0f, 0.018f, 0.1f};
    return p;
}

// --- PhysicsAudio implementation ---

PhysicsAudio::PhysicsAudio(uint32_t sampleRate, size_t maxVoices)
    : sampleRate_(sampleRate), voices_(maxVoices) {
    materialProfiles_[static_cast<size_t>(SoundMaterial::Metal)] = metalProfile();
    materialProfiles_[static_cast<size_t>(SoundMaterial::Wood)] = woodProfile();
    materialProfiles_[static_cast<size_t>(SoundMaterial::Stone)] = stoneProfile();
    materialProfiles_[static_cast<size_t>(SoundMaterial::Plastic)] = plasticProfile();
    materialProfiles_[static_cast<size_t>(SoundMaterial::Rubber)] = rubberProfile();
    materialProfiles_[static_cast<size_t>(SoundMaterial::Glass)] = glassProfile();
}

void PhysicsAudio::setMaterial(SoundMaterial mat, const ModalProfile& profile) {
    materialProfiles_[static_cast<size_t>(mat)] = profile;
}

void PhysicsAudio::setBodyProfile(BodyId body, const ModalProfile& profile) {
    for (auto& [id, p] : bodyProfiles_) {
        if (id == body) { p = profile; return; }
    }
    bodyProfiles_.push_back({body, profile});
}

const ModalProfile& PhysicsAudio::profileFor(BodyId body) const {
    for (const auto& [id, p] : bodyProfiles_)
        if (id == body) return p;
    return materialProfiles_[0]; // default: metal
}

void PhysicsAudio::exciteVoice(BodyId body, float energy, const ModalProfile& profile) {
    // Find a free voice or steal the oldest.
    SoundVoice* slot = nullptr;
    for (auto& v : voices_) {
        if (!v.active) { slot = &v; break; }
    }
    if (!slot) {
        // Steal the oldest voice.
        float oldest = 0.0f;
        for (auto& v : voices_) {
            if (v.age > oldest) { oldest = v.age; slot = &v; }
        }
    }
    if (!slot) return;

    slot->body = body;
    slot->active = true;
    slot->age = 0.0f;
    slot->modeCount = profile.modeCount;
    slot->maxAge = 3.0f / std::max(0.001f, profile.modes[0].damping);

    // Excite each mode proportional to impact energy and mode gain.
    const float excitation = std::sqrt(std::max(0.0f, energy)) * profile.resonance;
    for (uint8_t i = 0; i < profile.modeCount; ++i) {
        slot->phase[i] = 0.0f;
        slot->amplitude[i] = excitation * profile.modes[i].gain;
    }
}

void PhysicsAudio::processContacts(const std::vector<ContactEvent>& events,
                                   const World& world) {
    for (const ContactEvent& ev : events) {
        if (ev.type != ContactEventType::Begin) continue;
        if (ev.impulse < 0.5f) continue; // ignore gentle contacts

        // Impact energy: 0.5 * m_eff * v_rel².
        // Approximate from impulse: E ≈ impulse² / (2 * m_eff).
        // Use impulse directly as a proxy for perceived loudness.
        const float energy = ev.impulse * ev.impulse * 0.001f;

        // Excite the body that was hit (body a).
        const ModalProfile& profile = profileFor(ev.a);
        exciteVoice(ev.a, energy, profile);

        // Also excite body b if it's dynamic.
        if (world.body(ev.b).isDynamic()) {
            const ModalProfile& profileB = profileFor(ev.b);
            exciteVoice(ev.b, energy * 0.5f, profileB);
        }
    }
}

size_t PhysicsAudio::render(float* out, size_t maxSamples) {
    std::memset(out, 0, maxSamples * sizeof(float));
    const float dt = 1.0f / static_cast<float>(sampleRate_);

    for (auto& voice : voices_) {
        if (!voice.active) continue;

        for (size_t s = 0; s < maxSamples; ++s) {
            float sample = 0.0f;
            for (uint8_t m = 0; m < voice.modeCount; ++m) {
                if (voice.amplitude[m] < 1e-6f) continue;
                // Damped sinusoid: A * sin(2π f t) * exp(-d * t)
                sample += voice.amplitude[m] *
                          std::sin(voice.phase[m]);
                // Advance phase.
                const ModalProfile& prof = profileFor(voice.body);
                voice.phase[m] += 2.0f * kPi * prof.modes[m].frequency * dt;
                // Exponential decay.
                voice.amplitude[m] *= std::exp(-prof.modes[m].damping * dt * 60.0f);
            }
            out[s] += sample * volume_;
            voice.age += dt;
        }

        // Deactivate expired voices.
        if (voice.age > voice.maxAge) voice.active = false;
    }

    // Soft clamp to [-1, 1].
    for (size_t s = 0; s < maxSamples; ++s)
        out[s] = std::clamp(out[s], -1.0f, 1.0f);

    return maxSamples;
}

size_t PhysicsAudio::activeVoiceCount() const {
    size_t count = 0;
    for (const auto& v : voices_)
        if (v.active) ++count;
    return count;
}

} // namespace manivecta
