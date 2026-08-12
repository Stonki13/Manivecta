#pragma once
// Raycast vehicle (roadmap 12): the chassis is a regular dynamic Body; each
// wheel is a virtual suspension that raycasts to the ground, applies
// spring/damper force at the hub, and slip-based tire forces at the contact.
// Call Step(dt) each frame BEFORE World::step so the forces enter that step.
#include "world.h"

#include <array>
#include <vector>

namespace manivecta {

enum class DrivetrainType : uint8_t { RWD, FWD, AWD };

/// Differential model for torque distribution between driven wheels on an axle.
enum class DifferentialType : uint8_t {
    Open,        ///< Equal torque to both wheels; slipping wheel spins freely.
    LimitedSlip, ///< Torque-bias differential; redirects torque to the grippier wheel.
    Locked       ///< Both wheels forced to the same spin velocity.
};

struct DifferentialConfig {
    DifferentialType type = DifferentialType::Open;
    float biasRatio = 3.0f;      ///< LSD: max torque bias toward the grippier wheel.
    float preloadTorque = 50.0f; ///< LSD: minimum locking torque (N·m).
};

struct VehicleConfig {
    float chassisMass = 900.0f;
    Vec3 chassisHalfExtents{0.9f, 0.35f, 1.9f}; // x width, y height, z length
    DrivetrainType drivetrain = DrivetrainType::RWD;

    // Engine (MX-5 ND 1.5L class).
    float engineMaxTorque = 150.0f;   // N·m at the crank
    float engineMaxRPM = 7000.0f;
    float engineIdleRPM = 900.0f;
    float enginePeakRPM = 5000.0f;    ///< RPM where max torque is produced.
    float engineBrakingTorque = 40.0f; ///< N·m of compression braking at zero throttle.
    std::array<float, 6> gearRatios{3.76f, 2.27f, 1.65f, 1.26f, 1.00f, 0.84f};
    float finalDriveRatio = 3.58f;
    float shiftUpRPM = 6500.0f;
    float shiftDownRPM = 2500.0f;
    float drivetrainEfficiency = 0.88f; ///< Gearbox + diff + CV joint losses.
    DifferentialConfig differential;

    // Anti-roll bars: separate front/rear stiffness controls the
    // understeer/oversteer balance (stiffer front → more understeer).
    bool enableAntiRoll = true;
    float antiRollStiffnessFront = 6100.0f; ///< N per meter of compression difference.
    float antiRollStiffnessRear = 3000.0f;
    float antiRollStiffness = 6100.0f; ///< Fallback for non-pair wheels.

    // Suspension ride frequency and damping, used by AddDefaultWheels to
    // derive per-wheel spring/damper from the sprung corner mass:
    //   k = m_corner * (2*pi*f)^2
    // Sports cars: 2.0-2.5 Hz front, 2.2-2.8 Hz rear (Gillespie Table 5-1).
    // Damping is asymmetric: compression (bump) is lighter than rebound,
    // matching real monotube dampers (Bosch Chassis Handbook).
    float suspensionFrequencyFrontHz = 2.1f;
    float suspensionFrequencyRearHz = 2.3f;
    float suspensionFrequencyHz = 2.1f; ///< Fallback for AddWheel.
    float compressionDampingRatio = 0.35f; ///< ζ in bump (compression).
    float reboundDampingRatio = 0.55f;     ///< ζ in rebound (extension).
    float suspensionDampingRatio = 0.45f;  ///< Legacy symmetric fallback.

    // Roll-center model: lateral force application height.
    float lateralRollCenterFactor = 0.55f;

    // Steering (Gillespie §6.1, Bosch §Steering Systems).
    float steeringRatio = 16.0f;       ///< Steering-wheel to road-wheel ratio.
    float maxSteerAngle = 0.576f;      ///< Max road-wheel angle (rad, ~33°).
    float speedSteerReduction = 0.55f; ///< Fraction of steer lost at high speed.
    float speedSteerRefSpeed = 25.0f;  ///< m/s where reduction is ~50%.
    float ackermannFactor = 0.7f;      ///< 0 = parallel steer, 1 = full Ackermann.

    // Braking (Gillespie §7.5).
    float brakeBiasFront = 0.65f;      ///< Fraction of total brake torque to front axle.
    float brakeTorqueFront = 1800.0f;  ///< Max brake torque per front wheel (N·m).
    float brakeTorqueRear = 1000.0f;   ///< Max brake torque per rear wheel (N·m).

    // Aerodynamics (Hucho, Aerodynamics of Road Vehicles).
    float dragCoefficient = 0.35f;     ///< C_d.
    float frontalArea = 1.70f;         ///< m².
    float liftCoefficient = 0.15f;     ///< C_L (positive = lift, negative = downforce).

    // Rolling resistance (Bosch Table: 0.010-0.015 for street tires).
    float rollingResistanceCoeff = 0.012f;

    // Tire model.
    float defaultTireFriction = 1.1f;  ///< μ_peak for dry asphalt sports tire.
    float tireSlidingFriction = 0.85f; ///< μ_slide (post-peak, locked-wheel).
    float tireLoadSensitivity = 0.12f; ///< μ loss exponent: μ(Fz) ∝ Fz^(-exp).
    float peakSlipAngle = 0.105f;      ///< rad (~6°) where lateral force peaks.
    float peakSlipRatio = 0.12f;       ///< Longitudinal slip ratio at peak force.
};

struct WheelConfig {
    Vec3 localPosition{};                 // hub position in chassis frame
    Vec3 direction{0.0f, -1.0f, 0.0f};    // suspension travel, chassis frame
    float radius = 0.29f;
    float suspensionRestLength = 0.35f;
    float suspensionStiffness = 20000.0f; // N/m (wheel rate)
    float suspensionDamping = 1800.0f;    // N·s/m (rebound; compression derived)
    float compressionDamping = 1000.0f;   // N·s/m (bump)
    float suspensionCompression = 0.10f;  // max travel above rest (m)
    float suspensionExtension = 0.10f;    // max travel below rest (m)
    float lateralFriction = 1.1f;
    float longitudinalFriction = 1.1f;
    bool steerable = false;
    bool driven = false;
    bool handbrake = false;
    bool isFront = false; ///< Used for brake bias and Ackermann.
};

// Per-wheel state readable after Step (telemetry / rendering).
struct WheelState {
    bool grounded = false;
    float compression = 0.0f;     // meters above full extension
    float suspensionForce = 0.0f; // N along the suspension axis
    float spinVelocity = 0.0f;    // rad/s about the axle
    float rotation = 0.0f;        // accumulated angle for rendering
    float slipAngle = 0.0f;       ///< Current tire slip angle (rad).
    float slipRatio = 0.0f;       ///< Current longitudinal slip ratio.
    Vec3 contactPoint{};
    Vec3 contactNormal{};
    BodyId contactBody{};
};

class Vehicle {
public:
    Vehicle(World& world, const VehicleConfig& config, Vec3 position);

    void AddDefaultWheels();
    void AddWheel(const WheelConfig& config);

    BodyId chassis() const { return chassis_; }
    size_t wheelCount() const { return wheels_.size(); }
    const WheelState& wheelState(size_t index) const { return states_[index]; }
    const WheelConfig& wheelConfig(size_t index) const { return wheels_[index]; }

    void SetThrottle(float value) { throttle_ = value; }   // 0..1
    void SetBrake(float value) { brake_ = value; }         // 0..1
    void SetSteering(float radians) { steering_ = radians; } // + = left, steering-wheel radians
    void SetHandbrake(float value) { handbrake_ = value; } // 0..1
    float steeringAngle() const { return steering_; }
    int currentGear() const { return gear_; }
    float engineRPM() const { return rpm_; }
    float forwardSpeed() const;

    void Step(float dt);

private:
    World& world_;
    VehicleConfig config_;
    BodyId chassis_;
    std::vector<WheelConfig> wheels_;
    std::vector<WheelState> states_;
    float throttle_ = 0.0f, brake_ = 0.0f, steering_ = 0.0f, handbrake_ = 0.0f;
    int gear_ = 1;
    float rpm_ = 900.0f;
    float shiftCooldown_ = 0.0f;
};

} // namespace manivecta
