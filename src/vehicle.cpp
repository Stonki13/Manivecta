#include "manivecta/vehicle.h"

#include <algorithm>
#include <cmath>

namespace manivecta {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kGravity = 9.81f;
constexpr float kAirDensity = 1.225f; // kg/m³ at sea level

// Improved tire slip curve with realistic post-peak behaviour.
// Rise: smooth parabola to peak. Post-peak: gradual decay toward the
// sliding friction ratio (μ_slide/μ_peak ≈ 0.77 for dry asphalt).
// The drop is ~35% from peak to full slide, matching real tire data
// (Pacejka Ch. 4, Milliken Ch. 4).
float slipCurve(float slip, float peakSlip, float slideRatio) {
    const float s = std::fabs(slip) / peakSlip;
    float shape;
    if (s < 1.0f) {
        shape = s * (2.0f - s); // concave rise to 1.0 at s=1
    } else {
        // Post-peak: decay from 1.0 toward slideRatio over s ∈ [1, ~4].
        const float drop = 1.0f - slideRatio;
        shape = slideRatio + drop * std::exp(-1.8f * (s - 1.0f));
    }
    return slip < 0.0f ? -shape : shape;
}

// Tire load sensitivity: μ decreases sub-linearly with increasing load.
// μ(Fz) = μ₀ × (Fz / Fz_ref)^(-exponent), exponent ≈ 0.10-0.15.
// Reference load is one corner at rest (quarter of chassis weight).
float loadAdjustedMu(float baseMu, float load, float refLoad, float exponent) {
    if (load < 1.0f || refLoad < 1.0f) return baseMu;
    return baseMu * std::pow(load / refLoad, -exponent);
}

} // namespace

Vehicle::Vehicle(World& world, const VehicleConfig& config, Vec3 position)
    : world_(world), config_(config) {
    chassis_ = world_.addBox(position, config_.chassisHalfExtents, config_.chassisMass);
    Body& body = world_.body(chassis_);
    body.friction = 0.5f;
    body.restitution = 0.0f;
    body.angularDamping = 0.02f; // minimal; real aero drag is applied in Step
    rpm_ = config_.engineIdleRPM;
}

void Vehicle::AddWheel(const WheelConfig& config) {
    wheels_.push_back(config);
    states_.push_back({});
}

void Vehicle::AddDefaultWheels() {
    const Vec3 half = config_.chassisHalfExtents;
    const float x = half.x * 0.9f;
    const float z = half.z * 0.72f;
    const float y = -half.y * 0.4f;

    // 55/45 front/rear weight distribution (front-mid-engine sports car).
    const float frontFraction = 0.55f;
    const float frontCornerMass = config_.chassisMass * frontFraction * 0.5f;
    const float rearCornerMass = config_.chassisMass * (1.0f - frontFraction) * 0.5f;

    for (int i = 0; i < 4; ++i) {
        WheelConfig wheel;
        const bool front = i < 2;
        const float cornerMass = front ? frontCornerMass : rearCornerMass;
        const float freqHz = front ? config_.suspensionFrequencyFrontHz
                                   : config_.suspensionFrequencyRearHz;

        // Quarter-car spring rate: k = m × (2πf)².
        const float omega = 2.0f * kPi * freqHz;
        const float stiffness = cornerMass * omega * omega;

        // Asymmetric damping: lighter in compression (bump), heavier in
        // rebound. Real monotube dampers: C_comp/C_rebound ≈ 0.6-0.7.
        const float reboundDamping =
            2.0f * config_.reboundDampingRatio * std::sqrt(stiffness * cornerMass);
        const float compressionDamping =
            2.0f * config_.compressionDampingRatio * std::sqrt(stiffness * cornerMass);

        wheel.localPosition = {i % 2 == 0 ? -x : x, y, front ? z : -z};
        wheel.suspensionStiffness = stiffness;
        wheel.suspensionDamping = reboundDamping;
        wheel.compressionDamping = compressionDamping;
        wheel.suspensionRestLength = 0.38f;
        wheel.suspensionCompression = 0.10f;
        wheel.suspensionExtension = 0.10f;
        wheel.lateralFriction = config_.defaultTireFriction;
        wheel.longitudinalFriction = config_.defaultTireFriction;
        wheel.steerable = front;
        wheel.isFront = front;
        wheel.driven = config_.drivetrain == DrivetrainType::AWD ||
                       (config_.drivetrain == DrivetrainType::FWD) == front;
        AddWheel(wheel);
    }
}

float Vehicle::forwardSpeed() const {
    const Body& body = world_.body(chassis_);
    const Vec3 forward = rotate(body.orientation, {0.0f, 0.0f, 1.0f});
    return dot(body.velocity, forward);
}

void Vehicle::Step(float dt) {
    if (wheels_.empty() || dt <= 0.0f) return;
    Body& body = world_.body(chassis_);
    if (throttle_ > 0.0f || brake_ > 0.0f || handbrake_ > 0.0f ||
        std::fabs(steering_) > 1e-3f)
        world_.wake(chassis_);

    const Quat orientation = body.orientation;
    const Vec3 chassisForward = rotate(orientation, {0.0f, 0.0f, 1.0f});
    const float speed = length(body.velocity);
    const float forwardSpeed = dot(body.velocity, chassisForward);

    // --- Aerodynamic drag and lift ---
    // F_drag = ½ρ C_d A v², opposing velocity.
    // F_lift = ½ρ C_L A v², along world up (positive C_L = lift).
    {
        const float v2 = speed * speed;
        const float dragMag = 0.5f * kAirDensity * config_.dragCoefficient *
                              config_.frontalArea * v2;
        if (speed > 0.1f)
            world_.addForce(chassis_, -normalize(body.velocity) * dragMag);
        const float liftMag = 0.5f * kAirDensity * config_.liftCoefficient *
                              config_.frontalArea * v2;
        world_.addForce(chassis_, {0.0f, -liftMag, 0.0f}); // negative = downforce
    }

    // --- Steering: ratio, speed reduction, Ackermann ---
    // Road-wheel angle = steering-wheel input / steering ratio, reduced at speed.
    const float speedFactor = 1.0f / (1.0f + config_.speedSteerReduction *
        (forwardSpeed * forwardSpeed) /
        (config_.speedSteerRefSpeed * config_.speedSteerRefSpeed));
    const float baseSteer = std::clamp(
        steering_ / config_.steeringRatio * speedFactor,
        -config_.maxSteerAngle, config_.maxSteerAngle);

    // Wheelbase and track for Ackermann geometry.
    float wheelbase = 2.0f * config_.chassisHalfExtents.z * 0.72f;
    float trackWidth = 2.0f * config_.chassisHalfExtents.x * 0.9f;

    // --- Drivetrain ---
    int drivenCount = 0;
    for (const WheelConfig& wheel : wheels_)
        if (wheel.driven) ++drivenCount;
    const float gearRatio =
        config_.gearRatios[static_cast<size_t>(
            std::clamp(gear_, 1, (int)config_.gearRatios.size()) - 1)];
    const float totalRatio = gearRatio * config_.finalDriveRatio;

    // Realistic torque curve: rises from idle, peaks at enginePeakRPM,
    // tapers ~15% by redline.
    float engineTorque = 0.0f;
    if (throttle_ > 0.0f) {
        const float rpmClamped = std::clamp(rpm_, config_.engineIdleRPM, config_.engineMaxRPM);
        float torqueFraction;
        if (rpmClamped <= config_.enginePeakRPM) {
            const float t = (rpmClamped - config_.engineIdleRPM) /
                            std::max(1.0f, config_.enginePeakRPM - config_.engineIdleRPM);
            torqueFraction = 0.7f + 0.3f * std::sin(t * kPi * 0.5f);
        } else {
            const float t = (rpmClamped - config_.enginePeakRPM) /
                            std::max(1.0f, config_.engineMaxRPM - config_.enginePeakRPM);
            torqueFraction = 1.0f - 0.15f * t;
        }
        engineTorque = throttle_ * config_.engineMaxTorque * torqueFraction;
    }

    // Engine braking: compression drag when off throttle.
    if (throttle_ < 0.05f && rpm_ > config_.engineIdleRPM) {
        engineTorque -= config_.engineBrakingTorque *
                        std::clamp(rpm_ / config_.engineMaxRPM, 0.0f, 1.0f);
    }

    const float wheelDriveTorque =
        drivenCount > 0
            ? engineTorque * totalRatio * config_.drivetrainEfficiency /
                  static_cast<float>(drivenCount)
            : 0.0f;

    float drivenSpinSum = 0.0f;
    QueryFilter filter;
    filter.ignoredBody = chassis_;

    // Reference load for tire load sensitivity (quarter car weight).
    const float refLoad = config_.chassisMass * kGravity * 0.25f;
    const float slideRatio = config_.tireSlidingFriction /
                             std::max(0.01f, config_.defaultTireFriction);

    for (size_t index = 0; index < wheels_.size(); ++index) {
        const WheelConfig& wheel = wheels_[index];
        WheelState& state = states_[index];

        // --- Per-wheel steering with Ackermann ---
        float steer = 0.0f;
        if (wheel.steerable) {
            steer = baseSteer;
            // Ackermann: inner wheel steers more. For a left turn (steer > 0),
            // the left wheel (index 0) is inner.
            if (config_.ackermannFactor > 0.0f && std::fabs(steer) > 0.001f &&
                wheelbase > 0.1f && trackWidth > 0.1f) {
                const bool isLeft = (index % 2 == 0);
                const bool turningLeft = steer > 0.0f;
                const bool isInner = (isLeft == turningLeft);
                // Ackermann correction: δ_inner > δ_outer.
                // cot(δ_outer) - cot(δ_inner) = track / wheelbase.
                const float ackermannDelta = config_.ackermannFactor *
                    std::atan(trackWidth / (2.0f * wheelbase)) * std::fabs(steer);
                steer += isInner ? ackermannDelta : -ackermannDelta;
            }
            steer = std::clamp(steer, -config_.maxSteerAngle, config_.maxSteerAngle);
        }
        const Quat steerRotation = fromAxisAngle({0.0f, 1.0f, 0.0f}, steer);
        const Vec3 wheelForward = rotate(orientation, rotate(steerRotation, {0.0f, 0.0f, 1.0f}));

        const Vec3 hub = body.position + rotate(orientation, wheel.localPosition);
        const Vec3 down = normalize(rotate(orientation, wheel.direction));
        const float maxRayLength =
            wheel.suspensionRestLength + wheel.suspensionExtension + wheel.radius;

        const RayHit hit = world_.rayCast(hub, down, maxRayLength, filter);
        state.grounded = hit.hit;
        if (!hit.hit) {
            state.compression = 0.0f;
            state.suspensionForce = 0.0f;
            state.slipAngle = 0.0f;
            state.slipRatio = 0.0f;
            const float inertia = 0.5f * 20.0f * wheel.radius * wheel.radius;
            if (wheel.driven)
                state.spinVelocity += wheelDriveTorque / inertia * dt;
            state.spinVelocity *= 1.0f / (1.0f + 0.5f * dt);
            state.rotation += state.spinVelocity * dt;
            continue;
        }

        state.contactPoint = hit.point;
        state.contactNormal = hit.normal;
        state.contactBody = hit.body;

        // --- Suspension: asymmetric spring + damper ---
        const float targetLength = wheel.suspensionRestLength + wheel.radius;
        float compression = targetLength - hit.t;
        compression = std::clamp(compression, -wheel.suspensionExtension,
                                 wheel.suspensionCompression);
        const Vec3 hubVelocity =
            body.velocity + cross(body.angularVelocity, hub - body.position);
        const float compressionRate = dot(hubVelocity, down);

        // Select damping coefficient based on direction:
        // compressionRate < 0 → wheel moving toward chassis (compression/bump) → lighter compression damping
        // compressionRate > 0 → wheel moving away from chassis (extension/rebound) → heavier rebound damping
        // (Note: down vector points downward, so positive compressionRate means upward hub motion = extension)
        const float dampingCoeff = compressionRate > 0.0f
            ? wheel.suspensionDamping  // rebound (extension): heavier damping
            : wheel.compressionDamping;  // compression (bump): lighter damping

        float suspensionForce = wheel.suspensionStiffness * compression +
                                dampingCoeff * compressionRate;

        // Progressive bump stop over the last 25% of compression travel.
        const float bumpStart = 0.75f * wheel.suspensionCompression;
        if (compression > bumpStart && wheel.suspensionCompression > bumpStart) {
            const float excess = compression - bumpStart;
            suspensionForce += 8.0f * wheel.suspensionStiffness * excess *
                               (1.0f + excess / (wheel.suspensionCompression - bumpStart));
        }
        suspensionForce = std::max(0.0f, suspensionForce);
        state.compression = compression;
        state.suspensionForce = suspensionForce;
        world_.addForceAtPoint(chassis_, down * -suspensionForce, hub);

        // --- Tire forces ---
        Vec3 forward = wheelForward - hit.normal * dot(wheelForward, hit.normal);
        const float forwardLength = length(forward);
        if (forwardLength < 1e-4f) continue;
        forward *= 1.0f / forwardLength;
        const Vec3 side = cross(hit.normal, forward);

        const Vec3 contactVelocity =
            body.velocity + cross(body.angularVelocity, hit.point - body.position);
        const float vForward = dot(contactVelocity, forward);
        const float vSide = dot(contactVelocity, side);
        const float load = suspensionForce;

        // Load-adjusted friction coefficients.
        const float muLat = loadAdjustedMu(
            wheel.lateralFriction, load, refLoad, config_.tireLoadSensitivity);
        const float muLong = loadAdjustedMu(
            wheel.longitudinalFriction, load, refLoad, config_.tireLoadSensitivity);

        // Longitudinal slip.
        const float surfaceSpeed = state.spinVelocity * wheel.radius;
        const float slipDenominator = std::max(std::fabs(vForward), 0.5f);
        const float slipRatio = (surfaceSpeed - vForward) / slipDenominator;
        state.slipRatio = slipRatio;
        float longitudinalForce =
            slipCurve(slipRatio, config_.peakSlipRatio, slideRatio) * muLong * load;

        // Lateral slip.
        const float slipAngle = std::atan2(vSide, slipDenominator);
        state.slipAngle = slipAngle;
        float lateralForce =
            -slipCurve(slipAngle, config_.peakSlipAngle, slideRatio) * muLat * load;

        // Rolling resistance: small force opposing forward motion.
        const float rollingForce = -config_.rollingResistanceCoeff * load *
                                   (vForward > 0.0f ? 1.0f : -1.0f);
        longitudinalForce += rollingForce;

        // Friction ellipse (combined slip).
        const float budgetLong = muLong * load;
        const float budgetLat = muLat * load;
        if (budgetLong > 1e-3f && budgetLat > 1e-3f) {
            const float nx = longitudinalForce / budgetLong;
            const float ny = lateralForce / budgetLat;
            const float ellipse = nx * nx + ny * ny;
            if (ellipse > 1.0f) {
                const float scale = 1.0f / std::sqrt(ellipse);
                longitudinalForce *= scale;
                lateralForce *= scale;
            }
        }

        world_.addForceAtPoint(chassis_, forward * longitudinalForce, hit.point);
        const Vec3 rollCenter =
            hit.point + (body.position - hit.point) * config_.lateralRollCenterFactor;
        world_.addForceAtPoint(chassis_, side * lateralForce, rollCenter);

        // --- Wheel spin integration ---
        const float wheelMass = 20.0f;
        const float inertia = 0.5f * wheelMass * wheel.radius * wheel.radius;
        float spinTorque = -longitudinalForce * wheel.radius;
        if (wheel.driven) spinTorque += wheelDriveTorque;

        // Brake torque with front/rear bias.
        float brakeTorqueMax = 0.0f;
        if (brake_ > 0.0f) {
            brakeTorqueMax = (wheel.isFront ? config_.brakeTorqueFront
                                            : config_.brakeTorqueRear) * brake_;
        }
        // Handbrake applies to rear wheels (or wheels flagged handbrake).
        if (handbrake_ > 0.0f && (wheel.handbrake || !wheel.isFront)) {
            brakeTorqueMax = std::max(brakeTorqueMax,
                                      config_.brakeTorqueRear * handbrake_);
        }

        state.spinVelocity += spinTorque / inertia * dt;
        if (brakeTorqueMax > 0.0f) {
            const float brakeDelta = brakeTorqueMax / inertia * dt;
            if (std::fabs(state.spinVelocity) <= brakeDelta)
                state.spinVelocity = 0.0f;
            else
                state.spinVelocity -= brakeDelta *
                    (state.spinVelocity > 0.0f ? 1.0f : -1.0f);
        }

        // Free-rolling relaxation (disabled during braking/handbrake).
        if (brakeTorqueMax <= 0.0f) {
            const float targetSpin = vForward / wheel.radius;
            state.spinVelocity += (targetSpin - state.spinVelocity) *
                                  std::min(1.0f, 8.0f * dt);
        }
        state.rotation += state.spinVelocity * dt;
        if (wheel.driven) drivenSpinSum += std::fabs(state.spinVelocity);
    }

    // --- Differential ---
    if (drivenCount >= 2 && config_.differential.type != DifferentialType::Open) {
        std::vector<size_t> drivenIdx;
        float spinSum = 0.0f;
        for (size_t i = 0; i < wheels_.size(); ++i)
            if (wheels_[i].driven) { drivenIdx.push_back(i); spinSum += states_[i].spinVelocity; }
        const float avgSpin = spinSum / static_cast<float>(drivenCount);

        if (config_.differential.type == DifferentialType::Locked) {
            for (size_t idx : drivenIdx)
                states_[idx].spinVelocity = avgSpin;
        } else { // LimitedSlip
            // Torque-bias model: locking torque proportional to input torque
            // plus preload, blended into spin velocities.
            const float inputTorque = std::fabs(wheelDriveTorque) * drivenCount;
            const float lockTorque = config_.differential.preloadTorque +
                inputTorque * (config_.differential.biasRatio - 1.0f) /
                config_.differential.biasRatio;
            const float blend = std::min(1.0f, lockTorque * dt * 0.01f);
            for (size_t idx : drivenIdx)
                states_[idx].spinVelocity +=
                    (avgSpin - states_[idx].spinVelocity) * blend;
        }
    }

    // --- Anti-roll bars ---
    if (config_.enableAntiRoll) {
        for (size_t pair = 0; pair + 1 < wheels_.size(); pair += 2) {
            const WheelState& left = states_[pair];
            const WheelState& right = states_[pair + 1];
            if (!left.grounded || !right.grounded) continue;
            const bool frontPair = wheels_[pair].isFront;
            const float arbStiffness = frontPair ? config_.antiRollStiffnessFront
                                                 : config_.antiRollStiffnessRear;
            const float difference = left.compression - right.compression;
            const float force = arbStiffness * difference;
            const Vec3 hubLeft =
                body.position + rotate(orientation, wheels_[pair].localPosition);
            const Vec3 hubRight =
                body.position + rotate(orientation, wheels_[pair + 1].localPosition);
            const Vec3 up = -normalize(rotate(orientation, wheels_[pair].direction));
            world_.addForceAtPoint(chassis_, up * force, hubLeft);
            world_.addForceAtPoint(chassis_, up * -force, hubRight);
        }
    }

    // --- Engine RPM and shifting ---
    if (drivenCount > 0) {
        const float averageSpin = drivenSpinSum / static_cast<float>(drivenCount);
        const float wheelRPM = averageSpin * 60.0f / (2.0f * kPi);
        rpm_ = std::max(config_.engineIdleRPM, wheelRPM * totalRatio);
    }
    shiftCooldown_ = std::max(0.0f, shiftCooldown_ - dt);
    if (shiftCooldown_ <= 0.0f) {
        if (rpm_ >= config_.shiftUpRPM && gear_ < (int)config_.gearRatios.size()) {
            ++gear_;
            shiftCooldown_ = 0.5f;
        } else if (rpm_ <= config_.shiftDownRPM && gear_ > 1) {
            --gear_;
            shiftCooldown_ = 0.5f;
        }
    }
}

} // namespace manivecta
