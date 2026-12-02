#include "draxi/gaitController.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace draxi {

namespace {

// The neck's joints, body to head, as the robot's appendage NECK
constexpr JointId kNeck[4] = {JointId::NeckYaw, JointId::NeckPitch, JointId::NeckNod, JointId::HeadRoll};

// Leg joint j of a leg in kJoints / JointStates / JointCommands: left leg 0-5, right leg 6-11
constexpr size_t jointIndex(int leg, int j) { return static_cast<size_t>(leg * DraxiKinematics::kLegJoints + j); }

}  // namespace

gait_core::GaitParams GaitController::defaultParams() {
    const RobotDefinition r = robot();
    gait_core::GaitParams p;
    // A biped stands on one foot while the other swings, which gait_core's static check calls
    // unstable; it sways the body over the planted foot instead
    p.allow_unstable_gaits = true;
    // The "seated" pose is a crouch with the feet where they stand: startup moves the legs there,
    // then stands up, without stepping the feet anywhere
    p.sit_reach = r.standReach;
    p.sit_height = Scalar(0.13);
    p.stand_on_startup = true;
    p.max_height = -r.standHeight + Scalar(0.01);  // the default 0.16 m is just below Draxi's stance

    // Walking: one foot can't hold the centre of mass over it (the hip roll stops at 20 degrees),
    // but it can hold the ZMP, so preview control plans the weight from foot to foot through the
    // gait's both-feet-down phases. Torque feedforward carries the weight (without it the sim falls
    // in under a second of walking).
    p.preview_control = true;
    p.preview_dynamic_gaits = true;
    p.torque_output = true;
    // Step time sets the sway, and with it some of the character (sim 2026-12-01, RMS centre of
    // mass): with the pad feet 0.128 s sways 12 mm walking 0.04-0.15 m/s at 106-110% of the command.
    // On the similar sole C plate 0.118 s swayed 11.7 mm, 0.128 s 13.5 mm and 0.138 s 15.6 mm, with
    // the same shove tolerance. Don't go below ~0.115 s: at 0.108 s the walk settled into a slow gait
    // at ~65% of the command with the hip roll on its stop. Needs the velocity targets in update() to
    // keep up.
    p.phase_duration = Scalar(0.128);
    p.min_phase_duration = Scalar(0.096);
    p.step_height = Scalar(0.023);
    // Flat floors only for now: on contact at these speeds, terrain adaptation cuts swings short and
    // lifts the "stumbling" foot, which breaks up the stepping rhythm
    p.terrain_adaptation = false;
    // Strafe mode, so setVelocity's vy steps sideways (in normal mode gait_core turns with it instead)
    p.initial_mode = gait_core::MODE_STRAFE;
    // The soles slip round a little as the weight passes from foot to foot, turning Draxi ~23% further
    // than asked in the sim: turn feedback learns that from the IMU and takes it off (100-101% after)
    p.turn_feedback = true;
    // No leveling while walking: the IMU correction fights the planned sway and pitches the body
    // about (tilt 1.4 deg RMS with it, 0.5 without, and it falls at 0.16 m/s with it on the old feet)
    p.walk_leveling = false;
    // Balance feedback shifts the body when the capture point is pushed off: takes a 25 N push
    // (0.1 s) walking, against 20 N without. It doesn't see pushes much smaller than the walk's own
    // wobble, and its catching steps are capped at maxStride.
    p.balance_feedback = true;
    // Torque-led stance: planted legs on part of the position gains, the torques holding the body's
    // height and tilt and pushing from past where the capture point has gone, with ankle moments.
    // These, kpPerNm/kdPerNm, the step settings above and robot()'s stance and stride came from one
    // search with sole C, a plate of nearly the pad feet's outline (sim, 2026-12-01), scored on
    // walking speed error, sway and tilt. With the pad feet, 0.1 s shoves survived (worst of five
    // points in the step): standing 50/45/85 N (forward/back/side), walking 0.08 m/s 50/40/55 N,
    // against 30/30/80 and 30/25/45 N on the 116 x 57 mm v1 sole. Past that the capture point is
    // beyond the soles and only a step helps.
    p.stance_stiffness = Scalar(0.65);
    p.stance_posture_frequency = Scalar(5.6);
    p.capture_torque_gain = Scalar(2.1);
    return p;
}

GaitController::GaitController(const gait_core::GaitParams& params)
    : params_(params),
      robot_(robot()),
      left_(robot_.legs[LEFT]),
      right_(robot_.legs[RIGHT]),
      engine_(params_, robot_) {
    useOurKinematics();
}

void GaitController::useOurKinematics() {
    // Before the first update: it resets that leg's joint command
    engine_.setLegKinematics(LEFT, &left_);
    engine_.setLegKinematics(RIGHT, &right_);
}

void GaitController::reset(const JointStates& states) {
    auto log = std::move(engine_.log);
    engine_ = gait_core::GaitEngine(params_, robot_);
    engine_.log = std::move(log);
    useOurKinematics();
    for (size_t i = 0; i < kNumJoints; ++i) {
        holdTargets_[i] = states[i].position;
    }
    velocityTargets_.fill(0.0f);
    headStarted_ = false;
}

void GaitController::setVelocity(float vx, float vy, float wz) {
    // Within what Draxi can walk (see kMaxSpeed): the speed scaled down keeping its direction
    const float speed = std::hypot(vx, vy);
    const float scale = speed > kMaxSpeed ? kMaxSpeed / speed : 1.0f;
    commandVx_ = vx * scale;
    commandVy_ = vy * scale;
    commandWz_ = std::clamp(wz, -kMaxTurnRate, kMaxTurnRate);
    // A full-body animation holds the walk still; the command waits for it to finish
    if (animating() && animation_.mode == Animation::Mode::FullBody) return;
    gait_core::VelocityCommand cmd;
    cmd.vx = commandVx_;
    cmd.vy = commandVy_;
    cmd.wz = commandWz_;
    engine_.setVelocity(cmd);
}

bool GaitController::playAnimation(const Animation& animation) {
    if (!animation.valid() || animating()) return false;
    animation_ = animation;
    animationTime_ = 0;
    phaseTime_ = 0;
    stillTime_ = 0;
    eyeClock_ = -1;
    if (animation_.mode == Animation::Mode::FullBody) {
        animationPhase_ = AnimationPhase::Stopping;
        engine_.setVelocity(gait_core::VelocityCommand{});
    } else {
        animationPhase_ = AnimationPhase::Playing;
    }
    return true;
}

void GaitController::stopAnimation() {
    switch (animationPhase_) {
    case AnimationPhase::Idle:
    case AnimationPhase::BlendOut:
        break;
    case AnimationPhase::Stopping:   // hadn't taken over yet
        animationPhase_ = AnimationPhase::Idle;
        setVelocity(commandVx_, commandVy_, commandWz_);
        break;
    case AnimationPhase::BlendIn:
    case AnimationPhase::Playing:
        if (animation_.mode == Animation::Mode::FullBody) {
            animationPhase_ = AnimationPhase::BlendOut;
            phaseTime_ = 0;
            blendFrom_ = lastTarget_;
        } else {
            // Layered: carry on from here into the blend out
            animationTime_ = std::max(animationTime_, animation_.duration() - kAnimationBlend);
        }
        break;
    }
}

namespace {

// Minimum-jerk easing, 0..1 to 0..1: no jolt at either end
float easeMinJerk(float s) {
    s = std::clamp(s, 0.0f, 1.0f);
    return s * s * s * (10 - 15 * s + 6 * s * s);
}

}  // namespace

float GaitController::animationWeight() const {
    if (animationPhase_ != AnimationPhase::Playing || animation_.mode != Animation::Mode::Layered) return 0.0f;
    const float edge = std::min(animationTime_, animation_.duration() - animationTime_);
    return easeMinJerk(edge / kAnimationBlend);
}

void GaitController::animationTick(float dt) {
    switch (animationPhase_) {
    case AnimationPhase::Idle:
        break;
    case AnimationPhase::Stopping:
        stillTime_ += dt;   // update() takes over once it has stood still long enough
        break;
    case AnimationPhase::BlendIn:
        phaseTime_ += dt;
        if (phaseTime_ >= kAnimationBlend) {
            animationPhase_ = AnimationPhase::Playing;
            animationTime_ = 0;
            eyeClock_ = -1;
        }
        break;
    case AnimationPhase::Playing:
        animationTime_ += dt;
        if (animationTime_ >= animation_.duration()) {
            if (animation_.mode == Animation::Mode::FullBody) {
                animationPhase_ = AnimationPhase::BlendOut;
                phaseTime_ = 0;
                blendFrom_ = lastTarget_;
            } else {
                animationPhase_ = AnimationPhase::Idle;
            }
        }
        break;
    case AnimationPhase::BlendOut:
        phaseTime_ += dt;
        if (phaseTime_ >= kAnimationBlend) {
            animationPhase_ = AnimationPhase::Idle;
            engine_.params().idle_return_delay = savedIdleReturnDelay_;
            setVelocity(commandVx_, commandVy_, commandWz_);   // the walk carries on as it was told
        }
        break;
    }
}

// The eyes' tracks while the animation plays (not while a full-body one blends in or out)
void GaitController::eyeTick(bool wasPlaying) {
    const bool playing = animationPhase_ == AnimationPhase::Playing;
    if (playing || wasPlaying) {
        // Blinks keyed since last tick, up to the end if it has just finished
        const float now = playing ? animationTime_ : animation_.duration();
        eyeCommand_.blinks = static_cast<uint8_t>(eyeCommand_.blinks + animation_.blinksBetween(eyeClock_, now));
        eyeClock_ = now;
    }
    eyeCommand_.active = playing;
    if (!playing) return;
    const EyeKey key = animation_.sample(animationTime_).eyes;
    eyeCommand_.expression = key.expression;
    eyeCommand_.mode = key.mode;
    eyeCommand_.hasGaze = key.gaze != 0;
    eyeCommand_.gazeX = key.gazeX;
    eyeCommand_.gazeY = key.gazeY;
}

// A full-body animation's commands, over the gait's: every joint on full position gains, the legs with
// the feedforward from when it took over and the neck with the engine's (it knows where the head is)
void GaitController::fullBodyCommands(float dt, JointCommands& out) {
    const AnimationFrame frame = animation_.sample(animationTime_);
    for (size_t i = 0; i < kNumJoints; ++i) {
        float target = frame.joints[i];
        if (animationPhase_ == AnimationPhase::BlendIn) {
            const float s = easeMinJerk(phaseTime_ / kAnimationBlend);
            target = blendFrom_[i] + s * (animation_.frames[0].joints[i] - blendFrom_[i]);
        } else if (animationPhase_ == AnimationPhase::BlendOut) {
            // Back to what the gait commands now: where it will carry on from
            const float s = easeMinJerk(phaseTime_ / kAnimationBlend);
            target = blendFrom_[i] + s * (out[i].position - blendFrom_[i]);
        }
        const JointInfo& info = kJoints[i];
        target = std::clamp(target, info.minRad, info.maxRad);
        JointCommand& c = out[i];
        const bool leg = i < static_cast<size_t>(2 * kLegJoints);
        c.velocity = dt > 0 ? (target - lastTarget_[i]) / dt : 0.0f;
        c.position = target;
        c.kp = kpPerNm * info.maxTorque;
        c.kd = kdPerNm * info.maxTorque;
        if (leg) c.torqueFF = takeoverTorque_[i];
        lastTarget_[i] = target;
        holdTargets_[i] = target;
    }
    for (int j = 0; j < 4; ++j) headAngles_[j] = lastTarget_[static_cast<size_t>(kNeck[j])];
}

void GaitController::update(const JointStates& states, const ImuSample& imu, float dt, JointCommands& out) {
    now_ += static_cast<gait_core::Timestamp>(std::llround(static_cast<double>(dt) * 1e9));

    // Joints in. JointFeedback's legs default to a hexapod's 3 joints, so size them to ours
    gait_core::JointFeedback feedback;
    feedback.stamp = now_;
    feedback.hasEffort = true;
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        feedback.angles[leg].resize(kLegJoints);
        feedback.effort[leg].resize(kLegJoints);
        for (int j = 0; j < kLegJoints; ++j) {
            feedback.angles[leg](j) = states[jointIndex(leg, j)].position;
            feedback.effort[leg](j) = states[jointIndex(leg, j)].torque;
        }
        feedback.present[leg] = true;
    }
    // The neck, for the engine's centre of mass (a head carries nothing, so no payload from its efforts)
    feedback.appendagePresent[NECK] = true;
    feedback.appendageAngles[NECK].resize(4);
    feedback.appendageEffort[NECK].resize(4);
    for (int j = 0; j < 4; ++j) {
        feedback.appendageAngles[NECK](j) = states[static_cast<size_t>(kNeck[j])].position;
        feedback.appendageEffort[NECK](j) = states[static_cast<size_t>(kNeck[j])].torque;
    }
    engine_.onJointStates(feedback);

    // IMU in: the quaternion (w, x, y, z) as roll, pitch and yaw (ZYX)
    const float w = imu.quaternion[0], x = imu.quaternion[1], y = imu.quaternion[2], z = imu.quaternion[3];
    gait_core::ImuSample sample;
    sample.stamp = now_;
    sample.roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    sample.pitch = std::asin(std::fmax(-1.0f, std::fmin(1.0f, 2 * (w * y - z * x))));
    sample.yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    sample.angularVelocity = Vec3(imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    sample.linearAcceleration = Vec3(imu.accel[0], imu.accel[1], imu.accel[2]);
    engine_.setImu(sample);

    // A layered animation poses the body, through the engine so it balances for it
    const bool wasPlaying = animationPhase_ == AnimationPhase::Playing;
    animationTick(dt);
    eyeTick(wasPlaying);
    const float weight = animationWeight();
    if (weight > 0) {
        const AnimationFrame frame = animation_.sample(animationTime_);
        engine_.setBodyPose(weight * frame.body[0], weight * frame.body[1], weight * frame.body[2],
                            gait_core::Vec3(weight * frame.body[3], weight * frame.body[4], weight * frame.body[5]));
        bodyPosed_ = true;
    } else if (bodyPosed_) {
        engine_.setBodyPose(0, 0, 0, gait_core::Vec3::Zero());
        bodyPosed_ = false;
    }

    const gait_core::GaitOutput output = engine_.update(dt, now_);

    // Commands out: every joint held where reset() found it, then the legs from the engine once it
    // commands them (it doesn't while it waits for its first joint states)
    for (size_t i = 0; i < kNumJoints; ++i) {
        const float maxTorque = kJoints[i].maxTorque;
        out[i] = {holdTargets_[i], 0.0f, kpPerNm * maxTorque, kdPerNm * maxTorque, 0.0f};
    }
    if (!output.commanded) {
        velocityTargets_.fill(0.0f);
        return;
    }
    const float smoothing = dt > 0 ? dt / (kVelocityFilter + dt) : 0.0f;
    for (int leg = 0; leg < NUM_LEGS; ++leg) {
        const LegDefinition& def = robot_.legs[leg];
        for (int j = 0; j < kLegJoints; ++j) {
            const size_t i = jointIndex(leg, j);
            JointCommand& c = out[i];
            // The engine can ask for angles past a joint's limits (its IK solves past them, and its
            // swing and sway don't always check): never send the motor into its hard stop
            const JointInfo& info = kJoints[i];
            c.position = std::clamp(static_cast<float>(output.joints[leg](j)), info.minRad, info.maxRad);
            c.torqueFF = output.hasTorques ? kTorqueScale * static_cast<float>(output.torques[leg](j)) : 0.0f;
            // A planted leg is left to the torques: the engine says how much of the position gains to keep
            const float stiffness = static_cast<float>(output.stiffness[leg](j));
            c.kp *= stiffness;
            c.kd *= stiffness;

            // Velocity target: how fast the command moves, smoothed and within the joint's speed limit
            const float limit = def.joints[j].velocityLimit(params_.max_joint_speed);
            const float rate = dt > 0 ? std::clamp((c.position - holdTargets_[i]) / dt, -limit, limit) : 0.0f;
            velocityTargets_[i] += smoothing * (rate - velocityTargets_[i]);
            c.velocity = velocityTargets_[i];

            holdTargets_[i] = c.position;  // held there if the engine stops commanding
        }
    }
    headCommands(states, output, dt, out);

    // A full-body animation takes over once the walk has stood still long enough (and isn't catching
    // itself), from the commands as they are now
    if (animationPhase_ == AnimationPhase::Stopping && stillTime_ >= kStillBeforeTakeover && !engine_.catchingStep()) {
        for (size_t i = 0; i < kNumJoints; ++i) {
            takeoverPose_[i] = out[i].position;
            takeoverTorque_[i] = out[i].torqueFF;
        }
        blendFrom_ = takeoverPose_;
        lastTarget_ = takeoverPose_;
        animationPhase_ = AnimationPhase::BlendIn;
        phaseTime_ = 0;
        // The engine carries on underneath with the legs it thinks it has: its idle return would step
        // them back to their stance while the real ones are held, leaving it out of step with them
        savedIdleReturnDelay_ = engine_.params().idle_return_delay;
        engine_.params().idle_return_delay = std::numeric_limits<Scalar>::infinity();
    }
    if (animationPhase_ == AnimationPhase::BlendIn || animationPhase_ == AnimationPhase::Playing ||
        animationPhase_ == AnimationPhase::BlendOut) {
        if (animation_.mode == Animation::Mode::FullBody) fullBodyCommands(dt, out);
    }
}

// The head: towards a target or straight ahead, with the bob on top, within the joints' limits and
// at up to kHeadSpeed; held up against gravity by the engine's appendage torques
void GaitController::headCommands(const JointStates& states, const gait_core::GaitOutput& output, float dt, JointCommands& out) {
    if (!headStarted_) {
        for (int j = 0; j < 4; ++j) headAngles_[j] = states[static_cast<size_t>(kNeck[j])].position;
        headStarted_ = true;
    }
    float want[4] = {0, 0, 0, 0};   // the neck straight out, as in CAD, facing ahead
    if (looking_) {
        // Yaw from the neck's yaw joint; nod from the nod joint, out along the yawed neck
        const gait_core::AppendageDefinition& neck = robot_.appendages[NECK];
        const gait_core::Vec3 base = neck.mount.translation_offset;
        const gait_core::Vec3 d = lookTarget_ - base;
        want[0] = std::atan2(d.y(), d.x());
        const JointInfo& yawInfo = kJoints[static_cast<size_t>(JointId::NeckYaw)];
        const float yaw = std::clamp(want[0], yawInfo.minRad, yawInfo.maxRad);
        const float reach = static_cast<float>(neck.joints[2].origin.x());
        const gait_core::Vec3 nod = base + neck.joints[1].origin + gait_core::Vec3(reach * std::cos(yaw), reach * std::sin(yaw), 0);
        const gait_core::Vec3 e = lookTarget_ - nod;
        want[2] = -std::atan2(e.z(), std::hypot(e.x(), e.y()));   // + nods down
    }
    if (headPosed_) for (int j = 0; j < 4; ++j) want[j] = headPose_[static_cast<size_t>(j)];
    if (bob_ && output.commanded) {
        // How far the swinging foot is lifted: the two feet's commanded heights apart (leg frames)
        const float zL = static_cast<float>(left_.fk(output.joints[LEFT]).z());
        const float zR = static_cast<float>(right_.fk(output.joints[RIGHT]).z());
        const float stepHeight = std::max(0.01f, static_cast<float>(params_.step_height));
        const float lift = std::clamp(std::abs(zL - zR) / stepHeight, 0.0f, 1.0f);
        want[2] -= kBobNod * lift;                                                 // up as a foot lifts
        want[3] += kBobRoll * std::clamp((zL - zR) / stepHeight, -1.0f, 1.0f);    // towards the foot down
    }
    // A layered animation drives the neck, blended in and out, as fast as its motors go
    const float weight = animationWeight();
    float speed = kHeadSpeed;
    if (weight > 0) {
        const AnimationFrame frame = animation_.sample(animationTime_);
        for (int j = 0; j < 4; ++j) want[j] += weight * (frame.joints[static_cast<size_t>(kNeck[j])] - want[j]);
        speed = kAnimationHeadSpeed;
    }
    const float maxStep = speed * dt;
    const bool holding = output.commanded && output.appendageTorques[NECK].size() == 4;
    for (int j = 0; j < 4; ++j) {
        const size_t i = static_cast<size_t>(kNeck[j]);
        const float target = std::clamp(want[j], kJoints[i].minRad, kJoints[i].maxRad);
        const float before = headAngles_[j];
        headAngles_[j] += std::clamp(target - headAngles_[j], -maxStep, maxStep);
        JointCommand& c = out[i];
        c.position = headAngles_[j];
        c.velocity = dt > 0 ? (headAngles_[j] - before) / dt : 0.0f;
        c.torqueFF = holding ? static_cast<float>(output.appendageTorques[NECK](j)) : 0.0f;
        holdTargets_[i] = c.position;
    }
}

} // namespace draxi
