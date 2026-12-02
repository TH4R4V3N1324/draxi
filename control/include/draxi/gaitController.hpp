#ifndef DRAXI_GAIT_CONTROLLER_HPP
#define DRAXI_GAIT_CONTROLLER_HPP

#include <array>

#include <gait_core/locomotion/gait_engine.hpp>

#include "draxi/animation.hpp"
#include "draxi/draxi.hpp"
#include "draxi/draxiKinematics.hpp"
#include "draxi/eye_command.hpp"
#include "draxi/hal.hpp"
#include "draxi/joints.hpp"

namespace draxi {

// Walks Draxi with gait_core's GaitEngine, using DraxiKinematics for both legs. Like
// StandController it only fills in commands: the leg joints' targets (and feedforward torques,
// with GaitParams::torque_output) come from the engine. The neck is the engine's appendage: its
// joint states go to the engine, which counts the head's weight wherever it is and gives the torques
// that hold it up; the head faces ahead, or looks at a target (lookAt), and can bob with the steps.
// The motors (RobStride MIT mode, or MujocoHal standing in for them) run the PD loop.
class GaitController {
public:
    // Draxi's defaults: a crouch for the seated pose, standing straight after startup
    static gait_core::GaitParams defaultParams();

    explicit GaitController(const gait_core::GaitParams& params = defaultParams());

    // The engine holds pointers to this object's kinematics, so it can't be copied or moved
    GaitController(const GaitController&) = delete;
    GaitController& operator=(const GaitController&) = delete;

    // Start again from the pose the robot is in now: a fresh engine (which runs its startup into
    // the crouch and stands up) and the neck held where it is
    void reset(const JointStates& states);

    // m/s forward, m/s left (strafing), rad/s anticlockwise; capped at kMaxSpeed and kMaxTurnRate
    void setVelocity(float vx, float vy, float wz);

    // Fastest Draxi walks (m/s, any direction) and turns (rad/s). In the sim (2026-11-27) 0.16 m/s
    // walks, but from 0.162 the reaching foot runs the ankle pitch into its -60 degree limit (and the
    // hip roll into its 20) and the walk collapses to ~0.05 m/s; 1.0 rad/s turns, 1.2 falls
    static constexpr float kMaxSpeed = 0.15f;
    static constexpr float kMaxTurnRate = 1.0f;

    // Look at a point (body frame, m): the neck turns towards it and the head nods up or down to it,
    // within the joints' limits, at up to kHeadSpeed. lookAhead() faces forward again.
    void lookAt(const gait_core::Vec3& target) { lookTarget_ = target; looking_ = true; }
    void lookAhead() { looking_ = false; }
    // Hold the neck at these angles (rad: neck yaw, neck pitch, nod, head roll) instead of looking
    // ahead or at a point, still at up to kHeadSpeed and within the limits; for scripted moves like
    // the sim's demo. clearHeadPose() goes back to lookAt/lookAhead.
    void setHeadPose(const std::array<float, 4>& angles) { headPose_ = angles; headPosed_ = true; }
    void clearHeadPose() { headPosed_ = false; }
    // Nod and roll the head in time with the steps, for character: up as a foot lifts, back down as
    // it lands, and a little roll towards the foot that's down. Off by default.
    void setBob(bool on) { bob_ = on; }

    // Play a keyframed animation (see animation.hpp; its frames must outlive the playback). A layered
    // one plays on the neck and the body pose straight away, over whatever the gait is doing, blended
    // in and out over kAnimationBlend. A full-body one first brings the walk to a stop (velocity
    // commands meanwhile are kept for after), waits kStillBeforeTakeover standing still, blends every
    // joint from where it is to the first frame, plays, blends back to the pose it took over from and
    // hands the legs back to the gait. Returns false if the animation is empty or one is playing.
    bool playAnimation(const Animation& animation);
    void stopAnimation();          // ends it early, still blending back
    bool animating() const { return animationPhase_ != AnimationPhase::Idle; }
    static constexpr float kAnimationBlend = 0.4f;      // s
    static constexpr float kStillBeforeTakeover = 0.6f; // s

    // The playing animation's eye tracks, for the eyes (through eyes::EyeDirector, or on the robot
    // over CAN): active while it plays, with whatever its keys say at this tick
    const eyes::EyeCommand& eyeCommand() const { return eyeCommand_; }

    void update(const JointStates& states, const ImuSample& imu, float dt, JointCommands& out);

    // For everything else: setGait, sit, setHeight, log, balanceState()...
    gait_core::GaitEngine& engine() { return engine_; }
    const gait_core::GaitEngine& engine() const { return engine_; }

    // kp = kpPerNm * maxTorque [Nm/rad], kd = kdPerNm * maxTorque [Nm·s/rad]. From the sole C search
    // (see defaultParams(), sim 2026-12-01); kp 8.6-11.6 walk alike. kp 4 lets the legs sag behind the
    // plan and the walk stalls or falls
    static constexpr float kpPerNm = 10.1f;
    static constexpr float kdPerNm = 0.47f;
    // Share of the engine's feedforward torques sent to the legs. With the stance legs left to the
    // torques (GaitParams::stance_stiffness, kp/kd scaled by GaitOutput::stiffness) they have to carry
    // all the weight, so all of it. (On full position gains 0.8 was best, the PD holding the rest.)
    static constexpr float kTorqueScale = 1.0f;

    // s, how much the velocity target is smoothed. Each leg joint's MIT-mode velocity target is the
    // rate its commanded angle changes at: with a target of 0, the motor's kd term brakes every move,
    // and a 0.16 s swing lags 20-30 ms behind its plan and barely leaves the ground. The rate is
    // low-passed over this long, since the engine's commands can step (a phase change, the IK), and
    // capped at the joint's speed limit
    static constexpr float kVelocityFilter = 0.01f;

    // The head: fastest it turns to a target (rad/s), and the bob's nod (rad, at a step's full lift)
    // and roll (rad)
    static constexpr float kHeadSpeed = 4.0f;
    // ...and while an animation drives it: as fast as the RobStride 05 turns (rated load speed)
    static constexpr float kAnimationHeadSpeed = 10.47f;
    static constexpr float kBobNod = 0.10f;
    static constexpr float kBobRoll = 0.06f;

private:
    static constexpr int kLegJoints = DraxiKinematics::kLegJoints;

    void useOurKinematics();

    gait_core::GaitParams params_;
    gait_core::RobotDefinition robot_;
    DraxiKinematics left_, right_;   // before engine_: it points at them, so they must outlive it
    gait_core::GaitEngine engine_;

    std::array<float, kNumJoints> holdTargets_{};  // for the joints the engine doesn't drive
    std::array<float, kNumJoints> velocityTargets_{};  // rad/s, low-passed command rates (see kVelocityFilter)
    gait_core::Timestamp now_ = 0;                 // ns, advanced by dt each update

    // The head (see lookAt, setBob)
    void headCommands(const JointStates& states, const gait_core::GaitOutput& output, float dt, JointCommands& out);
    gait_core::Vec3 lookTarget_ = gait_core::Vec3::Zero();
    bool looking_ = false;
    bool bob_ = false;
    std::array<float, 4> headPose_{};              // see setHeadPose
    bool headPosed_ = false;
    std::array<float, 4> headAngles_{};            // rad: neck yaw, pitch, nod, head roll as last commanded
    bool headStarted_ = false;

    // Animations (see playAnimation)
    enum class AnimationPhase { Idle, Stopping, BlendIn, Playing, BlendOut };
    float animationWeight() const;                 // 0..1: how much of a layered animation shows now
    void animationTick(float dt);                  // advances the phases
    void fullBodyCommands(float dt, JointCommands& out);
    Animation animation_{};
    AnimationPhase animationPhase_ = AnimationPhase::Idle;
    float animationTime_ = 0;                      // s into the animation
    float phaseTime_ = 0;                          // s into the current phase
    float stillTime_ = 0;                          // s the walk has been told to stand still
    std::array<float, kNumJoints> takeoverPose_{}; // rad: the commands when a full-body animation took over
    std::array<float, kNumJoints> takeoverTorque_{};  // Nm: the feedforward then, held while it plays
    std::array<float, kNumJoints> blendFrom_{};    // rad: where the current blend starts
    std::array<float, kNumJoints> lastTarget_{};   // rad: last tick's animated targets, for their velocities
    float commandVx_ = 0, commandVy_ = 0, commandWz_ = 0;   // the velocity asked for, kept through a full-body animation
    bool bodyPosed_ = false;                       // a layered animation has set the body pose
    void eyeTick(bool wasPlaying);                 // fills eyeCommand_
    eyes::EyeCommand eyeCommand_{};
    float eyeClock_ = -1;                          // s into the animation the eye tracks are read up to
    Scalar savedIdleReturnDelay_ = 0;              // the engine's idle_return_delay, off while the legs are taken over
};

} // namespace draxi

#endif // DRAXI_GAIT_CONTROLLER_HPP
