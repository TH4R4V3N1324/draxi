#ifndef DRAXI_ANIMATION_HPP
#define DRAXI_ANIMATION_HPP

#include <array>
#include <cstddef>
#include <cstdint>

#include "draxi/joints.hpp"

namespace draxi {

// The eyes' tracks in one frame (see draxi/eye_command.hpp for the numbers). Each can leave the eyes
// alone, so an animation with no eye keys doesn't touch them.
struct EyeKey {
    int8_t expression = -1;   // draxi::eyes::Expression, or -1: leave it
    int8_t mode = -1;         // draxi::eyes::Mode colour, or -1: leave it
    uint8_t gaze = 0;         // 1: look at gazeX, gazeY; 0: leave the gaze
    uint8_t blink = 0;        // 1 on the frame a blink starts
    float gazeX = 0, gazeY = 0;   // -1..1 as seen facing the robot (+x your right, the robot's left; +y up)
};

// One frame of a keyframed animation: every joint's angle, the body's pose and the eyes
struct AnimationFrame {
    std::array<float, kNumJoints> joints;   // rad, in JointId order
    std::array<float, 6> body;              // relative to standing: roll, pitch, yaw (rad), x, y, z (m, body frame)
    EyeKey eyes{};
};

// A keyframed animation, as cad/blender/export_animation.py writes it, sampled at a fixed rate. It
// doesn't own its frames (no heap: on the Teensy they're compiled in; the sim loads them from CSV).
//
//   Layered:   only the neck and the body pose play, over whatever the gait is doing (it keeps the
//              legs and the balance, and can keep walking). The leg columns are ignored.
//   Full body: every joint plays. The gait stops, the legs are taken over and handed back after.
struct Animation {
    enum class Mode { Layered, FullBody };

    const char* name = "";
    Mode mode = Mode::Layered;
    float fps = 30.0f;
    const AnimationFrame* frames = nullptr;
    size_t frameCount = 0;

    bool valid() const { return frames != nullptr && frameCount >= 2 && fps > 0; }
    float duration() const { return valid() ? static_cast<float>(frameCount - 1) / fps : 0.0f; }

    // The frame at time t (s), linearly between keyframes, held at the ends. The eyes' expression,
    // mode and whether they're gazing step (they come from the frame at or before t); the gaze blends.
    AnimationFrame sample(float t) const;

    // How many frames in (t0, t1] start a blink
    int blinksBetween(float t0, float t1) const;
};

} // namespace draxi

#endif // DRAXI_ANIMATION_HPP
