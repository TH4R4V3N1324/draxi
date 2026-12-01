#ifndef DRAXI_ANIMATION_HPP
#define DRAXI_ANIMATION_HPP

#include <array>
#include <cstddef>

#include "draxi/joints.hpp"

namespace draxi {

// One frame of a keyframed animation: every joint's angle and the body's pose
struct AnimationFrame {
    std::array<float, kNumJoints> joints;   // rad, in JointId order
    std::array<float, 6> body;              // relative to standing: roll, pitch, yaw (rad), x, y, z (m, body frame)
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

    // The frame at time t (s), linearly between keyframes, held at the ends
    AnimationFrame sample(float t) const;
};

} // namespace draxi

#endif // DRAXI_ANIMATION_HPP
