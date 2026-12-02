#include "draxi/animation.hpp"

#include <algorithm>
#include <cmath>

namespace draxi {

AnimationFrame Animation::sample(float t) const {
    AnimationFrame out{};
    if (!valid()) return out;
    const float f = std::clamp(t * fps, 0.0f, static_cast<float>(frameCount - 1));
    const size_t i = std::min(static_cast<size_t>(f), frameCount - 1);
    const size_t k = std::min(i + 1, frameCount - 1);
    const float u = f - static_cast<float>(i);
    const AnimationFrame& a = frames[i];
    const AnimationFrame& b = frames[k];
    for (size_t j = 0; j < kNumJoints; ++j) out.joints[j] = a.joints[j] + u * (b.joints[j] - a.joints[j]);
    for (size_t j = 0; j < 6; ++j) out.body[j] = a.body[j] + u * (b.body[j] - a.body[j]);
    out.eyes = a.eyes;
    out.eyes.blink = 0;
    if (a.eyes.gaze && b.eyes.gaze) {
        out.eyes.gazeX = a.eyes.gazeX + u * (b.eyes.gazeX - a.eyes.gazeX);
        out.eyes.gazeY = a.eyes.gazeY + u * (b.eyes.gazeY - a.eyes.gazeY);
    }
    return out;
}

int Animation::blinksBetween(float t0, float t1) const {
    if (!valid() || !(t1 > t0)) return 0;
    // Frame i starts at i / fps: count those after t0, up to and including t1
    const float last = static_cast<float>(frameCount - 1);
    const float f0 = std::clamp(t0 * fps, -1.0f, last), f1 = std::clamp(t1 * fps, -1.0f, last);
    int count = 0;
    for (long i = static_cast<long>(std::floor(f0)) + 1; i <= static_cast<long>(std::floor(f1)); ++i) {
        if (i >= 0 && frames[static_cast<size_t>(i)].eyes.blink) ++count;
    }
    return count;
}

} // namespace draxi
