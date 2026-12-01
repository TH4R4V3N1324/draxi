#include "draxi/animation.hpp"

#include <algorithm>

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
    return out;
}

} // namespace draxi
