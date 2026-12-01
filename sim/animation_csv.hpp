#ifndef DRAXI_SIM_ANIMATION_CSV_HPP
#define DRAXI_SIM_ANIMATION_CSV_HPP

#include <string>
#include <vector>

#include "draxi/animation.hpp"

namespace draxi {

// An animation loaded from the CSV cad/blender/export_animation.py writes, owning its frames
struct LoadedAnimation {
    LoadedAnimation() = default;
    LoadedAnimation(const LoadedAnimation&) = delete;   // animation points into frames
    LoadedAnimation& operator=(const LoadedAnimation&) = delete;

    std::string name;
    std::vector<AnimationFrame> frames;
    Animation animation;   // points into frames

    // Returns false, with why, if the file can't be read or isn't an animation
    bool load(const std::string& path, std::string* error = nullptr);
};

} // namespace draxi

#endif // DRAXI_SIM_ANIMATION_CSV_HPP
