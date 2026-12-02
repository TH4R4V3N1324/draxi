// Draxi's eyes in the sim: draws the eyes (draxi::eyes, the same code the eye boards run) into the
// model's two screen textures, eye_R and eye_L, and uploads them for the next render.
#pragma once

#include <mujoco/mujoco.h>

#include "draxi/eyes.hpp"

namespace draxi {

class EyeScreens {
public:
    // Finds the screens in the model. False if it has none, and then update() does nothing.
    bool attach(mjModel* m);
    bool attached() const { return m_ != nullptr; }

    eyes::Animator& animator() { return animator_; }
    // The base look (expression, mode colour, gaze), which a playing animation's eye tracks override
    eyes::EyeDirector& director() { return director_; }

    // Aim the eyes at the camera, so zooming in on the face crosses them. When false, the gaze is
    // whatever the director was last given.
    bool lookAtCamera = true;

    // Drive the animator directly (styles, colours, gazes), leaving the director out: for the demo's
    // script. lookAtCamera still aims the eyes.
    bool scripted = false;

    // Advances the eyes to the simulation's time, aims them, draws both screens and uploads them.
    // animation is the playing animation's eye command (GaitController::eyeCommand), or nullptr.
    // Call after mjv_updateScene (for the camera) and before mjr_render.
    void update(const mjData* d, const mjvScene* scn, const mjrContext* con, const eyes::EyeCommand* animation = nullptr);

private:
    mjModel* m_ = nullptr;
    int texture_[2] = {-1, -1};  // robot's right eye, robot's left eye
    int body_[2] = {-1, -1};
    int size_ = 0;
    double lastTime_ = -1;
    eyes::Animator animator_;
    eyes::EyeDirector director_{animator_};
    eyes::Rect drawn_[2];
};

}  // namespace draxi
