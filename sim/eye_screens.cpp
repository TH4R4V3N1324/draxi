#include "eye_screens.hpp"

#include <cstdio>

namespace draxi {

namespace {
const char* const kTextures[2] = {"eye_R", "eye_L"};
const char* const kBodies[2] = {"eye_screen_R", "eye_screen_L"};
const eyes::Side kSides[2] = {eyes::Side::RobotRight, eyes::Side::RobotLeft};
}  // namespace

bool EyeScreens::attach(mjModel* m) {
    m_ = nullptr;
    for (int i = 0; i < 2; ++i) {
        texture_[i] = mj_name2id(m, mjOBJ_TEXTURE, kTextures[i]);
        body_[i] = mj_name2id(m, mjOBJ_BODY, kBodies[i]);
        if (texture_[i] < 0 || body_[i] < 0) return false;
    }
    size_ = m->tex_width[texture_[0]];
    for (int id : texture_) {
        if (m->tex_width[id] != size_ || m->tex_height[id] != size_ || m->tex_nchannel[id] != 3) {
            std::fprintf(stderr, "Eye screens: textures %s and %s must both be square RGB of the same size\n",
                         kTextures[0], kTextures[1]);
            return false;
        }
    }
    m_ = m;
    lastTime_ = -1;
    for (eyes::Rect& r : drawn_) r = {0, 0, size_ - 1, size_ - 1};  // clear the whole screen first time
    return true;
}

void EyeScreens::update(const mjData* d, const mjvScene* scn, const mjrContext* con, const eyes::EyeCommand* animation) {
    if (!m_) return;

    // Follow simulation time, so pausing freezes the eyes and recordings play at the right speed
    const bool first = lastTime_ < 0;
    double dt = first ? 0 : d->time - lastTime_;
    if (dt < 0) dt = 0;  // the sim was reset
    lastTime_ = d->time;

    if (lookAtCamera && scn) {
        // The camera, in the eyes' frame: x forward, y the robot's left, z up, from midway between
        // the screens (the screen bodies have the head's orientation)
        const mjvGLCamera* c = scn->camera;
        mjtNum cam[3], mid[3], rel[3], local[3];
        for (int k = 0; k < 3; ++k) {
            cam[k] = 0.5 * (static_cast<mjtNum>(c[0].pos[k]) + static_cast<mjtNum>(c[1].pos[k]));
            mid[k] = 0.5 * (d->xpos[3 * body_[0] + k] + d->xpos[3 * body_[1] + k]);
            rel[k] = cam[k] - mid[k];
        }
        mju_mulMatTVec3(local, d->xmat + 9 * body_[0], rel);
        const float x = static_cast<float>(local[0]), y = static_cast<float>(local[1]), z = static_cast<float>(local[2]);
        if (scripted) animator_.lookAt(x, y, z); else director_.lookAt(x, y, z);
    }

    if (!scripted) director_.update(animation);
    if (first) animator_.snap();  // start on the look, rather than blending into it
    animator_.update(static_cast<float>(dt));

    for (int i = 0; i < 2; ++i) {
        uint8_t* pixels = m_->tex_data + m_->tex_adr[texture_[i]];
        const eyes::Ring ring = animator_.ring(kSides[i], size_);
        drawn_[i] = eyes::renderEye(ring, pixels, size_, eyes::PixelFormat::RGB888, drawn_[i]);
        if (con) mjr_uploadTexture(m_, con, texture_[i]);
    }
}

}  // namespace draxi
