#include "demo.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include <GLFW/glfw3.h>

#include "draxi/gaitController.hpp"
#include "eye_screens.hpp"

namespace draxi {

// ---------------------------------------------------------------------------------------------
// The look
// ---------------------------------------------------------------------------------------------

namespace {

template <typename T, size_t N>
void set(T (&dst)[N], std::initializer_list<T> v) {
    std::copy(v.begin(), v.end(), dst);
}

mjsMaterial* material(mjSpec* spec, const char* name) {
    mjsElement* e = mjs_findElement(spec, mjOBJ_MATERIAL, name);
    return e ? mjs_asMaterial(e) : nullptr;
}

}  // namespace

void applyDemoLook(mjSpec* spec) {
    mjVisual& v = spec->visual;
    v.quality.shadowsize = 8192;
    v.quality.offsamples = 8;
    set(v.headlight.ambient, {0.32f, 0.32f, 0.34f});
    set(v.headlight.diffuse, {0.25f, 0.25f, 0.25f});
    set(v.headlight.specular, {0.05f, 0.05f, 0.05f});
    v.map.znear = 0.02f;
    v.map.zfar = 20;
    v.map.shadowclip = 2.5f;
    v.global.offwidth = 1920;
    v.global.offheight = 1080;
    v.global.fovy = 35;

    mjsTexture* sky = mjs_addTexture(spec, nullptr);
    mjs_setName(sky->element, "demo_sky");
    sky->type = mjTEXTURE_SKYBOX;
    sky->builtin = mjBUILTIN_GRADIENT;
    set(sky->rgb1, {0.93, 0.95, 0.98});
    set(sky->rgb2, {0.72, 0.78, 0.86});
    sky->width = 512;
    sky->height = 3072;

    if (mjsMaterial* floor = material(spec, "grid")) {   // a plain pale floor
        mjs_setInStringVec(floor->textures, mjTEXROLE_RGB, "");
        set(floor->rgba, {0.9f, 0.905f, 0.915f, 1.0f});
        floor->specular = 0;
        floor->reflectance = 0;
    }
    struct Colour { const char* name; float r, g, b, specular, shininess; };
    for (const Colour& c : {Colour{"printed", 0.33f, 0.41f, 0.52f, 0.35f, 0.5f},
                            Colour{"motor", 0.17f, 0.18f, 0.2f, 0.5f, 0.6f},
                            Colour{"steel", 0.85f, 0.47f, 0.2f, 0.6f, 0.7f}}) {
        if (mjsMaterial* mat = material(spec, c.name)) {
            set(mat->rgba, {c.r, c.g, c.b, 1.0f});
            mat->specular = c.specular;
            mat->shininess = c.shininess;
        }
    }

    // The model's own lights out; two soft fills and a key light that follows the robot
    std::vector<mjsElement*> lights;
    for (mjsElement* e = mjs_firstElement(spec, mjOBJ_LIGHT); e; e = mjs_nextElement(spec, e)) lights.push_back(e);
    for (mjsElement* e : lights) mjs_delete(spec, e);
    mjsBody* world = mjs_findBody(spec, "world");
    auto fill = [&](std::initializer_list<double> pos, std::initializer_list<double> dir, std::initializer_list<float> diffuse,
                    float specular) {
        mjsLight* l = mjs_addLight(world, nullptr);
        l->type = mjLIGHT_DIRECTIONAL;
        set(l->pos, pos);
        set(l->dir, dir);
        set(l->diffuse, diffuse);
        set(l->specular, {specular, specular, specular});
        l->castshadow = 0;
    };
    fill({1, -1, 3}, {-0.3, 0.3, -1}, {0.45f, 0.44f, 0.42f}, 0.2f);
    fill({-2, 2, 2}, {0.5, -0.5, -0.6}, {0.25f, 0.27f, 0.32f}, 0);
    if (mjsBody* base = mjs_findBody(spec, "base_link")) {
        mjsLight* key = mjs_addLight(base, nullptr);
        mjs_setName(key->element, "demo_key");
        key->type = mjLIGHT_SPOT;
        key->mode = mjCAMLIGHT_TRACKCOM;
        set(key->pos, {0.9, -0.9, 1.8});
        set(key->dir, {-0.45, 0.45, -0.77});
        key->cutoff = 30;
        key->exponent = 4;
        set(key->diffuse, {0.6f, 0.58f, 0.55f});
        set(key->specular, {0.3f, 0.3f, 0.3f});
        key->castshadow = 1;
    }
}

// ---------------------------------------------------------------------------------------------
// The script
// ---------------------------------------------------------------------------------------------

namespace {

constexpr float kTwoPi = 6.2831853f;

// Head poses: neck yaw, neck pitch (- raises the neck), nod (+ tips the face down), head roll; rad
struct Head { float yaw, pitch, nod, roll; };
constexpr Head kSleep{0.0f, 0.45f, 0.75f, 0.0f};    // neck down, face down
constexpr Head kProud{0.0f, -0.85f, 0.80f, 0.0f};   // neck up, face level
constexpr Head kWalk{0.0f, -0.45f, 0.42f, 0.0f};    // between the two, while moving

struct Shot { float azimuth, elevation, distance, height; };   // camera: deg (from the robot's heading), deg, m, m above the CoM

struct Cue {   // what the script wants at time t
    const char* caption = "";
    float vx = 0, vy = 0, wz = 0;
    bool sit = false, bob = false;
    Head head = kProud;
    float bodyRoll = 0, bodyPitch = 0, bodyYaw = 0, bodyZ = 0;
    Shot shot{150, -10, 0.9f, 0.02f};
};

float ease(float x) {
    x = std::clamp(x, 0.0f, 1.0f);
    return x * x * (3 - 2 * x);
}
Head mix(const Head& a, const Head& b, float k) {
    return {a.yaw + (b.yaw - a.yaw) * k, a.pitch + (b.pitch - a.pitch) * k, a.nod + (b.nod - a.nod) * k,
            a.roll + (b.roll - a.roll) * k};
}

// The reel, in sim seconds (it's shown from kStart, once startup has seated the robot)
constexpr double kStart = 1.5, kEnd = 66.0;

Cue cueAt(double t) {
    Cue c;
    const float s = static_cast<float>(t);
    if (t < 6) {
        c.caption = "Sleeping"; c.sit = true; c.head = kSleep; c.shot = {115, -8, 0.72f, -0.01f};
    } else if (t < 10.5) {
        c.caption = "Waking up"; c.sit = true; c.shot = {160, -4, 0.62f, 0.08f};
        c.head = mix(kSleep, kProud, ease((s - 6) / 3.2f));
        c.head.roll = 0.25f * ease((s - 8.5f) / 0.8f) * (1 - ease((s - 9.8f) / 0.6f));   // a sleepy tilt
    } else if (t < 13) {
        c.caption = "Standing up"; c.shot = {150, -6, 0.9f, 0.06f};
    } else if (t < 18.5) {
        c.caption = "Looking around"; c.shot = {168, -4, 0.72f, 0.1f};
        const float k = (s - 13) / 5.5f;
        c.head.yaw = 0.75f * std::sin(kTwoPi * k);
        c.head.roll = 0.22f * std::sin(kTwoPi * k);
        c.head.nod = kProud.nod - 0.2f * std::sin(kTwoPi * k * 0.5f);
        c.bodyYaw = 0.12f * std::sin(kTwoPi * k);
    } else if (t < 26) {
        c.caption = "Walking"; c.head = kWalk; c.vx = 0.10f; c.bob = true; c.shot = {125, -5, 0.95f, 0.05f};
    } else if (t < 30.5) {
        c.caption = "Turning on the spot"; c.head = kWalk; c.wz = 0.8f; c.bob = true; c.shot = {150, -8, 1.0f, 0.05f};
    } else if (t < 34) {
        c.caption = "Stepping sideways"; c.vy = 0.07f; c.head = kWalk; c.head.yaw = 0.35f; c.shot = {175, -6, 1.0f, 0.05f};
    } else if (t < 37.5) {
        c.caption = "Stepping sideways"; c.vy = -0.07f; c.head = kWalk; c.head.yaw = -0.35f; c.shot = {175, -6, 1.0f, 0.05f};
    } else if (t < 43) {
        c.caption = "Trotting along"; c.head = kWalk; c.vx = 0.15f; c.bob = true; c.shot = {125, -6, 1.05f, 0.05f};
    } else if (t < 44.5) {
        c.caption = "Trotting along"; c.shot = {135, -6, 1.0f, 0.05f};   // stopping
    } else if (t < 49.5) {
        c.caption = "Dancing"; c.shot = {155 + 35 * std::sin(kTwoPi * (s - 44.5f) / 10), -6, 0.95f, 0.06f};
        const float beat = kTwoPi * (s - 44.5f) * 0.9f;
        c.bodyRoll = 0.08f * std::sin(beat);
        c.bodyPitch = 0.05f * std::sin(2 * beat);
        c.bodyZ = 0.008f * std::sin(2 * beat);
        c.head.roll = -0.3f * std::sin(beat);
        c.head.yaw = 0.25f * std::sin(beat * 0.5f);
    } else if (t < 52.5) {
        c.caption = "Yes!"; c.shot = {165, -2, 0.62f, 0.12f};
        c.head.nod = kProud.nod + 0.28f * std::sin(kTwoPi * (s - 49.5f) * 1.4f);
    } else if (t < 55.5) {
        c.caption = "No..."; c.shot = {165, -2, 0.62f, 0.12f};
        c.head.yaw = 0.42f * std::sin(kTwoPi * (s - 52.5f) * 1.2f);
    } else if (t < 58) {
        c.caption = "Curious"; c.shot = {160, -3, 0.55f, 0.12f};
        c.head.roll = 0.42f * ease((s - 55.5f) / 0.6f);
        c.head.yaw = 0.2f * ease((s - 55.5f) / 0.6f);
        c.bodyPitch = 0.06f * ease((s - 55.5f) / 0.8f);
    } else {
        c.caption = "Going back to sleep"; c.sit = t >= 58.8; c.shot = {120, -7, 0.85f, 0.02f};
        c.head = mix(kProud, kSleep, ease((s - 59.0f) / 3.0f));
    }
    return c;
}

// The eyes' part: what they show and where they look at time t (once per rendered frame)
class EyeScript {
public:
    explicit EyeScript(EyeScreens& screens) : screens_(screens) {}

    void update(double t) {
        using namespace eyes;
        Animator& a = screens_.animator();
        Style asleep = preset(Expression::Sleepy);   // a thin dim line, slowly breathing
        asleep.squash = 0.06f;
        asleep.brightness = 0.2f;
        asleep.breathing = 0.9f;
        const float s = static_cast<float>(t);

        if (t < 7) {
            if (enter(0)) {
                screens_.lookAtCamera = false;
                a.setAutoBlink(false);
                a.setSaccades(false);
                a.setStyle(asleep);
                a.setGaze(0, -0.15f, 0);
                a.snap();
            }
        } else if (t < 8.6) {                       // waking: a dim, drowsy U
            if (enter(1)) { a.setMorphMs(1200); a.setExpression(Expression::Sleepy); }
        } else if (t < 9.8) {                       // opening up, blinking it off
            if (enter(2)) {
                a.setMorphMs(450);
                Style dim = preset(Expression::Neutral);
                dim.brightness = 0.75f;
                a.setStyle(dim);
                a.setGaze(0, 0, 0);
            }
            if (t > 8.9 && blinks_ == 0) { a.blink(); ++blinks_; }
            if (t > 9.35 && blinks_ == 1) { a.blink(); ++blinks_; }
        } else if (t < 10.5) {                      // awake: looks at you
            if (enter(3)) {
                a.setExpression(Expression::Neutral);
                a.setAutoBlink(true);
                a.setSaccades(true);
                screens_.lookAtCamera = true;
            }
        } else if (t < 13) {                        // standing up: concentrating on the job
            if (enter(4)) { a.setExpression(Expression::Focused); screens_.lookAtCamera = false; a.setGaze(0, -0.3f, 0); }
        } else if (t < 18.5) {                      // looking around: the eyes lead the head
            if (enter(5)) { a.setExpression(Expression::Neutral); a.setSaccades(false); }
            const float k = (s - 13) / 5.5f;
            a.setGaze(0.85f * std::sin(kTwoPi * (k + 0.06f)), 0.15f * std::sin(kTwoPi * (k * 0.5f + 0.03f)), 0);
        } else if (t < 26) {                        // walking: happy, eyes on the road
            if (enter(6)) { a.setExpression(Expression::Happy); a.setSaccades(true); a.setGaze(0, 0.05f, 0); }
        } else if (t < 30.5) {                      // turning left: look into the turn
            if (enter(7)) { a.setExpression(Expression::Neutral); a.setGaze(0.7f, 0, 0); }
        } else if (t < 34) {                        // stepping to its left, then right: look where it's going
            if (enter(8)) { a.setMode(Mode::Listening); a.setGaze(0.75f, 0, 0); }
        } else if (t < 37.5) {
            if (enter(9)) a.setGaze(-0.75f, 0, 0);
        } else if (t < 44.5) {                      // trotting: determined, amber
            if (enter(10)) { a.setExpression(Expression::Focused); a.setMode(Mode::Charging); a.setGaze(0, 0, 0); }
        } else if (t < 49.5) {                      // dancing: happy, colours on the beat
            if (enter(11)) { a.setExpression(Expression::Happy); a.setMorphMs(250); a.setSaccades(false); }
            const float beat = kTwoPi * (s - 44.5f) * 0.9f;
            a.setColour(std::fmod(72.0f * (s - 44.5f) * 0.9f * 5.0f, 360.0f), 0.85f);
            a.setGaze(0.35f * std::sin(beat * 0.5f), 0.1f * std::sin(beat), 0);
        } else if (t < 52.5) {                      // yes!
            if (enter(12)) { a.setMorphMs(450); a.setExpression(Expression::Happy); a.setSaccades(true); screens_.lookAtCamera = true; }
        } else if (t < 55.5) {                      // no...
            if (enter(13)) a.setExpression(Expression::Sad);
        } else if (t < 58) {                        // curious: wide eyes, close up, so they cross a little
            if (enter(14)) a.setExpression(Expression::Surprised);
        } else if (t < 61) {                        // getting sleepy
            if (enter(15)) {
                a.setMorphMs(1400);
                a.setExpression(Expression::Sleepy);
                a.setSaccades(false);
                screens_.lookAtCamera = false;
                a.setGaze(0, -0.2f, 0);
            }
        } else {                                    // asleep
            if (enter(16)) { a.setAutoBlink(false); a.setMorphMs(1800); a.setStyle(asleep); }
        }
    }

private:
    bool enter(int segment) {
        if (segment_ == segment) return false;
        segment_ = segment;
        return true;
    }
    EyeScreens& screens_;
    int segment_ = -1;
    int blinks_ = 0;
};

FILE* openPipe(const std::string& cmd) {
#ifdef _WIN32
    return _popen(cmd.c_str(), "wb");
#else
    return popen(cmd.c_str(), "w");
#endif
}
void closePipe(FILE* p) {
#ifdef _WIN32
    _pclose(p);
#else
    pclose(p);
#endif
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Playing it
// ---------------------------------------------------------------------------------------------

int runDemo(DemoSim& sim, const std::string& outPath) {
    mjModel* m = sim.m;
    mjData* d = sim.d;
    enum class Out { Window, Video, None };
    const Out out = outPath.empty() ? Out::Window : outPath == "-" ? Out::None : Out::Video;
    constexpr int FPS = 30;
    const int base = mj_name2id(m, mjOBJ_BODY, "base_link");
    const mjtNum startHeight = d->xpos[3 * base + 2];

    // Startup seats it, and it stays seated (asleep) until the script stands it up
    sim.gait.engine().params().stand_on_startup = false;
    sim.eyes.scripted = true;
    EyeScript eyeScript(sim.eyes);

    GLFWwindow* window = nullptr;
    FILE* pipe = nullptr;
    std::vector<unsigned char> frame;
    mjvOption opt;
    mjvScene scn;
    mjrContext con;
    mjvCamera cam;
    int W = m->vis.global.offwidth, H = m->vis.global.offheight;
    if (out != Out::None) {
        if (!glfwInit()) mju_error("Could not initialise GLFW");
        if (out == Out::Video) {
            glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
            window = glfwCreateWindow(64, 64, "Draxi", nullptr, nullptr);
        } else {
            glfwWindowHint(GLFW_SAMPLES, 4);
            window = glfwCreateWindow(1280, 720, "Draxi demo", nullptr, nullptr);
        }
        if (!window) mju_error("Could not create a window");
        glfwMakeContextCurrent(window);
        glfwSwapInterval(1);
        mjv_defaultOption(&opt);
        mjv_defaultScene(&scn);
        mjr_defaultContext(&con);
        mjv_makeScene(m, &scn, 4000);
        mjr_makeContext(m, &con, mjFONTSCALE_150);
        scn.flags[mjRND_SHADOW] = 1;
        scn.flags[mjRND_REFLECTION] = 1;
        scn.flags[mjRND_SKYBOX] = 1;
        mjv_defaultCamera(&cam);
        cam.type = mjCAMERA_FREE;
        if (out == Out::Video) {
            mjr_setBuffer(mjFB_OFFSCREEN, &con);
            pipe = openPipe("ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s " + std::to_string(W) + "x" +
                            std::to_string(H) + " -r " + std::to_string(FPS) +
                            " -i - -vf vflip -c:v libx264 -preset slow -pix_fmt yuv420p -crf 17 \"" + outPath + "\"");
            if (!pipe) {
                std::fprintf(stderr, "Could not start ffmpeg\n");
                return EXIT_FAILURE;
            }
            frame.resize(static_cast<size_t>(W) * H * 3);
        }
        std::printf("Demo: %s\n", out == Out::Video ? ("recording " + outPath).c_str() : "playing (close the window to stop)");
    }

    // Smoothed state: the head, body pose and camera follow the script with a little lag
    Head head = kSleep;
    float roll = 0, pitch = 0, yaw = 0, z = 0;
    bool posing = false;
    float lastV[3] = {-1, -1, -1};
    Shot shot = cueAt(0).shot;
    mjtNum look[3] = {d->subtree_com[3 * base], d->subtree_com[3 * base + 1], d->subtree_com[3 * base + 2]};
    double heading = 0, lastAz = 0;
    bool haveHeading = false;
    bool seated = true, fell = false;
    const char* lastCaption = "";
    double nextFrame = kStart, wallStart = -1;
    const float dt = static_cast<float>(1.0 / sim.controlHz);
    long tick = 0;

    while (d->time < kEnd) {
        if (tick++ % sim.controlEvery == 0) {
            const Cue c = cueAt(d->time);
            const float a = 1 - std::exp(-dt / 0.12f), b = 1 - std::exp(-dt / 0.35f);
            head = mix(head, c.head, a);
            roll += (c.bodyRoll - roll) * b;
            pitch += (c.bodyPitch - pitch) * b;
            yaw += (c.bodyYaw - yaw) * b;
            z += (c.bodyZ - z) * b;
            if (d->time > 1.05) {   // after the engine's startup has seated it
                sim.gait.setHeadPose({head.yaw, head.pitch, head.nod, head.roll});
                sim.gait.setBob(c.bob);
                const bool wantPose = std::abs(roll) + std::abs(pitch) + std::abs(yaw) + std::abs(z) > 1e-3f;
                if (wantPose || posing) sim.gait.engine().setBodyPose(roll, pitch, yaw, gait_core::Vec3(0, 0, z));
                posing = wantPose;
                if (c.sit != seated) {
                    sim.gait.engine().sit(c.sit);
                    seated = c.sit;
                }
                if (c.vx != lastV[0] || c.vy != lastV[1] || c.wz != lastV[2]) {
                    sim.gait.setVelocity(c.vx, c.vy, c.wz);
                    lastV[0] = c.vx; lastV[1] = c.vy; lastV[2] = c.wz;
                }
            }
            if (std::strcmp(c.caption, lastCaption)) {
                std::printf("t = %5.2f s  %s\n", d->time, c.caption);
                lastCaption = c.caption;
            }
        }
        sim.step();
        if (!fell) {
            if (const char* why = sim.fallen(base, startHeight * 0.5)) {
                if (std::strncmp(why, "head", 4) && std::strncmp(why, "neck", 4)) {   // a sleeping head may rest low
                    std::printf("FELL at t = %.2f s: %s\n", d->time, why);
                    fell = true;
                }
            }
        }
        if (out == Out::None || d->time + 1e-9 < nextFrame) continue;
        nextFrame += 1.0 / FPS;

        Cue c = cueAt(d->time);
        // Camera angles are from the robot's heading (smoothed), so a shot frames the same side of it
        const mjtNum* q = d->xquat + 4 * base;
        const double h = std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3])) * 180 / mjPI;
        if (!haveHeading) heading = h;
        heading += std::remainder(h - heading, 360.0) * (1 - std::exp(-1.0 / FPS / 0.8));
        double az = c.shot.azimuth + heading;
        if (!haveHeading) lastAz = az;
        az = lastAz + std::remainder(az - lastAz, 360.0);   // the short way round
        lastAz = az;
        c.shot.azimuth = static_cast<float>(az);
        if (!haveHeading) shot.azimuth = c.shot.azimuth;
        haveHeading = true;
        const float k = 1 - std::exp(-1.0f / FPS / 0.9f);
        shot.azimuth += (c.shot.azimuth - shot.azimuth) * k;
        shot.elevation += (c.shot.elevation - shot.elevation) * k;
        shot.distance += (c.shot.distance - shot.distance) * k;
        shot.height += (c.shot.height - shot.height) * k;
        for (int i = 0; i < 3; ++i) look[i] += (d->subtree_com[3 * base + i] - look[i]) * (1 - std::exp(-1.0 / FPS / 0.5));
        cam.lookat[0] = look[0];
        cam.lookat[1] = look[1];
        cam.lookat[2] = look[2] + shot.height;
        cam.azimuth = shot.azimuth;
        cam.elevation = shot.elevation;
        cam.distance = shot.distance;

        if (out == Out::Window) {
            if (glfwWindowShouldClose(window)) break;
            glfwGetFramebufferSize(window, &W, &H);
        }
        const mjrRect viewport = {0, 0, W, H};
        mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);
        eyeScript.update(d->time);
        sim.eyes.update(d, &scn, &con);
        mjr_render(viewport, &scn, &con);
        mjr_overlay(mjFONT_BIG, mjGRID_BOTTOMLEFT, viewport, c.caption, nullptr, &con);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport, "Draxi  -  MuJoCo sim", nullptr, &con);
        if (out == Out::Video) {
            mjr_readPixels(frame.data(), nullptr, viewport, &con);
            std::fwrite(frame.data(), 1, frame.size(), pipe);
        } else {
            // Real time: hold each frame until its time comes (or run behind, if the PC can't keep up)
            if (wallStart < 0) wallStart = glfwGetTime() - (d->time - kStart);
            while (glfwGetTime() - wallStart < d->time - kStart && !glfwWindowShouldClose(window)) glfwPollEvents();
            glfwSwapBuffers(window);
            glfwPollEvents();
        }
    }

    if (out != Out::None) {
        if (pipe) closePipe(pipe);
        mjv_freeScene(&scn);
        mjr_freeContext(&con);
        glfwTerminate();
        if (out == Out::Video) std::printf("Recorded %s\n", outPath.c_str());
    }
    std::printf(fell ? "Demo done: Draxi fell over\n" : "Demo done: Draxi stayed up\n");
    return fell ? EXIT_FAILURE : EXIT_SUCCESS;
}

}  // namespace draxi
