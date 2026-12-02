// Draxi's eyes: a glowing ring per round AMOLED screen, described by a handful of numbers (Style)
// that the Animator blends between, and a renderer that draws one eye into a pixel buffer.
//
// The same code runs in the MuJoCo sim (into the screens' textures) and on the eye boards (into the
// display's framebuffer), so an expression tuned in the sim looks the same on the robot. No heap, no
// exceptions, float maths only. The shapes and presets match the Eye Lab page.
//
// Screen coordinates are as seen facing the robot: x to the right, y down, (0, 0) the top-left
// corner. Sizes in Style are pixels on the 466 x 466 panel; the renderer scales to any resolution.
#pragma once

#include <cstdint>

#include "draxi/eye_command.hpp"  // Expression, Mode and EyeCommand

namespace draxi::eyes {

constexpr int kScreenPx = 466;  // the panel's resolution, which Style's pixel sizes are for

// One look of the ring. Every field blends smoothly from one Style to the next.
struct Style {
    float radiusPx;     // ring radius
    float thicknessPx;  // stroke width
    float arcDeg;       // how much of the ring is drawn: 360 = full ring, 180 = half
    float facingDeg;    // where the middle of the arc points: 0 = top (an n), 180 = bottom (a U)
    float tiltDeg;      // turns the two eyes' arcs opposite ways, for angry and sad
    float squash;       // vertical scale: < 1 flattens the ring
    float hueDeg;       // colour, 0..360
    float saturation;   // 0..1
    float brightness;   // 0..1
    float glowPx;       // how far the halo spreads
    float glowAmount;   // halo strength, 0..1
    float hotCore;      // how white the middle of the stroke burns, 0..1
    float breathing;    // slow brightness pulse, 0..1
    float gazeBiasY;    // where the expression looks by itself, -1 (down) .. 1 (up)
};

const Style& preset(Expression e);
const char* name(Expression e);

struct ModeColour {
    float hueDeg;
    float saturation;
};
ModeColour modeColour(Mode mode);
const char* name(Mode mode);

// Which eye. Positive is the robot's right eye, which is on your left when you face the robot.
enum class Side : int8_t { RobotRight = 1, RobotLeft = -1 };

// One eye's ring for one frame, ready to draw: in pixels of the buffer it is drawn into
struct Ring {
    float cx, cy;        // centre
    float rx, ry;        // radii
    float thickness;
    float arcDeg, facingDeg;
    float glowPx, glowAmount, hotCore;
    float r, g, b;       // colour at full brightness, 0..1
    float brightness;    // 0..1, breathing included
};

struct AnimatorConfig {
    float eyeSpacingMm = 76.0f;    // between the screen centres (Draxi's head: openings at y = +/-38 mm)
    float crossEyeGain = 2.0f;     // > 1 exaggerates how far the eyes turn in for near things
    float fullTravelDeg = 35.0f;   // a gaze this far off-centre puts the ring at the edge of the screen
    float morphMs = 450.0f;        // time to (95 % of the way to) a new Style
};

class Animator {
public:
    explicit Animator(const AnimatorConfig& config = {}, uint32_t seed = 0x9E3779B9u);

    void setStyle(const Style& style);           // blend to this look
    void setExpression(Expression expression);   // blend to a preset, its colour included
    void setColour(float hueDeg, float saturation);
    void setMode(Mode mode) { const ModeColour c = modeColour(mode); setColour(c.hueDeg, c.saturation); }
    void setMorphMs(float ms) { config_.morphMs = ms < 20.0f ? 20.0f : ms; }

    // Where to look. setGaze: -1..1 on each axis, as seen facing the robot (x > 0 is your right, the
    // robot's left; y > 0 up), with the distance to what it looks at for crossing the eyes (<= 0 or
    // very large is far). lookAt: a point in the eyes' frame (x forward, y robot's left, z up,
    // metres, origin midway between the screens), which works out both.
    void setGaze(float x, float y, float distanceM);
    void lookAt(float x, float y, float z);

    void blink();
    void setAutoBlink(bool on) { autoBlink_ = on; }
    void setSaccades(bool on) { saccades_ = on; }  // small random flicks of the gaze
    void snap();                                   // jump straight to the targets, no blending

    void update(float dt);  // advance by dt seconds

    // The ring to draw this frame for one eye, in a buffer screenPx pixels across
    Ring ring(Side side, int screenPx = kScreenPx) const;

    const Style& target() const { return target_; }
    const Style& current() const { return current_; }

private:
    float random01();  // uniform 0..1

    AnimatorConfig config_;
    Style target_, current_;
    float gazeX_ = 0, gazeY_ = 0, vergenceDeg_ = 0;          // targets
    float curGazeX_ = 0, curGazeY_ = 0, curVergenceDeg_ = 0;  // blended
    float saccX_ = 0, saccY_ = 0, saccTargetX_ = 0, saccTargetY_ = 0;
    float blinkPhase_ = -1, blinkScale_ = 1;
    float nextBlink_ = 2.5f, nextSaccade_ = 1.2f;
    float time_ = 0;
    bool autoBlink_ = true, saccades_ = true;
    uint32_t rng_;
};

// Who drives the eyes. Behaviour code (on the robot; the keys and the camera in the sim) sets the
// base look. A playing animation's eye tracks (an EyeCommand, from GaitController::eyeCommand) take
// over field by field while they say something, and the base look comes back when they stop.
class EyeDirector {
public:
    explicit EyeDirector(Animator& animator) : animator_(animator) {}

    // The base look
    void setExpression(Expression e) { base_.expression = e; }
    void setMode(int mode) { base_.mode = mode; }   // a Mode, or -1 for the expression's own colour
    void setGaze(float x, float y, float distanceM);  // as Animator::setGaze
    void lookAt(float x, float y, float z);           // as Animator::lookAt
    void blink() { animator_.blink(); }

    // Call once a frame, before Animator::update, with the animation's command (nullptr if there's
    // none): passes on to the animator whatever is to change
    void update(const EyeCommand* animation);

    // What the eyes are showing now (the animation's, while it overrides them)
    Expression expression() const { return shown_.expression; }
    int mode() const { return shown_.mode; }
    bool animated() const { return animated_; }

private:
    struct Look {
        Expression expression = Expression::Neutral;
        int mode = -1;
    };
    Animator& animator_;
    Look base_, shown_;
    bool started_ = false, animated_ = false;
    bool baseLookAt_ = false;
    float gaze_[3] = {0, 0, 0};   // the base gaze: x, y, distance; or the point to look at
    uint8_t blinks_ = 0;
    bool haveBlinks_ = false;
};

// ---------------------------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------------------------

// Inclusive pixel rectangle; empty when x1 < x0
struct Rect {
    int x0 = 0, y0 = 0, x1 = -1, y1 = -1;
    bool empty() const { return x1 < x0 || y1 < y0; }
};
Rect unite(const Rect& a, const Rect& b);

enum class PixelFormat : uint8_t {
    RGB888,         // 3 bytes, R G B
    RGB565,         // uint16 in the CPU's byte order
    RGB565Swapped,  // uint16 with its bytes swapped, as many SPI/QSPI panels take it
};

// Draws one eye into a square buffer screenPx pixels across (row 0 at the top). Clears `clear` to
// black first (pass the rectangle the previous frame returned), then draws every pixel inside the
// ring's bounding box and returns that box. The panel's round edge is respected: pixels outside the
// circle are never lit. Send the union of `clear` and the result to the display.
Rect renderEye(const Ring& ring, uint8_t* pixels, int screenPx, PixelFormat format, Rect clear = {});

void hsvToRgb(float hueDeg, float saturation, float value, float& r, float& g, float& b);

}  // namespace draxi::eyes
