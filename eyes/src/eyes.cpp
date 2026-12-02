#include "draxi/eyes.hpp"

#include <cmath>

namespace draxi::eyes {

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;
constexpr float kFarM = 1.99f;  // at or past this, the eyes don't cross at all

//                    radius thick  arc  facing tilt squash  hue   sat  bright glow  amount core  breathe gazeY
constexpr Style kPresets[] = {
    /* Neutral   */ {120, 22, 360, 180,   0, 1.00f, 192, 0.85f, 1.00f, 26, 0.50f, 0.35f, 0.12f,  0.00f},
    /* Surprised */ {165, 13, 360, 180,   0, 1.06f, 192, 0.70f, 1.00f, 36, 0.60f, 0.50f, 0.00f,  0.05f},
    /* Focused   */ { 76, 26, 360, 180,   0, 0.92f, 192, 0.95f, 1.00f, 16, 0.45f, 0.45f, 0.00f,  0.00f},
    /* Happy     */ {112, 24, 170,   0,   0, 0.85f,  42, 0.85f, 1.00f, 28, 0.55f, 0.40f, 0.15f,  0.12f},
    /* Sleepy    */ {116, 18, 180, 180,   0, 0.50f, 222, 0.70f, 0.50f, 22, 0.40f, 0.20f, 0.40f, -0.30f},
    /* Sad       */ {104, 18, 290, 180, -38, 0.90f, 218, 0.80f, 0.70f, 24, 0.45f, 0.25f, 0.10f, -0.35f},
    /* Angry     */ {100, 26, 285, 180,  38, 0.88f,   6, 0.95f, 1.00f, 30, 0.60f, 0.45f, 0.00f, -0.05f},
};
constexpr const char* kExpressionTitles[] = {"Neutral", "Surprised", "Focused", "Happy", "Sleepy", "Sad", "Angry"};
static_assert(sizeof(kPresets) / sizeof(kPresets[0]) == static_cast<int>(Expression::Count), "one preset per expression");

constexpr ModeColour kModes[] = {{192, 0.85f}, {150, 0.75f}, {270, 0.60f}, {38, 0.90f}, {0, 0.95f}};
constexpr const char* kModeTitles[] = {"Idle", "Listening", "Thinking", "Charging", "Alert"};
static_assert(sizeof(kModes) / sizeof(kModes[0]) == static_cast<int>(Mode::Count), "one colour per mode");

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float lerp(float a, float b, float k) { return a + (b - a) * k; }

// Blends angles in degrees the short way round
float lerpAngle(float a, float b, float k) {
    float d = std::fmod(b - a + 540.0f, 360.0f) - 180.0f;
    if (d < -180.0f) d += 360.0f;
    float r = std::fmod(a + d * k + 360.0f, 360.0f);
    return r < 0 ? r + 360.0f : r;
}

void blendStyle(Style& cur, const Style& tgt, float k) {
    cur.radiusPx = lerp(cur.radiusPx, tgt.radiusPx, k);
    cur.thicknessPx = lerp(cur.thicknessPx, tgt.thicknessPx, k);
    cur.arcDeg = lerp(cur.arcDeg, tgt.arcDeg, k);
    cur.facingDeg = lerpAngle(cur.facingDeg, tgt.facingDeg, k);
    cur.tiltDeg = lerp(cur.tiltDeg, tgt.tiltDeg, k);
    cur.squash = lerp(cur.squash, tgt.squash, k);
    cur.hueDeg = lerpAngle(cur.hueDeg, tgt.hueDeg, k);
    cur.saturation = lerp(cur.saturation, tgt.saturation, k);
    cur.brightness = lerp(cur.brightness, tgt.brightness, k);
    cur.glowPx = lerp(cur.glowPx, tgt.glowPx, k);
    cur.glowAmount = lerp(cur.glowAmount, tgt.glowAmount, k);
    cur.hotCore = lerp(cur.hotCore, tgt.hotCore, k);
    cur.breathing = lerp(cur.breathing, tgt.breathing, k);
    cur.gazeBiasY = lerp(cur.gazeBiasY, tgt.gazeBiasY, k);
}

}  // namespace

const Style& preset(Expression e) { return kPresets[static_cast<int>(e) % static_cast<int>(Expression::Count)]; }
const char* name(Expression e) { return kExpressionTitles[static_cast<int>(e) % static_cast<int>(Expression::Count)]; }
ModeColour modeColour(Mode m) { return kModes[static_cast<int>(m) % static_cast<int>(Mode::Count)]; }
const char* name(Mode m) { return kModeTitles[static_cast<int>(m) % static_cast<int>(Mode::Count)]; }

void hsvToRgb(float h, float s, float v, float& r, float& g, float& b) {
    h = std::fmod(h, 360.0f);
    if (h < 0) h += 360.0f;
    h /= 60.0f;
    const int i = static_cast<int>(h);
    const float f = h - static_cast<float>(i);
    const float p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
    switch (i % 6) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
    }
}

// ---------------------------------------------------------------------------------------------
// Animator
// ---------------------------------------------------------------------------------------------

Animator::Animator(const AnimatorConfig& config, uint32_t seed)
    : config_(config), target_(kPresets[0]), current_(kPresets[0]), rng_(seed ? seed : 1) {}

void Animator::setStyle(const Style& style) { target_ = style; }
void Animator::setExpression(Expression expression) { target_ = preset(expression); }

void Animator::setColour(float hueDeg, float saturation) {
    target_.hueDeg = hueDeg;
    target_.saturation = clampf(saturation, 0, 1);
}

void Animator::setGaze(float x, float y, float distanceM) {
    gazeX_ = clampf(x, -1, 1);
    gazeY_ = clampf(y, -1, 1);
    const bool far = !(distanceM > 0) || distanceM >= kFarM;
    // The angle each eye turns in to meet at that distance
    vergenceDeg_ = far ? 0.0f : std::atan(0.0005f * config_.eyeSpacingMm / distanceM) / kDeg;
}

void Animator::lookAt(float x, float y, float z) {
    const float yawDeg = std::atan2(y, x) / kDeg;                       // + to the robot's left
    const float pitchDeg = std::atan2(z, std::sqrt(x * x + y * y)) / kDeg;  // + up
    // The robot's left is your right when you face it, which is +x on the screen
    setGaze(yawDeg / config_.fullTravelDeg, pitchDeg / config_.fullTravelDeg, std::sqrt(x * x + y * y + z * z));
}

void Animator::blink() {
    if (blinkPhase_ < 0) blinkPhase_ = 0;
}

void Animator::snap() {
    current_ = target_;
    curGazeX_ = gazeX_;
    curGazeY_ = gazeY_;
    curVergenceDeg_ = vergenceDeg_;
}

float Animator::random01() {
    // xorshift32: small, deterministic, the same on every platform
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return static_cast<float>(rng_ >> 8) * (1.0f / 16777216.0f);
}

void Animator::update(float dt) {
    dt = clampf(dt, 0, 0.1f);
    time_ += dt;

    // Exponential blends that get 95 % of the way in morphMs (the gaze about three times faster)
    const float k = 1 - std::exp(-dt * 3000.0f / config_.morphMs);
    const float morphGaze = config_.morphMs * 0.35f;
    const float kGaze = 1 - std::exp(-dt * 3000.0f / (morphGaze < 60.0f ? 60.0f : morphGaze));
    blendStyle(current_, target_, k);
    // Turning a full ring is invisible, so jump: the gap then opens where the new look wants it
    if (current_.arcDeg > 350.0f) current_.facingDeg = target_.facingDeg;
    curGazeX_ = lerp(curGazeX_, gazeX_, kGaze);
    curGazeY_ = lerp(curGazeY_, gazeY_, kGaze);
    curVergenceDeg_ = lerp(curVergenceDeg_, vergenceDeg_, kGaze);

    // Blinks: squash to a line in 80 ms and open again in 120 ms; sometimes a double blink
    if (autoBlink_) {
        nextBlink_ -= dt;
        if (nextBlink_ <= 0) {
            blink();
            nextBlink_ = random01() < 0.15f ? 0.32f : 2.0f + 4.0f * random01();
        }
    }
    blinkScale_ = 1;
    if (blinkPhase_ >= 0) {
        blinkPhase_ += dt / 0.2f;
        if (blinkPhase_ >= 1) {
            blinkPhase_ = -1;
        } else {
            const float p = blinkPhase_;
            const float s = p < 0.4f ? 1 - p / 0.4f : (p - 0.4f) / 0.6f;
            blinkScale_ = std::fmax(0.02f, s * s * (3 - 2 * s));
        }
    }

    // Saccades: a small new offset every 0.7-2.7 s, reached in a few tens of milliseconds
    if (saccades_) {
        nextSaccade_ -= dt;
        if (nextSaccade_ <= 0) {
            saccTargetX_ = (random01() - 0.5f) * 0.16f;
            saccTargetY_ = (random01() - 0.5f) * 0.12f;
            nextSaccade_ = 0.7f + 2.0f * random01();
        }
    } else {
        saccTargetX_ = saccTargetY_ = 0;
    }
    const float kSacc = 1 - std::exp(-dt * 40.0f);
    saccX_ = lerp(saccX_, saccTargetX_, kSacc);
    saccY_ = lerp(saccY_, saccTargetY_, kSacc);
}

Ring Animator::ring(Side side, int screenPx) const {
    const Style& s = current_;
    const float sideSign = static_cast<float>(static_cast<int>(side));
    const float half = 0.5f * kScreenPx;
    const float rx = s.radiusPx;
    const float ry = std::fmax(0.6f, s.radiusPx * s.squash * blinkScale_);

    // How far the ring's centre can move and still keep the whole ring on the screen
    const float reach = std::fmax(rx, ry) + 0.5f * s.thicknessPx + 6.0f;
    const float travel = std::fmax(0.0f, half - reach);
    // Each eye turns in (towards the other) for near things: the robot's right eye is on your left,
    // so it moves right (+x)
    const float inward = sideSign * config_.crossEyeGain * (curVergenceDeg_ / config_.fullTravelDeg) * travel;
    float ox = (curGazeX_ + saccX_) * travel + inward;
    float oy = clampf(curGazeY_ + s.gazeBiasY + saccY_, -1, 1) * travel;
    const float len = std::sqrt(ox * ox + oy * oy);
    if (len > travel && len > 0) {
        ox *= travel / len;
        oy *= travel / len;
    }

    const float scale = static_cast<float>(screenPx) / kScreenPx;
    Ring r{};
    r.cx = (half + ox) * scale;
    r.cy = (half - oy) * scale;
    r.rx = rx * scale;
    r.ry = ry * scale;
    r.thickness = s.thicknessPx * scale;
    r.arcDeg = s.arcDeg;
    r.facingDeg = s.facingDeg + sideSign * s.tiltDeg;
    r.glowPx = s.glowPx * scale;
    r.glowAmount = s.glowAmount;
    r.hotCore = s.hotCore;
    hsvToRgb(s.hueDeg, clampf(s.saturation, 0, 1), 1, r.r, r.g, r.b);
    const float pulse = 1 - s.breathing * 0.45f * 0.5f * (1 - std::cos(time_ * 2 * kPi / 3.2f));
    r.brightness = clampf(s.brightness, 0, 1) * pulse;
    return r;
}

// ---------------------------------------------------------------------------------------------
// EyeDirector
// ---------------------------------------------------------------------------------------------

void EyeDirector::setGaze(float x, float y, float distanceM) {
    baseLookAt_ = false;
    gaze_[0] = x;
    gaze_[1] = y;
    gaze_[2] = distanceM;
}

void EyeDirector::lookAt(float x, float y, float z) {
    baseLookAt_ = true;
    gaze_[0] = x;
    gaze_[1] = y;
    gaze_[2] = z;
}

void EyeDirector::update(const EyeCommand* animation) {
    const bool on = animation != nullptr && animation->active;
    animated_ = on;

    Look want = base_;
    if (on && animation->expression >= 0 && animation->expression < static_cast<int>(Expression::Count)) {
        want.expression = static_cast<Expression>(animation->expression);
    }
    if (on && animation->mode >= 0 && animation->mode < static_cast<int>(Mode::Count)) want.mode = animation->mode;
    if (!started_ || want.expression != shown_.expression || want.mode != shown_.mode) {
        animator_.setExpression(want.expression);
        if (want.mode >= 0) animator_.setMode(static_cast<Mode>(want.mode));
        shown_ = want;
        started_ = true;
    }

    if (on && animation->hasGaze) {
        animator_.setGaze(animation->gazeX, animation->gazeY, 0);
    } else if (baseLookAt_) {
        animator_.lookAt(gaze_[0], gaze_[1], gaze_[2]);
    } else {
        animator_.setGaze(gaze_[0], gaze_[1], gaze_[2]);
    }

    // Blinks are counted, so none is lost between frames and none fires on the first one seen
    if (animation) {
        if (haveBlinks_ && animation->blinks != blinks_) animator_.blink();
        blinks_ = animation->blinks;
        haveBlinks_ = true;
    }
}

// ---------------------------------------------------------------------------------------------
// Renderer
// ---------------------------------------------------------------------------------------------

Rect unite(const Rect& a, const Rect& b) {
    if (a.empty()) return b;
    if (b.empty()) return a;
    Rect r;
    r.x0 = a.x0 < b.x0 ? a.x0 : b.x0;
    r.y0 = a.y0 < b.y0 ? a.y0 : b.y0;
    r.x1 = a.x1 > b.x1 ? a.x1 : b.x1;
    r.y1 = a.y1 > b.y1 ? a.y1 : b.y1;
    return r;
}

namespace {

// Unsigned distance from (px, py) to the ellipse x^2/a^2 + y^2/b^2 = 1, and the closest point as a
// direction on the unit circle (cx, cy), which says where along the ellipse it is. The "trig-free"
// iteration, which copes with very flat ellipses (blinks): one step is close enough for the glow,
// and two more are taken only near the stroke, where the edge has to be exact.
float ellipseDistance(float px, float py, float a, float b, float nearPx, float& cx, float& cy) {
    const float ax = std::fabs(px), ay = std::fabs(py);
    float tx = 0.70710678f, ty = 0.70710678f;
    const float a2b2 = a * a - b * b;
    float d = 0;
    for (int i = 0; i < 3; ++i) {
        const float x = a * tx, y = b * ty;
        const float ex = a2b2 * tx * tx * tx / a, ey = -a2b2 * ty * ty * ty / b;
        const float rx = x - ex, ry = y - ey, qx = ax - ex, qy = ay - ey;
        const float r = std::sqrt(rx * rx + ry * ry);
        float q = std::sqrt(qx * qx + qy * qy);
        if (q < 1e-9f) q = 1e-9f;
        tx = clampf((qx * r / q + ex) / a, 0, 1);
        ty = clampf((qy * r / q + ey) / b, 0, 1);
        const float t = std::sqrt(tx * tx + ty * ty);
        tx /= t;
        ty /= t;
        const float dx = ax - a * tx, dy = ay - b * ty;
        d = std::sqrt(dx * dx + dy * dy);
        if (i == 0 && d > nearPx) break;
    }
    cx = px < 0 ? -tx : tx;
    cy = py < 0 ? -ty : ty;
    return d;
}

template <PixelFormat F>
inline void put(uint8_t* pixels, int index, float r, float g, float b) {
    const int R = static_cast<int>(r > 255.0f ? 255.0f : r);
    const int G = static_cast<int>(g > 255.0f ? 255.0f : g);
    const int B = static_cast<int>(b > 255.0f ? 255.0f : b);
    if constexpr (F == PixelFormat::RGB888) {
        uint8_t* p = pixels + 3 * index;
        p[0] = static_cast<uint8_t>(R);
        p[1] = static_cast<uint8_t>(G);
        p[2] = static_cast<uint8_t>(B);
    } else {
        uint16_t v = static_cast<uint16_t>(((R & 0xF8) << 8) | ((G & 0xFC) << 3) | (B >> 3));
        if constexpr (F == PixelFormat::RGB565Swapped) v = static_cast<uint16_t>((v >> 8) | (v << 8));
        reinterpret_cast<uint16_t*>(pixels)[index] = v;
    }
}

Rect clip(Rect r, int n) {
    if (r.x0 < 0) r.x0 = 0;
    if (r.y0 < 0) r.y0 = 0;
    if (r.x1 > n - 1) r.x1 = n - 1;
    if (r.y1 > n - 1) r.y1 = n - 1;
    return r;
}

template <PixelFormat F>
Rect render(const Ring& e, uint8_t* pixels, int n, Rect clear) {
    clear = clip(clear, n);
    for (int y = clear.y0; y <= clear.y1 && !clear.empty(); ++y) {
        for (int x = clear.x0; x <= clear.x1; ++x) put<F>(pixels, y * n + x, 0, 0, 0);
    }

    const float R = 0.5f * static_cast<float>(n), R2 = R * R;
    const float ht = std::fmax(0.5f, 0.5f * e.thickness);
    const float glow = std::fmax(0.5f, e.glowPx);
    // Past this distance from the stroke the glow is under ~1.5/255: nothing to draw
    const float cutoff = e.glowAmount > 0.006f ? std::fmax(1.0f, glow * std::log(e.glowAmount * 255.0f / 1.5f)) : 1.0f;
    const float pad = ht + cutoff + 2;
    const float rx = std::fmax(0.5f, e.rx), ry = std::fmax(0.5f, e.ry);

    Rect box;
    box.x0 = static_cast<int>(std::floor(e.cx - rx - pad));
    box.x1 = static_cast<int>(std::ceil(e.cx + rx + pad));
    box.y0 = static_cast<int>(std::floor(e.cy - ry - pad));
    box.y1 = static_cast<int>(std::ceil(e.cy + ry + pad));
    box = clip(box, n);
    if (box.empty()) return box;

    const bool fullRing = e.arcDeg >= 359.5f;
    const bool circle = std::fabs(rx - ry) < 0.01f * rx;  // no squash: the distance is exact and cheap
    const float halfArc = 0.5f * e.arcDeg * kDeg, phi = e.facingDeg * kDeg;
    // A point is on the drawn arc when its direction is within halfArc of the arc's middle
    const float midX = std::sin(phi), midY = std::cos(phi), cosHalfArc = std::cos(halfArc);
    const float nearPx = ht + 4.0f;
    // Arc end points; angles run clockwise from the top, with y up
    const float e1x = rx * std::sin(phi - halfArc), e1y = ry * std::cos(phi - halfArc);
    const float e2x = rx * std::sin(phi + halfArc), e2y = ry * std::cos(phi + halfArc);
    const float rMax = std::fmax(rx, ry), rMin = std::fmin(rx, ry);
    const float scale = 255.0f * clampf(e.brightness, 0, 1);
    const float invGlow = 1.0f / glow, invHt = 1.0f / ht;

    for (int y = box.y0; y <= box.y1; ++y) {
        const float sy = static_cast<float>(y) + 0.5f - R;
        const float py = e.cy - (static_cast<float>(y) + 0.5f);  // y up, from the ring's centre
        for (int x = box.x0; x <= box.x1; ++x) {
            const int index = y * n + x;
            const float sx = static_cast<float>(x) + 0.5f - R;
            if (sx * sx + sy * sy > R2) continue;  // outside the round panel: never lit
            const float px = static_cast<float>(x) + 0.5f - e.cx;

            // Cheap lower bound on the distance to the ring: skip what can't be lit
            const float rp = std::sqrt(px * px + py * py);
            const float bound = rp > rMax ? rp - rMax : (rp < rMin ? rMin - rp : 0.0f);
            if (bound - ht > cutoff) {
                put<F>(pixels, index, 0, 0, 0);
                continue;
            }

            float ux, uy, d;
            if (circle) {
                d = std::fabs(rp - rx) - ht;
                const float inv = rp > 1e-6f ? 1.0f / rp : 0.0f;
                ux = px * inv;
                uy = py * inv;
            } else {
                d = ellipseDistance(px, py, rx, ry, nearPx, ux, uy) - ht;
            }
            if (!fullRing) {
                if (ux * midX + uy * midY < cosHalfArc) {  // past the arc's end: distance to its round cap
                    const float d1 = std::sqrt((px - e1x) * (px - e1x) + (py - e1y) * (py - e1y));
                    const float d2 = std::sqrt((px - e2x) * (px - e2x) + (py - e2y) * (py - e2y));
                    d = (d1 < d2 ? d1 : d2) - ht;
                }
            }
            if (d > cutoff) {
                put<F>(pixels, index, 0, 0, 0);
                continue;
            }

            const float edge = d <= -0.5f ? 1.0f : (d >= 0.5f ? 0.0f : 0.5f - d);  // anti-aliased stroke
            const float g = e.glowAmount * std::exp(-(d > 0 ? d : 0.0f) * invGlow);
            const float intensity = edge > g ? edge : g;
            const float depth = d < 0 ? std::fmin(1.0f, -d * invHt) : 0.0f;
            const float white = e.hotCore * edge * depth;  // the middle of the stroke burns white
            const float k = intensity * scale;
            put<F>(pixels, index, (e.r + (1 - e.r) * white) * k, (e.g + (1 - e.g) * white) * k,
                   (e.b + (1 - e.b) * white) * k);
        }
    }
    return box;
}

}  // namespace

Rect renderEye(const Ring& ring, uint8_t* pixels, int screenPx, PixelFormat format, Rect clear) {
    switch (format) {
        case PixelFormat::RGB565: return render<PixelFormat::RGB565>(ring, pixels, screenPx, clear);
        case PixelFormat::RGB565Swapped: return render<PixelFormat::RGB565Swapped>(ring, pixels, screenPx, clear);
        default: return render<PixelFormat::RGB888>(ring, pixels, screenPx, clear);
    }
}

}  // namespace draxi::eyes
