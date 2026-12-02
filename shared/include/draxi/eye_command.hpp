// What the eyes are told: the expressions and mode colours they know, by number, and the command the
// body side sends them (an animation's eye tracks; on the robot, over CAN through the head controller).
// Shared by the controllers, the eyes (draxi::eyes), the sim and cad/blender/export_animation.py, which
// reads the two name lists below, so add new ones at the end and keep the order.
#pragma once

#include <cstdint>

namespace draxi::eyes {

enum class Expression : uint8_t { Neutral, Surprised, Focused, Happy, Sleepy, Sad, Angry, Count };
inline constexpr const char* kExpressionNames[] = {"neutral", "surprised", "focused", "happy", "sleepy", "sad", "angry"};

// Mode colours change only the hue and saturation, so they combine with any expression
enum class Mode : uint8_t { Idle, Listening, Thinking, Charging, Alert, Count };
inline constexpr const char* kModeNames[] = {"idle", "listening", "thinking", "charging", "alert"};

static_assert(sizeof(kExpressionNames) / sizeof(kExpressionNames[0]) == static_cast<int>(Expression::Count), "a name per expression");
static_assert(sizeof(kModeNames) / sizeof(kModeNames[0]) == static_cast<int>(Mode::Count), "a name per mode");

// The eyes as a playing animation wants them. Each field can be left alone (expression or mode -1,
// hasGaze false), and then whatever else drives the eyes keeps it.
struct EyeCommand {
    bool active = false;      // an animation is driving the eyes at all
    int8_t expression = -1;   // Expression, or -1 to leave it
    int8_t mode = -1;         // Mode colour, or -1 to leave it
    bool hasGaze = false;     // when true, look this way:
    float gazeX = 0;          //   -1..1, as seen facing the robot: + is your right (the robot's left)
    float gazeY = 0;          //   -1..1, + up
    uint8_t blinks = 0;       // counts up by one for each blink asked for: blink when it changes
};

}  // namespace draxi::eyes
