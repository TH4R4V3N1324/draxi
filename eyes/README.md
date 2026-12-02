# eyes

Draxi's eyes: a glowing ring on each round 466 x 466 AMOLED, drawn from a few numbers instead of
stored animations. The same code draws the eyes in the sim (into the head's screen textures) and is
meant to run on the eye boards (into the panel's framebuffer). No MuJoCo, no heap, float maths only.

- `Style` is one look: radius, thickness, how much of the ring is drawn (`arcDeg`), which way the arc
  faces (0 = n, 180 = U), a mirrored tilt for angry/sad, squash, colour, glow, breathing and a gaze
  bias. Sizes are pixels on the 466-pixel panel.
- `Expression` presets: Neutral, Surprised, Focused, Happy, Sleepy, Sad, Angry. They match the Eye
  Lab page that they were tuned in. `Mode` colours (Idle, Listening, Thinking, Charging, Alert) change
  only the hue and saturation.
- `Animator` blends from the current look to the target (`morphMs`), blinks on its own, adds small
  eye flicks, and turns the eyes in for near things. Give it a gaze with `setGaze`, or a point to
  look at with `lookAt` (x forward, y the robot's left, z up, metres, from midway between the
  screens). Both eyes get the same command and each works out its own offset from its `Side`.
- `EyeDirector` decides who drives the eyes. Behaviour code sets the base look (expression, mode
  colour, gaze). A playing animation's eye tracks (`GaitController::eyeCommand()`, an `EyeCommand` from
  [shared/include/draxi/eye_command.hpp](../shared/include/draxi/eye_command.hpp)) override it field
  by field, and the base look comes back when they stop. The expression and mode numbers in that
  header are the ones the Blender exporter, the CSVs and the CAN messages use.
- `renderEye` draws one eye's `Ring` into an RGB888 or RGB565 buffer. It clears the rectangle drawn
  last time and returns the one it drew, so a display driver can send just that region.

```cpp
draxi::eyes::Animator eyes;
eyes.setExpression(draxi::eyes::Expression::Happy);
eyes.lookAt(0.3f, 0.05f, 0.0f);  // something 30 cm ahead, a little to the left

// every frame:
eyes.update(dt);
drawn = draxi::eyes::renderEye(eyes.ring(draxi::eyes::Side::RobotLeft), framebuffer, 466,
                               draxi::eyes::PixelFormat::RGB565Swapped, drawn);
```

Screen coordinates are as seen facing the robot (x right, y down), so the robot's right eye is the
one on your left.

Speed: on a desktop PC one eye takes 1.5-6 ms at full resolution, depending on how big the glow is.
Before this runs on the ESP32-S3 it will need further work: a lookup table for the glow falloff,
drawing the glow at lower resolution, or redrawing only while something changes.
