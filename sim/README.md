# sim

Draxi in MuJoCo (C++). CMake downloads the prebuilt MuJoCo release (pinned version and SHA-256 in
[CMakeLists.txt](CMakeLists.txt)) and GLFW, so nothing needs installing beyond a C++ compiler and
CMake 3.24+.

## Build and run

```sh
git clone --recursive <repo-url>        # or: git submodule update --init --recursive
cmake -B build
cmake --build build --config Release --target draxi_sim
build/sim/Release/draxi_sim             # Windows (Visual Studio generator)
build/sim/draxi_sim                     # Linux
```

```
draxi_sim [model.xml] [--headless SECONDS] [--control-hz HZ] [--stand]
          [--walk VX] [--strafe VY] [--turn WZ] [--record FILE.mp4]
          [--animation FILE.csv [--anim-at SECONDS]] [--eyes EXPRESSION]
          [--demo [FILE.mp4 | -]]
```

With no model it loads `cad/draxi.xml`. `--headless` runs without a window and exits non-zero if the
robot fell, for quick checks. `--walk`, `--strafe` and `--turn` set the command (m/s forward, m/s
left, rad/s anticlockwise) from 3 s in, and headless it reports how far it walked, strafed and
turned. `--record` renders the run offscreen to a video (front and side views, 30 fps) through
ffmpeg, which must be on the PATH.

`--demo` plays the demo reel ([demo.cpp](demo.cpp)): about a minute of Draxi waking up, standing,
looking around, walking, turning, stepping sideways, trotting, dancing, nodding, shaking its head and
going back to sleep, with the eyes acting along and a camera that follows. It runs on whatever
`cad/draxi.xml` holds (or the model you give), with its own lights and colours, so after a CAD change
it shows the new geometry. On its own it plays in a window in real time; `--demo FILE.mp4` records it
at 1920 x 1080 instead (ffmpeg on the PATH), and `--demo -` just runs it and fails if Draxi fell.

```powershell
build\sim\Release\draxi_sim.exe --demo
build\sim\Release\draxi_sim.exe --demo draxi_demo.mp4
```

`--animation` loads an animation exported from Blender (see [cad/blender](../cad/blender/README.md))
and plays it at `--anim-at` seconds (4 by default), or whenever A is pressed in the viewer.

Viewer: Space pause, Backspace reset to the `stand` keyframe, Up/Down walk faster/slower, Left/Right
turn, Q/E strafe left/right, X stop, A play the animation, left drag orbit, right drag pan, scroll zoom.

The eyes are drawn on the head's two screens by [eye_screens.cpp](eye_screens.cpp), using the
eye boards' own code in [eyes/](../eyes), and they look at the camera, so zooming in on the face
crosses them. `--eyes` picks the starting expression (neutral, surprised, focused, happy, sleepy,
sad, angry). Keys: 1-7 expression, B blink, C next mode colour, L look at the camera on/off. An
animation with eye keys (see [cad/blender](../cad/blender/README.md)) takes the eyes over while it
plays, and hands them back to the keys and the camera when it's done.

## How it works

The sim runs the same loop the Teensy will, through the `draxi::Hal` interface in
[control/](../control):

```
hal.readJoints -> hal.readImu -> controller.update -> hal.sendCommands -> mj_step
```

- [mujoco_hal.cpp](mujoco_hal.cpp) is the `Hal` on top of MuJoCo. It finds each joint in
  [shared/include/draxi/joints.hpp](../shared/include/draxi/joints.hpp) by name and refuses to start
  if the model's ranges or torque limits differ from it. It also stands in for the RobStride motors:
  before every physics step it runs their MIT-mode law,
  `kp*(pos - q) + kd*(vel - qd) + torqueFF`, clamped to the motor's peak torque.
- `draxi::StandController` (in `control/`) holds Draxi in the `stand` keyframe. The gait goes in
  its place later.
