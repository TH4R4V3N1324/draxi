// Draxi's demo reel: a scripted minute of the robot waking up, standing, looking around, walking,
// turning, stepping sideways, trotting, dancing, nodding, shaking its head, being curious and going
// back to sleep, with its eyes acting along. It plays on whatever cad/draxi.xml holds now, so it
// shows the current geometry; applyDemoLook gives it the reel's lighting and colours.
#pragma once

#include <functional>
#include <string>

#include <mujoco/mujoco.h>

namespace draxi {

class GaitController;
class EyeScreens;

// The reel's look, applied to the model's spec before it's compiled: soft lights with a shadowing
// key light that follows the robot, a sky, a plain floor, the printed/motor/steel colours and a
// 1920 x 1080 offscreen buffer. Changes nothing the physics uses.
void applyDemoLook(mjSpec* spec);

struct DemoSim {
    mjModel* m;
    mjData* d;
    GaitController& gait;
    EyeScreens& eyes;
    double controlHz;
    int controlEvery;                                        // physics steps per control tick
    std::function<void()> step;                              // one physics step (and the controller when due)
    std::function<const char*(int base, mjtNum startHeight)> fallen;  // why it fell, or nullptr
};

// Plays the reel from a fresh reset (the stand keyframe; the gait sits it down to sleep first).
// outPath: "" plays it in a window in real time, a file name records it through ffmpeg (1920 x 1080,
// 30 fps), "-" runs it without rendering, as a check. Fails if Draxi fell over.
int runDemo(DemoSim& sim, const std::string& outPath);

}  // namespace draxi
