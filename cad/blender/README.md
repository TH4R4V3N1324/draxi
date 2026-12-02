# Animating Draxi in Blender

`draxi.blend` is Draxi rigged for keyframe animation. Animate it, export the animation, and play it
in the sim (and later on the robot).

## The rig

- **Draxi** (the armature): pose a joint by rotating its bone. Each bone turns only about its joint's
  axis (its local Z) within the joint's limits; the knee crank and pushrod follow the knee.
- **body** bone: moves and turns the whole body.
- **foot_target_L / foot_target_R**: the sole points. With **Leg IK** on (a property on the armature,
  1 = on), the legs reach them, so the body can move with the feet planted, or a foot can be lifted
  or tilted by moving its target. Set Leg IK to 0 to pose the legs joint by joint instead.
- **CoM_ground**: the centre of mass on the floor: green while it's over the feet on the floor, red
  when a pose would tip. It updates from the `draxi_com.py` text: allow Blender to run scripts
  (Preferences > Save & Load > Auto Run Python Scripts), or press Run Script on it in the Text Editor.
- **stand**: an action holding Draxi's standing pose (from the sim). Start animations from it, and
  end them back on it.
- **hello** and **squat**: examples (see `make_examples.py`, which keys them from Python), eyes included.
- **eye_screen_R / eye_screen_L**: the face screens, showing the keyed eyes (see Animating the eyes).

## Starting an animation

Open `new_animation.py` in the Text Editor (Scripting tab, Text > Open), set `NAME`, `MODE` and
`LENGTH` at the top and press Run Script. It makes a copy of the stand pose under that name and puts
it on Draxi, ready to pose. (If you've animated straight into "stand" by mistake, it moves that work
into the new name and makes a fresh stand.)

## Two kinds of animation

An action's kind is its `draxi_mode` property: set by `MODE` in `new_animation.py`, or later in the
Python Console with `bpy.data.actions["NAME"]["draxi_mode"] = "full"` (or `--mode` when exporting):

- **layered** (the default): the neck and the body pose play over whatever the gait is doing. It keeps
  the legs and the balance, and can keep walking. The leg keys are ignored, so keep the feet planted
  (Leg IK on) and use the body bone for leans, bobs and twists. Most expressive animations go here.
- **full**: every joint plays. The gait stops, the legs are taken over with a blend in, and handed
  back after with a blend out. For sitting, squatting, lifting a foot... The exporter warns on any
  frame where the centre of mass leaves the feet: those won't balance by themselves.

## Animating the eyes

The eyes are keyed in the same action as the joints, so they play in time with the body. With Draxi
selected, open the sidebar (N) and the **Draxi** tab: the **Draxi Eyes** panel keys them at the
current frame.

- **Expression**: Neutral, Surprised, Focused, Happy, Sleepy, Sad, Angry (the Eye Lab presets), or
  **Leave**.
- **Colour**: a mode colour (Idle, Listening, Thinking, Charging, Alert) over the expression's own,
  or **Leave**.
- **Gaze**: set the two sliders and press **Key gaze here**. As seen facing Draxi, + is your right
  (Draxi's left) and + is up. The gaze blends between keys. **Leave gaze** stops aiming the eyes.
- **Blink here**: a blink starting on this frame.

The expression, the colour and gazing on or off hold from their key until the next one. Before an
action's first eye key, and after a **Leave**, the animation leaves the eyes to whatever else drives
them (on the robot, its behaviour; in the sim, the keys and the camera). An animation with no eye keys
doesn't touch the eyes at all. End an animation with **Leave** unless it should hand back a particular
look.

The face screens show the eyes as you scrub, through the clear visor: use Material Preview to see
them glow. In Solid view, draxi_eyes.py sets the viewport colour to Texture so they show (the panel
has a button for it if it's changed back). A grey ring means
the eyes are left alone at that frame. They switch on the key's frame, where the sim and the robot
morph from one look to the next over about half a second, so play it in the sim to see the timing.

The tracks are custom properties on the armature (`eye_expression`, `eye_mode`, `eye_gaze`,
`eye_gaze_x`, `eye_gaze_y`, `eye_blink`; see `draxi_eyes.py`), so they can also be keyed by hand or
from Python (`eyes_at` in `make_examples.py`). The panel and the preview come from the `draxi_eyes.py`
text, which runs on load like `draxi_com.py`. `add_eyes.py` puts all this into a draxi.blend made
before the eyes:

```powershell
blender cad\blender\draxi.blend --background --python cad\blender\add_eyes.py
```

## Export and play

```powershell
# In Blender: make the action current on Draxi, open export_animation.py in the Text Editor, Run Script.
# Or from a terminal:
blender cad\blender\draxi.blend --background --python cad\blender\export_animation.py -- --action hello
build\sim\Release\draxi_sim.exe --animation cad\blender\animations\hello.csv           # plays at 4 s; A replays
build\sim\Release\draxi_sim.exe --walk 0.08 --animation cad\blender\animations\squat.csv --anim-at 6
```

The exporter writes `animations/<action>.csv` (and with `--header FILE.hpp`, the frames as a C++ array
for the robot). It reads the joint angles back from the rig, so keys, IK and drivers all export as
posed, and warns about joints past their limits, motors asked to go faster than they can, and (full
body) poses off balance. Play every animation in the sim before the robot.

## After a CAD change

When the meshes change but the joints don't (a new head shell, say), swap them into `draxi.blend`,
keeping the rig, the actions and the eyes:

```powershell
python -I cad\generate_geometry.py C:\path\to\draxie.step
blender cad\blender\draxi.blend --background --python cad\blender\update_meshes.py
```

## Rebuilding the rig

`build_rig.py` makes `draxi.blend` from `cad/draxi.urdf` and the meshes. It won't replace an existing
`draxi.blend` (where your animations are) without `--force`; after a CAD change that moves joints,
build a fresh file with `--out` and append your actions into it (File > Append > Action).

```powershell
blender --background --python cad\blender\build_rig.py -- --out cad\blender\draxi_new.blend
```
