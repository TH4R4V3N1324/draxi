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
- **hello** and **squat**: examples (see `make_examples.py`, which keys them from Python).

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

## Rebuilding the rig

`build_rig.py` makes `draxi.blend` from `cad/draxi.urdf` and the meshes. It won't replace an existing
`draxi.blend` (where your animations are) without `--force`; after a CAD change, build a fresh file
with `--out` and append your actions into it (File > Append > Action).

```powershell
blender --background --python cad\blender\build_rig.py -- --out cad\blender\draxi_new.blend
```
