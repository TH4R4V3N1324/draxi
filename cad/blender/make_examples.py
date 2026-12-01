"""Add two example animations to draxi.blend, keyframed from Python (a template for scripting them):

  hello  (layered)    looks left and right with a curious tilt, stands tall like the concept, nods,
                      leans and twists the body with the feet planted
  squat  (full body)  dips the body 35 mm leaning forward while looking up, comes back up, glances aside

    blender cad/blender/draxi.blend --background --python cad/blender/make_examples.py

Each key is a pose: joint angles (rad) for the bones it names, and optionally the body's offset from
standing (m) and its roll / pitch / yaw (rad). Every key sets the whole pose, so what a key doesn't name
holds from the key before (rather than drifting towards the next one).
The legs follow the foot targets (Leg IK on), so the feet stay where they stand.
"""
import bpy
from mathutils import Euler, Matrix, Vector

STAND = {}   # filled from the stand action


HELD = {}   # the pose as of the last key: every key sets all of it, so what a key doesn't name holds


def pose_at(arm, frame, joints=None, body=None):
    HELD["joints"].update(joints or {})
    if body is not None:
        HELD["body"] = body
    for name, angle in HELD["joints"].items():
        pb = arm.pose.bones[name]
        pb.rotation_euler = (0, 0, angle)
        pb.keyframe_insert("rotation_euler", index=2, frame=frame)
    if HELD["body"] is not None:
        dx, dy, dz, roll, pitch, yaw = HELD["body"]
        pb = arm.pose.bones["body"]
        rest = pb.bone.matrix_local
        want = Matrix.Translation(rest.translation + Vector((dx, dy, dz))) @ Euler((roll, pitch, yaw), "XYZ").to_matrix().to_4x4() \
            @ rest.to_3x3().to_4x4()
        pb.matrix = want
        bpy.context.view_layer.update()
        pb.keyframe_insert("location", frame=frame)
        pb.keyframe_insert("rotation_euler", frame=frame)


def new_action(arm, name, mode, frames):
    old = bpy.data.actions.get(name)
    if old:
        bpy.data.actions.remove(old)
    action = bpy.data.actions.new(name)
    action.use_fake_user = True
    action["draxi_mode"] = mode
    arm.animation_data.action = action
    scene = bpy.context.scene
    scene.frame_start, scene.frame_end = 1, frames
    # Start and end at the stand pose, body at rest
    HELD["joints"], HELD["body"] = dict(STAND), (0, 0, 0, 0, 0, 0)
    pose_at(arm, frames)
    HELD["joints"], HELD["body"] = dict(STAND), (0, 0, 0, 0, 0, 0)
    pose_at(arm, 1)
    return action


def main():
    scene = bpy.context.scene
    arm = scene.objects["Draxi"]
    stand = bpy.data.actions["stand"]
    arm.animation_data.action = stand
    scene.frame_set(1)
    neck = ("neck_yaw", "neck_pitch", "neck_nod", "head_roll")
    STAND.update({n: arm.pose.bones[n].rotation_euler.z for n in neck})

    # hello: head and body only (layered), 6 s
    new_action(arm, "hello", "layered", 180)
    pose_at(arm, 20, {"neck_yaw": 0.6, "head_roll": 0.25})
    pose_at(arm, 45, {"neck_yaw": -0.6, "head_roll": -0.25})
    pose_at(arm, 65, {"neck_yaw": 0.0, "head_roll": 0.0, "neck_pitch": -0.6, "neck_nod": 0.6})   # tall
    for k, nod in enumerate((0.85, 0.6, 0.85, 0.6)):                                             # nods
        pose_at(arm, 78 + 10 * k, {"neck_nod": nod})
    pose_at(arm, 115, {"head_roll": 0.0}, (0, 0, 0, 0, 0, 0))
    pose_at(arm, 135, {"head_roll": -0.2, "neck_yaw": 0.3}, (0, 0.008, 0, 0.07, 0, 0.15))         # lean and twist
    pose_at(arm, 155, {"head_roll": 0.0, "neck_yaw": 0.0, "neck_pitch": -0.6, "neck_nod": 0.6}, (0, 0, 0, 0, 0, 0))

    # squat: the legs too (full body), 5 s
    new_action(arm, "squat", "full", 150)
    pose_at(arm, 40, {"neck_nod": -0.35}, (0.0, 0, -0.035, 0, 0.1, 0))      # down, leaning in, looking up
    pose_at(arm, 70, {"neck_nod": -0.35}, (0.0, 0, -0.035, 0, 0.1, 0))
    pose_at(arm, 100, {"neck_nod": 0.0}, (0, 0, 0, 0, 0, 0))
    pose_at(arm, 118, {"neck_yaw": 0.5, "head_roll": 0.15})                # a glance aside
    pose_at(arm, 135, {"neck_yaw": 0.0, "head_roll": 0.0})

    arm.animation_data.action = stand
    scene.frame_set(1)
    bpy.ops.wm.save_mainfile()
    print("Added hello and squat to %s" % bpy.data.filepath)


main()
