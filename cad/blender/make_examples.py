"""Add two example animations to draxi.blend, keyframed from Python (a template for scripting them):

  hello  (layered)    looks left and right with a curious tilt, stands tall like the concept, nods,
                      leans and twists the body with the feet planted
  squat  (full body)  dips the body 35 mm leaning forward while looking up, comes back up, glances aside

    blender cad/blender/draxi.blend --background --python cad/blender/make_examples.py

Each key is a pose: joint angles (rad) for the bones it names, and optionally the body's offset from
standing (m) and its roll / pitch / yaw (rad). Every key sets the whole pose, so what a key doesn't name
holds from the key before (rather than drifting towards the next one).
The legs follow the foot targets (Leg IK on), so the feet stay where they stand.

eyes_at keys the eye tracks (see draxi_eyes.py): an expression, a gaze (x, y as seen facing the robot,
+x your right), or a blink; "leave" hands the eyes back to whatever else drives them.
"""
import os
import sys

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


def eyes_at(arm, frame, expression=None, gaze=None, blink=False, mode=None):
    import draxi_eyes
    if expression is not None:
        draxi_eyes.key(arm, "eye_expression", -1 if expression == "leave" else draxi_eyes.EXPRESSIONS.index(expression), frame)
    if mode is not None:
        draxi_eyes.key(arm, "eye_mode", -1 if mode == "leave" else draxi_eyes.MODES.index(mode), frame)
    if gaze == "leave":
        draxi_eyes.key(arm, "eye_gaze", 0, frame)
    elif gaze is not None:
        draxi_eyes.key(arm, "eye_gaze", 1, frame)
        draxi_eyes.key(arm, "eye_gaze_x", gaze[0], frame)
        draxi_eyes.key(arm, "eye_gaze_y", gaze[1], frame)
    if blink:
        draxi_eyes.key(arm, "eye_blink", 1, frame)
        draxi_eyes.key(arm, "eye_blink", 0, frame + 1)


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
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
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
    # ...and its eyes: they lead each look, light up standing tall, smile through the nods, then hand back
    eyes_at(arm, 1, "neutral", gaze=(0.0, 0.0))
    eyes_at(arm, 10, gaze=(0.0, 0.0))
    eyes_at(arm, 16, gaze=(0.75, 0.1))       # to its left (your right) before the head turns
    eyes_at(arm, 30, gaze=(0.75, 0.1))
    eyes_at(arm, 40, gaze=(-0.75, 0.1), blink=True)
    eyes_at(arm, 52, gaze=(-0.75, 0.1))
    eyes_at(arm, 60, "surprised", gaze=(0.0, 0.2))
    eyes_at(arm, 74, "happy", blink=True)
    eyes_at(arm, 112, "neutral")
    eyes_at(arm, 126, gaze=(0.0, 0.0))
    eyes_at(arm, 134, gaze=(0.45, -0.1))     # following the twist
    eyes_at(arm, 150, gaze=(0.0, 0.0), blink=True)
    eyes_at(arm, 170, "leave", gaze="leave")

    # squat: the legs too (full body), 5 s
    new_action(arm, "squat", "full", 150)
    pose_at(arm, 40, {"neck_nod": -0.35}, (0.0, 0, -0.035, 0, 0.1, 0))      # down, leaning in, looking up
    pose_at(arm, 70, {"neck_nod": -0.35}, (0.0, 0, -0.035, 0, 0.1, 0))
    pose_at(arm, 100, {"neck_nod": 0.0}, (0, 0, 0, 0, 0, 0))
    pose_at(arm, 118, {"neck_yaw": 0.5, "head_roll": 0.15})                # a glance aside
    pose_at(arm, 135, {"neck_yaw": 0.0, "head_roll": 0.0})
    # ...and its eyes: concentrating on the way down, looking up, pleased to be back up
    eyes_at(arm, 1, "focused", gaze=(0.0, -0.2))
    eyes_at(arm, 30, gaze=(0.0, 0.45))
    eyes_at(arm, 70, gaze=(0.0, 0.45))
    eyes_at(arm, 96, "happy", gaze=(0.0, 0.0), blink=True)
    eyes_at(arm, 112, gaze=(0.0, 0.0))
    eyes_at(arm, 116, gaze=(0.7, 0.05))      # the glance aside, eyes first
    eyes_at(arm, 132, gaze=(0.0, 0.0))
    eyes_at(arm, 144, "leave", gaze="leave")

    arm.animation_data.action = stand
    scene.frame_set(1)
    bpy.ops.wm.save_mainfile()
    print("Added hello and squat to %s" % bpy.data.filepath)


main()
