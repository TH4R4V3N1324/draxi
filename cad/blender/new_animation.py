"""Start a new Draxi animation: a copy of the stand pose, under its own name, made current.

Set NAME (and MODE, and LENGTH in frames) below, then press Run Script in the Text Editor. Then pose
and key as usual; export with export_animation.py.

If the "stand" action has been animated into (keys past frame 1), that work is moved to NAME instead
and a clean "stand" is made again, so nothing is lost and stand stays the standing pose.

If NAME exists already, it's just made current: its keys and its mode are left as they are.
"""
import ast
import os

import bpy

NAME = "look_around"
MODE = "layered"   # "layered" (head and body over the gait) or "full" (every joint; the gait stops)
LENGTH = 90        # frames, at 30 a second


def stand_pose():
    """STAND_POSE from build_rig.py (the sim's standing joint angles)"""
    here = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else ""
    source = open(os.path.join(here, "build_rig.py")).read()
    for node in ast.parse(source).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "STAND_POSE" for t in node.targets):
            return ast.literal_eval(node.value)
    raise RuntimeError("STAND_POSE not found in build_rig.py")


def make_stand(arm):
    stand = bpy.data.actions.new("stand")
    stand.use_fake_user = True
    arm.animation_data.action = stand
    for name, angle in stand_pose().items():
        pb = arm.pose.bones[name]
        pb.rotation_euler = (0, 0, angle)
        pb.keyframe_insert("rotation_euler", index=2, frame=1)
    body = arm.pose.bones["body"]
    body.location = (0, 0, 0)
    body.rotation_euler = (0, 0, 0)
    return stand


def main():
    scene = bpy.context.scene
    arm = scene.objects["Draxi"]
    if arm.animation_data is None:
        arm.animation_data_create()
    action = bpy.data.actions.get(NAME)
    existed = action is not None
    if action is None:
        stand = bpy.data.actions.get("stand")
        if stand is not None and stand.frame_range[1] > 1.5:
            # Someone animated into stand: that's the new animation; stand is made again
            stand.name = NAME
            action = stand
            make_stand(arm)
            print("'stand' had been animated: kept that as '%s' and made a fresh 'stand'" % NAME)
        else:
            action = stand.copy() if stand is not None else bpy.data.actions.new(NAME)
            action.name = NAME
            scene.frame_start, scene.frame_end = 1, LENGTH
    action.use_fake_user = True
    if existed and "draxi_mode" in action:
        if action["draxi_mode"] != MODE:
            print("'%s' is a %s animation; left as it is (MODE only applies to new ones)" % (NAME, action["draxi_mode"]))
    else:
        action["draxi_mode"] = MODE
    arm.animation_data.action = action
    if action.frame_range[1] > 1.5:
        scene.frame_start, scene.frame_end = 1, int(round(action.frame_range[1]))
    scene.frame_set(1)
    print("Animating '%s' (%s), frames %d-%d" % (action.name, action["draxi_mode"], scene.frame_start, scene.frame_end))


main()
