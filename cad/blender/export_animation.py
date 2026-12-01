"""Export a Draxi animation from draxi.blend as the CSV draxi_sim --animation plays (and, optionally, a
C++ header of the frames for the robot).

In Blender: make the action current on the Draxi armature, open this file in the Text Editor and press
Run Script. It writes animations/<action>.csv next to the .blend.

From a terminal:
    blender cad/blender/draxi.blend --background --python cad/blender/export_animation.py --
        [--action NAME] [--out FILE.csv] [--mode layered|full] [--header FILE.hpp] [--start F --end F]

It exports the action's keyed frame range unless --start/--end say otherwise.

The mode is --mode, else the action's "draxi_mode" custom property, else layered:
  layered  the neck and the body pose play over whatever the gait is doing (legs are its own)
  full     every joint plays (the gait stops and hands the legs over)

The joint angles are read back from the link frames (link_* empties), so whatever poses them (keys,
IK, drivers) is what's exported. Each frame is checked against the joints' limits and the motors'
speed, and for a full-body animation whether the centre of mass stays over the feet on the floor.
"""
import math
import os
import sys

import bpy
from mathutils import Vector

HERE = os.path.dirname(bpy.data.filepath) if bpy.data.filepath else os.getcwd()

# JointId order (shared/include/draxi/joints.hpp)
JOINTS = ["hip_yaw_L", "hip_roll_L", "hip_pitch_L", "knee_L", "ankle_pitch_L", "ankle_roll_L",
          "hip_yaw_R", "hip_roll_R", "hip_pitch_R", "knee_R", "ankle_pitch_R", "ankle_roll_R",
          "neck_yaw", "neck_pitch", "neck_nod", "head_roll"]
BODY = ["body_roll", "body_pitch", "body_yaw", "body_x", "body_y", "body_z"]
MAX_SPEED = 10.47   # rad/s, RobStride rated load speed


def args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = {}
    for key in ("--action", "--out", "--mode", "--header", "--start", "--end"):
        if key in argv:
            out[key[2:]] = argv[argv.index(key) + 1]
    return out


def joint_angle(scene, child):
    """The joint's angle: the child link's turn relative to its parent, about the joint's axis"""
    parent = scene.objects["link_" + child["parent_link"]]
    rel = parent.matrix_world.to_3x3().normalized().inverted() @ child.matrix_world.to_3x3().normalized()
    axis = Vector(child["axis"]).normalized()
    across = axis.cross(Vector((0, 0, 1)) if abs(axis.z) < 0.9 else Vector((1, 0, 0))).normalized()
    turned = rel @ across
    return math.atan2(axis.dot(across.cross(turned)), across.dot(turned))


def body_pose(scene, stand_height):
    m = scene.objects["link_base_link"].matrix_world
    e = m.to_euler("XYZ")
    t = m.translation
    return [e.x, e.y, e.z, t.x, t.y, t.z - stand_height]


def main():
    a = args()
    scene = bpy.context.scene
    arm = scene.objects["Draxi"]
    if "action" in a:
        arm.animation_data.action = bpy.data.actions[a["action"]]
    action = arm.animation_data.action if arm.animation_data else None
    if action is None:
        raise SystemExit("No action on the Draxi armature")
    if action.name == "stand":
        print("WARNING exporting the 'stand' action itself: to animate, start a copy with new_animation.py "
              "(it also moves keys made in 'stand' into the new animation and makes a fresh 'stand')")
    mode = a.get("mode") or action.get("draxi_mode", "layered")
    if mode not in ("layered", "full"):
        raise SystemExit("mode must be layered or full, not %r" % mode)
    # The action's own keyed range, unless told otherwise
    first, last = (int(round(x)) for x in action.frame_range)
    start = int(a.get("start", first))
    end = int(a.get("end", last))
    fps = scene.render.fps / scene.render.fps_base
    stand_height = float(scene.get("draxi_stand_height", 0.0))
    out = a.get("out") or os.path.join(HERE, "animations", action.name + ".csv")
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)

    links = {o["joint"]: o for o in scene.objects if o.name.startswith("link_") and "joint" in o}
    limits = {}
    for name in JOINTS:
        pb = arm.pose.bones[name]
        c = next(c for c in pb.constraints if c.type == "LIMIT_ROTATION")
        limits[name] = (c.min_z, c.max_z)

    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import draxi_com
    except Exception:
        draxi_com = None

    rows, warnings, previous = [], [], None
    for f in range(start, end + 1):
        scene.frame_set(f)
        q = [joint_angle(scene, links[n]) for n in JOINTS]
        for i, n in enumerate(JOINTS):
            lo, hi = limits[n]
            if q[i] < lo - 1e-3 or q[i] > hi + 1e-3:
                warnings.append("frame %d: %s %.3f outside %.3f..%.3f (clamped)" % (f, n, q[i], lo, hi))
                q[i] = min(max(q[i], lo), hi)
            if previous is not None and abs(q[i] - previous[i]) * fps > MAX_SPEED:
                warnings.append("frame %d: %s at %.1f rad/s, faster than its motor (%.1f)" % (f, n, abs(q[i] - previous[i]) * fps, MAX_SPEED))
        if mode == "full" and draxi_com is not None:
            com = draxi_com.centre_of_mass(scene)
            if com is not None and not draxi_com.inside((com.x, com.y), draxi_com.support(scene)):
                warnings.append("frame %d: the centre of mass is off the feet" % f)
        rows.append(q + body_pose(scene, stand_height))
        previous = q

    with open(out, "w", newline="\n") as fh:
        fh.write("# draxi animation v1\n")
        fh.write("# name=%s, mode=%s, fps=%g\n" % (action.name, mode, fps))
        fh.write(",".join(["time"] + JOINTS + BODY) + "\n")
        for k, row in enumerate(rows):
            fh.write(",".join(["%.4f" % (k / fps)] + ["%.5f" % v for v in row]) + "\n")
    print("Wrote %s: %d frames at %g fps (%.2f s), %s" % (out, len(rows), fps, (len(rows) - 1) / fps, mode))

    if "header" in a:
        ident = "".join(c if c.isalnum() else "_" for c in action.name)
        with open(a["header"], "w", newline="\n") as fh:
            fh.write("// Generated by cad/blender/export_animation.py from draxi.blend, action '%s'\n" % action.name)
            fh.write("#pragma once\n#include \"draxi/animation.hpp\"\n\nnamespace draxi::animations {\n\n")
            fh.write("inline constexpr AnimationFrame k_%s_frames[] = {\n" % ident)
            for row in rows:
                fh.write("    {{%s}, {%s}},\n" % (", ".join("%.5ff" % v for v in row[:16]), ", ".join("%.5ff" % v for v in row[16:])))
            fh.write("};\n\ninline constexpr Animation k_%s{\"%s\", Animation::Mode::%s, %gf, k_%s_frames, %d};\n\n}  // namespace draxi::animations\n"
                     % (ident, action.name, "FullBody" if mode == "full" else "Layered", fps, ident, len(rows)))
        print("Wrote %s" % a["header"])

    for w in warnings[:40]:
        print("WARNING " + w)
    if len(warnings) > 40:
        print("WARNING ... and %d more" % (len(warnings) - 40))


main()
