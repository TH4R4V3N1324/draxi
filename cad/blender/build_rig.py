"""Build draxi.blend: Draxi rigged for keyframe animation, from cad/draxi.urdf and its meshes.

    blender --background --python cad/blender/build_rig.py [-- --out FILE.blend] [--force]

It won't replace an existing draxi.blend (which holds your animations) without --force.

What it makes:
  - An armature "Draxi": a free "body" bone (move and turn the whole robot) and one bone per joint,
    each turning only about its joint's axis (its local Z) within the joint's limits. Knee crank and
    pushrod follow the knee by drivers. Pose a joint by rotating its bone about Z.
  - Feet IK: "foot_target_L/R" empties. With the legs' IK on (the "Leg IK" property on the
    armature, 1 = on), each leg reaches its target, so the body can be moved with the feet planted.
    Off (0), the legs are posed joint by joint.
  - The link meshes (coloured by material: printed, motor, steel, electronics, screen glass and the
    clear visor and the matte black face plate), on "link_*" empties that follow the bones
    (export_animation.py reads the joint angles back from these).
  - A "stand" action: Draxi's standing pose from the sim (gait-core's stance), the place to start.
  - The eyes (draxi_eyes.py): keyable eye tracks on the armature, the two face screens showing them,
    and a "Draxi Eyes" panel in the sidebar. The draxi_eyes.py text runs them on load.
  - A floor at z = 0 and a centre-of-mass marker on it, green over the feet and red off them. It's
    updated by the "draxi_com.py" text, which runs on load if Blender may run scripts (Preferences >
    Save & Load > Auto Run Python Scripts), or press Run Script on it in the Text Editor.

After a CAD change, update_meshes.py swaps the meshes in an existing draxi.blend (as long as the joints
haven't moved).
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
URDF = os.path.join(CAD, "draxi.urdf")

# Draxi standing, from the sim (gait-core's stance with draxi.cpp's standReach and standHeight): the
# body's height (m) and the joint angles (rad)
STAND_HEIGHT = 0.23826
STAND_POSE = {
    "hip_yaw_L": 0.00076, "hip_roll_L": -0.05934, "hip_pitch_L": 0.94580, "knee_L": -0.36063,
    "ankle_pitch_L": -0.58231, "ankle_roll_L": 0.05873,
    "hip_yaw_R": -0.00076, "hip_roll_R": 0.05934, "hip_pitch_R": 0.94580, "knee_R": -0.36063,
    "ankle_pitch_R": -0.58231, "ankle_roll_R": -0.05873,
    "neck_yaw": 0.0, "neck_pitch": 0.0, "neck_nod": 0.0, "head_roll": 0.0,
}
COLOURS = {"printed": (0.33, 0.41, 0.52, 1), "motor": (0.17, 0.18, 0.2, 1), "steel": (0.85, 0.47, 0.2, 1),
           "electronics": (0.08, 0.14, 0.1, 1), "screen_glass": (0.01, 0.01, 0.012, 1),
           "visor": (0.9, 0.92, 0.95, 0.06),     # the clear visor (the camera looks through it)
           "matte_black": (0.03, 0.03, 0.035, 1)}  # the face plate


def material(name):
    """The link meshes' material by its name in the URDF: made if it isn't in the file yet, and set to
    COLOURS if it is, so update_meshes.py brings colour changes in too"""
    rgba = COLOURS.get(name, COLOURS["printed"])
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = rgba
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    if bsdf is None:
        return m
    bsdf.inputs["Base Color"].default_value = rgba
    bsdf.inputs["Alpha"].default_value = rgba[3]
    bsdf.inputs["Roughness"].default_value = 0.9 if name == "matte_black" else 0.05 if rgba[3] < 1 else 0.5
    if hasattr(m, "surface_render_method"):
        m.surface_render_method = "BLENDED" if rgba[3] < 1 else "DITHERED"
    else:
        m.blend_method = "BLEND" if rgba[3] < 1 else "OPAQUE"
    return m


def import_link_meshes(link, empty, visuals, coll):
    """A link's visual meshes from the URDF, on its link_* empty"""
    for filename, mat in visuals:
        before = set(bpy.data.objects)
        bpy.ops.wm.stl_import(filepath=os.path.join(CAD, filename))
        for obj in set(bpy.data.objects) - before:
            for c in list(obj.users_collection):
                c.objects.unlink(obj)
            coll.objects.link(obj)
            obj.name = "%s_%s" % (link, mat)
            obj.data.name = obj.name
            obj.data.materials.clear()
            obj.data.materials.append(material(mat))
            obj.parent = empty
            obj.matrix_parent_inverse = Matrix.Identity(4)
            obj.matrix_basis = Matrix.Identity(4)
            obj.hide_select = True   # pick the bones, not the meshes
            if COLOURS.get(mat, (0, 0, 0, 1))[3] < 1:
                obj.visible_shadow = False   # the visor: a see-through shell casts no shadow over the eyes


def vec(text):
    return Vector([float(x) for x in text.split()])


def read_urdf():
    root = ET.parse(URDF).getroot()
    links, joints = {}, {}
    for l in root.findall("link"):
        info = {"visuals": [], "pads": [], "mass": 0.0, "com": [0, 0, 0]}
        inertial = l.find("inertial")
        if inertial is not None:
            info["mass"] = float(inertial.find("mass").get("value"))
            info["com"] = list(vec(inertial.find("origin").get("xyz")))
        for v in l.findall("visual"):
            mesh = v.find("geometry/mesh")
            mat = v.find("material")
            if mesh is not None:
                info["visuals"].append((mesh.get("filename"), mat.get("name") if mat is not None else "printed"))
        for c in l.findall("collision"):
            box = c.find("geometry/box")
            if box is not None:
                centre, size = vec(c.find("origin").get("xyz")), vec(box.get("size"))
                info["pads"].append(list(centre) + [s / 2 for s in size])
        links[l.get("name")] = info
    for j in root.findall("joint"):
        limit, mimic, axis = j.find("limit"), j.find("mimic"), j.find("axis")
        joints[j.get("name")] = {
            "type": j.get("type"), "parent": j.find("parent").get("link"), "child": j.find("child").get("link"),
            "xyz": vec(j.find("origin").get("xyz")),
            "axis": vec(axis.get("xyz")) if axis is not None else Vector((0, 0, 1)),
            "lower": float(limit.get("lower")) if limit is not None else 0.0,
            "upper": float(limit.get("upper")) if limit is not None else 0.0,
            "mimic": (mimic.get("joint"), float(mimic.get("multiplier"))) if mimic is not None else None,
        }
    return links, joints


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = os.path.join(HERE, "draxi.blend")
    if "--out" in argv:
        out = os.path.abspath(argv[argv.index("--out") + 1])
    # draxi.blend is where the animations live: never build over one without being told to
    if os.path.exists(out) and "--force" not in argv:
        raise SystemExit("%s exists (it may hold your animations). Use --out for a new file, or --force to replace it" % out)
    links, joints = read_urdf()

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.fps = 30
    scene.frame_start, scene.frame_end = 1, 120
    scene.unit_settings.system = "METRIC"
    scene["draxi_stand_height"] = STAND_HEIGHT
    coll = bpy.data.collections.new("Draxi")
    scene.collection.children.link(coll)

    # Where each link's frame sits at the zero pose (the CAD pose), with the body at standing height
    offset = Vector((0, 0, STAND_HEIGHT))
    world = {"base_link": offset.copy()}
    joint_of = {}   # link -> the joint that turns it
    pending = dict(joints)
    while pending:
        for name, j in list(pending.items()):
            if j["parent"] in world:
                world[j["child"]] = world[j["parent"]] + j["xyz"]
                joint_of[j["child"]] = name
                del pending[name]
    movable = [n for n, j in joints.items() if j["type"] == "revolute"]

    # --- Armature: a free body bone, and a bone per joint whose Z is the joint's axis -----------------
    arm_data = bpy.data.armatures.new("Draxi")
    arm_data.display_type = "STICK"
    arm = bpy.data.objects.new("Draxi", arm_data)
    coll.objects.link(arm)
    arm.show_in_front = True
    bpy.context.view_layer.objects.active = arm
    arm.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm_data.edit_bones
    body = eb.new("body")
    body.head = offset
    body.tail = offset + Vector((0.06, 0, 0))
    for name in movable:
        j = joints[name]
        b = eb.new(name)
        head = world[j["child"]]
        axis = j["axis"].normalized()
        # Point the bone at the next joint down the chain if that's across the axis, else anywhere across it
        children = [c for c in joints.values() if c["parent"] == j["child"] and c["type"] == "revolute"]
        towards = (world[children[0]["child"]] - head) if children else Vector((0.03, 0, 0))
        across = towards - towards.dot(axis) * axis
        if across.length < 0.01:
            across = axis.cross(Vector((0, 0, 1))) if abs(axis.z) < 0.9 else axis.cross(Vector((0, 1, 0)))
        b.head = head
        b.tail = head + across.normalized() * max(0.02, min(across.length, 0.06))
        b.align_roll(axis)   # the bone's Z is the joint's axis
    for side in "LR":
        sole = eb.new("sole_" + side)
        sole.head = world["foot_" + side]
        sole.tail = world["sole_" + side]
        sole.align_roll(Vector((0, 0, 1)))
        sole.parent = eb["ankle_roll_" + side]
    for name in movable:
        parent_link = joints[name]["parent"]
        eb[name].parent = eb["body"] if parent_link == "base_link" else eb[joint_of[parent_link]]
    bpy.ops.object.mode_set(mode="OBJECT")

    # --- Each bone turns about its Z only, within the joint's limits ---------------------------------
    for name in movable:
        j = joints[name]
        pb = arm.pose.bones[name]
        pb.rotation_mode = "XYZ"
        pb.lock_location = (True, True, True)
        pb.lock_rotation = (True, True, False)
        pb.lock_scale = (True, True, True)
        pb.lock_ik_x = pb.lock_ik_y = True
        pb.use_ik_limit_z = True
        pb.ik_min_z, pb.ik_max_z = j["lower"], j["upper"]
        c = pb.constraints.new("LIMIT_ROTATION")
        c.owner_space = "LOCAL"
        c.use_limit_x = c.use_limit_y = c.use_limit_z = True
        c.min_z, c.max_z = j["lower"], j["upper"]
        if j["mimic"]:
            # Knee crank and pushrod follow the knee (parallelogram)
            source, mult = j["mimic"]
            fc = pb.driver_add("rotation_euler", 2)
            drv = fc.driver
            drv.type = "SCRIPTED"
            var = drv.variables.new()
            var.name = "knee"
            var.type = "TRANSFORMS"
            var.targets[0].id = arm
            var.targets[0].bone_target = source
            var.targets[0].transform_type = "ROT_Z"
            var.targets[0].rotation_mode = "AUTO"
            var.targets[0].transform_space = "LOCAL_SPACE"
            drv.expression = "knee" if mult > 0 else "-knee"
    arm.pose.bones["body"].rotation_mode = "XYZ"
    for side in "LR":
        pb = arm.pose.bones["sole_" + side]
        pb.lock_location = pb.lock_rotation = pb.lock_scale = (True, True, True)
        pb.lock_rotation_w = True
        pb.lock_ik_x = pb.lock_ik_y = pb.lock_ik_z = True

    # --- Link frames: empties on the bones, each at its joint, axes as the world's at the zero pose ---
    def attach(obj, bone_name, world_matrix):
        # Blender works out the bone parent's matrix (at the rest pose, as now): just say where it goes
        obj.parent = arm
        obj.parent_type = "BONE"
        obj.parent_bone = bone_name
        obj.matrix_parent_inverse = Matrix.Identity(4)
        bpy.context.view_layer.update()
        obj.matrix_world = world_matrix

    link_empties = {}
    for link, info in links.items():
        if link not in world or link.startswith("sole_"):
            continue
        e = bpy.data.objects.new("link_" + link, None)
        coll.objects.link(e)
        e.empty_display_type = "PLAIN_AXES"
        e.empty_display_size = 0.012
        attach(e, "body" if link == "base_link" else joint_of[link], Matrix.Translation(world[link]))
        e["mass"] = info["mass"]
        e["com"] = info["com"]
        if link != "base_link":
            e["joint"] = joint_of[link]
            e["parent_link"] = joints[joint_of[link]]["parent"]
            e["axis"] = list(joints[joint_of[link]]["axis"])
        if info["pads"]:
            e["pads"] = json.dumps(info["pads"])
        link_empties[link] = e
        import_link_meshes(link, e, info["visuals"], coll)

    # --- The stand pose, as an action -----------------------------------------------------------------
    arm.animation_data_create()
    stand = bpy.data.actions.new("stand")
    stand.use_fake_user = True
    arm.animation_data.action = stand
    for name, angle in STAND_POSE.items():
        pb = arm.pose.bones[name]
        pb.rotation_euler = (0, 0, angle)
        pb.keyframe_insert("rotation_euler", index=2, frame=1)
    bpy.context.view_layer.update()

    # --- Feet IK: each sole bone's tail (the sole point) reaches its target, turned as the target is --
    arm["Leg IK"] = 1.0
    arm.id_properties_ui("Leg IK").update(min=0.0, max=1.0, description="1: legs reach the foot targets; 0: pose them joint by joint")
    for side in "LR":
        pb = arm.pose.bones["sole_" + side]
        bone_world = arm.matrix_world @ pb.matrix                       # at the stand pose (IK not on yet)
        tail = arm.matrix_world @ (pb.matrix @ Vector((0, pb.bone.length, 0)))
        t = bpy.data.objects.new("foot_target_" + side, None)
        coll.objects.link(t)
        t.empty_display_type = "SINGLE_ARROW"   # points along the sole bone (down the foot to the sole)
        t.empty_display_size = 0.05
        t.rotation_mode = "XYZ"
        t.matrix_world = Matrix.Translation(tail) @ bone_world.to_3x3().to_4x4()
        t["note"] = "the sole point under the foot: move it to step, turn it to tilt the foot"
        c = pb.constraints.new("IK")
        c.target = t
        c.chain_count = 7     # the sole bone and the leg's six joints
        c.use_tail = True
        c.use_rotation = True
        c.iterations = 500
        fc = c.driver_add("influence")   # the Leg IK property drives it
        var = fc.driver.variables.new()
        var.name = "ik"
        var.type = "SINGLE_PROP"
        var.targets[0].id = arm
        var.targets[0].data_path = '["Leg IK"]'
        fc.driver.expression = "ik"

    # --- Floor, centre of mass marker, light and camera -----------------------------------------------
    bpy.ops.mesh.primitive_plane_add(size=1.5, location=(0, 0, 0))
    floor = bpy.context.active_object
    floor.name = "floor"
    floor.hide_select = True
    fm = bpy.data.materials.new("floor")
    fm.diffuse_color = (0.85, 0.86, 0.88, 1)
    floor.data.materials.append(fm)
    for c in list(floor.users_collection):
        c.objects.unlink(floor)
    scene.collection.objects.link(floor)
    for name, size, colour in (("CoM", 0.008, (1, 1, 1, 1)), ("CoM_ground", 0.012, (0.1, 0.8, 0.2, 1))):
        bpy.ops.mesh.primitive_uv_sphere_add(radius=size, location=(0, 0, 0))
        o = bpy.context.active_object
        o.name = name
        o.hide_select = True
        m = bpy.data.materials.new(name)
        m.diffuse_color = colour
        o.data.materials.append(m)
        for c in list(o.users_collection):
            c.objects.unlink(o)
        scene.collection.objects.link(o)
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.rotation_euler = (0.6, 0.2, 0.8)
    scene.collection.objects.link(sun)
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    cam.location = (0.75, -0.75, 0.42)
    cam.rotation_euler = (math.radians(77), 0, math.radians(45))
    scene.collection.objects.link(cam)
    scene.camera = cam

    # --- The centre of mass script, stored in the file and run now ------------------------------------
    text = bpy.data.texts.new("draxi_com.py")
    text.from_string(open(os.path.join(HERE, "draxi_com.py")).read())
    text.use_module = True
    exec(compile(text.as_string(), "draxi_com.py", "exec"), {"__name__": "__main__"})

    # --- The eyes: their tracks on the armature, the face screens and their preview (draxi_eyes.py) ---
    sys.path.insert(0, HERE)
    import draxi_eyes
    draxi_eyes.install(scene)

    bpy.ops.object.select_all(action="DESELECT")
    arm.select_set(True)
    bpy.context.view_layer.objects.active = arm
    bpy.ops.wm.save_as_mainfile(filepath=out)
    print("Saved %s" % out)


if __name__ == "__main__":
    main()
