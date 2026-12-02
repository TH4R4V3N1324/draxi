"""Draxi's eyes in Blender: keyable eye tracks on the rig, a "Draxi" sidebar panel to key them, and
the two face screens drawing the eyes live as you scrub. Stored in draxi.blend (by add_eyes.py or
build_rig.py) and run on load, like draxi_com.py: allow Blender to run scripts (Preferences > Save &
Load > Auto Run Python Scripts), or press Run Script on it in the Text Editor.

The tracks are custom properties on the Draxi armature, keyed into the current action with the joints:

  eye_expression  -1 leave the eyes alone, else an expression (0 neutral, 1 surprised, 2 focused,
                  3 happy, 4 sleepy, 5 sad, 6 angry; shared/include/draxi/eye_command.hpp)
  eye_mode        -1 leave the colour alone, else a mode colour (0 idle, 1 listening, 2 thinking,
                  3 charging, 4 alert)
  eye_gaze        1 to aim the eyes at eye_gaze_x, eye_gaze_y; 0 to leave the gaze alone
  eye_gaze_x/_y   -1..1 as seen facing the robot: +x is your right (the robot's left), +y up
  eye_blink       a key of 1 starts a blink on that frame

Expression, mode, gaze on/off and blink step: each holds from its key until the next, and before an
action's first key the eyes are left alone. The gaze blends between keys. "Leave alone" means whatever
else drives the eyes on the robot (its behaviour) keeps them; the preview shows that as a dim grey ring.

The preview is a NumPy copy of the eyes' renderer (eyes/src/eyes.cpp) with the presets read from it,
so it matches the sim, without the blending between looks: the sim and the robot morph from one
expression to the next over about half a second, here they switch on the key's frame.
"""
import math
import os
import re

import bpy

try:
    import numpy as np
except ImportError:   # Blender ships NumPy; without it there's no preview, the rest still works
    np = None

ARMATURE = "Draxi"
PREVIEW_PX = 160
FPS_DEFAULT = 30.0

# Fallbacks if the repo's sources can't be read (keep in step with eye_command.hpp and eyes.cpp)
EXPRESSIONS = ["neutral", "surprised", "focused", "happy", "sleepy", "sad", "angry"]
MODES = ["idle", "listening", "thinking", "charging", "alert"]
STYLE_FIELDS = ["radius", "thickness", "arc", "facing", "tilt", "squash", "hue", "saturation", "brightness",
                "glow", "glow_amount", "hot_core", "breathing", "gaze_bias_y"]
PRESETS = {
    "neutral":   [120, 22, 360, 180, 0, 1.00, 192, 0.85, 1.00, 26, 0.50, 0.35, 0.12, 0.00],
    "surprised": [165, 13, 360, 180, 0, 1.06, 192, 0.70, 1.00, 36, 0.60, 0.50, 0.00, 0.05],
    "focused":   [76, 26, 360, 180, 0, 0.92, 192, 0.95, 1.00, 16, 0.45, 0.45, 0.00, 0.00],
    "happy":     [112, 24, 170, 0, 0, 0.85, 42, 0.85, 1.00, 28, 0.55, 0.40, 0.15, 0.12],
    "sleepy":    [116, 18, 180, 180, 0, 0.50, 222, 0.70, 0.50, 22, 0.40, 0.20, 0.40, -0.30],
    "sad":       [104, 18, 290, 180, -38, 0.90, 218, 0.80, 0.70, 24, 0.45, 0.25, 0.10, -0.35],
    "angry":     [100, 26, 285, 180, 38, 0.88, 6, 0.95, 1.00, 30, 0.60, 0.45, 0.00, -0.05],
}
MODE_COLOURS = [(192, 0.85), (150, 0.75), (270, 0.60), (38, 0.90), (0, 0.95)]

# (property, default, min, max, description); the int ones step
PROPS = [
    ("eye_expression", -1, -1, 6, "Eyes: -1 leave alone; 0 neutral, 1 surprised, 2 focused, 3 happy, 4 sleepy, 5 sad, 6 angry"),
    ("eye_mode", -1, -1, 4, "Eye colour: -1 leave alone; 0 idle, 1 listening, 2 thinking, 3 charging, 4 alert"),
    ("eye_gaze", 0, 0, 1, "1: aim the eyes at eye_gaze_x/y; 0: leave the gaze alone"),
    ("eye_gaze_x", 0.0, -1.0, 1.0, "Gaze, as seen facing the robot: + is your right (the robot's left)"),
    ("eye_gaze_y", 0.0, -1.0, 1.0, "Gaze: + up"),
    ("eye_blink", 0, 0, 1, "Key 1 on the frame a blink starts"),
]
STEPPED = {"eye_expression", "eye_mode", "eye_gaze", "eye_blink"}

SCREENS = {"R": -0.038, "L": 0.038}   # y of each screen's centre on the head (m); R is the robot's right
SCREEN_X = 0.1062                     # just proud of the face plate (0.106)
SCREEN_RADIUS = 0.0222                # the panel's lit area
BEZEL_RADIUS = 0.023                  # fills the face's opening


# --------------------------------------------------------------------------------------------------
# The names and presets, from the repo when it's there
# --------------------------------------------------------------------------------------------------

def repo_dir():
    blend = bpy.data.filepath
    return os.path.normpath(os.path.join(os.path.dirname(blend), "..", "..")) if blend else None


def load_sources():
    global EXPRESSIONS, MODES, PRESETS, MODE_COLOURS
    root = repo_dir()
    if not root:
        return
    try:
        text = open(os.path.join(root, "shared", "include", "draxi", "eye_command.hpp")).read()
        for name, target in (("kExpressionNames", "EXPRESSIONS"), ("kModeNames", "MODES")):
            m = re.search(name + r"\[\]\s*=\s*\{([^}]*)\}", text)
            if m:
                globals()[target] = re.findall(r'"([^"]+)"', m.group(1))
    except OSError:
        pass
    try:
        src = open(os.path.join(root, "eyes", "src", "eyes.cpp")).read()
        presets = {}
        for name, body in re.findall(r"/\*\s*(\w+)\s*\*/\s*\{([^}]*)\}", src):
            values = [float(v.strip().rstrip("f")) for v in body.split(",") if v.strip()]
            if len(values) == len(STYLE_FIELDS):
                presets[name.lower()] = values
        if presets:
            PRESETS = presets
        m = re.search(r"kModes\[\]\s*=\s*\{(.*?)\};", src, re.S)
        if m:
            pairs = re.findall(r"\{\s*([\d.]+)f?\s*,\s*([\d.]+)f?\s*\}", m.group(1))
            if pairs:
                MODE_COLOURS = [(float(h), float(s)) for h, s in pairs]
    except OSError:
        pass


load_sources()


# --------------------------------------------------------------------------------------------------
# Reading the tracks (the exporter uses these too)
# --------------------------------------------------------------------------------------------------

def curves(obj, action=None):
    """The F-curves of obj's action (or the given one), for obj's slot"""
    ad = obj.animation_data
    action = action or (ad.action if ad else None)
    if action is None:
        return []
    if hasattr(action, "fcurves"):   # Blender before 5.0
        return list(action.fcurves)
    from bpy_extras import anim_utils
    slot = ad.action_slot if ad and ad.action == action else (action.slots[0] if len(action.slots) else None)
    if slot is None:
        return []
    bag = anim_utils.action_get_channelbag_for_slot(action, slot)
    return list(bag.fcurves) if bag else []


def track(obj, prop, action=None):
    path = '["%s"]' % prop
    return next((fc for fc in curves(obj, action) if fc.data_path == path), None)


def stepped(fc, frame, before=None):
    """The value of the last key at or before frame (before the first key: `before`)"""
    if fc is None:
        return before
    value = before
    for kp in sorted(fc.keyframe_points, key=lambda k: k.co.x):
        if kp.co.x <= frame + 1e-4:
            value = kp.co.y
        else:
            break
    return value


def blink_frames(fc):
    return sorted(int(round(kp.co.x)) for kp in fc.keyframe_points if kp.co.y >= 0.5) if fc else []


def eyes_at(obj, frame, action=None):
    """The eye tracks at a frame: expression and mode (-1 = leave), gaze (None = leave), blink here"""
    expression = stepped(track(obj, "eye_expression", action), frame, -1)
    mode = stepped(track(obj, "eye_mode", action), frame, -1)
    gaze_on = stepped(track(obj, "eye_gaze", action), frame, 0)
    gaze = None
    if gaze_on is not None and gaze_on >= 0.5:
        fx, fy = track(obj, "eye_gaze_x", action), track(obj, "eye_gaze_y", action)
        gx = fx.evaluate(frame) if fx else float(obj.get("eye_gaze_x", 0.0))
        gy = fy.evaluate(frame) if fy else float(obj.get("eye_gaze_y", 0.0))
        gaze = (max(-1.0, min(1.0, gx)), max(-1.0, min(1.0, gy)))
    blinks = blink_frames(track(obj, "eye_blink", action))
    return {
        "expression": int(round(expression)) if expression is not None else -1,
        "mode": int(round(mode)) if mode is not None else -1,
        "gaze": gaze,
        "blink": int(round(frame)) in blinks,
        "last_blink": max((b for b in blinks if b <= frame + 1e-4), default=None),
    }


# --------------------------------------------------------------------------------------------------
# Keying
# --------------------------------------------------------------------------------------------------

def key(obj, prop, value, frame):
    obj[prop] = int(value) if prop in STEPPED else float(value)
    obj.keyframe_insert('["%s"]' % prop, frame=frame)
    if prop in STEPPED:
        fc = track(obj, prop)
        if fc is not None:
            for kp in fc.keyframe_points:
                kp.interpolation = "CONSTANT"


# --------------------------------------------------------------------------------------------------
# The preview: eyes/src/eyes.cpp's Animator::ring and renderEye, in NumPy
# --------------------------------------------------------------------------------------------------

def hsv(h, s, v):
    h = (h % 360) / 60.0
    i = int(h) % 6
    f = h - int(h)
    p, q, t = v * (1 - s), v * (1 - s * f), v * (1 - s * (1 - f))
    return [(v, t, p), (q, v, p), (p, v, t), (p, q, v), (t, p, v), (v, p, q)][i]


def style_for(eyes):
    """The style shown: the expression's preset with the mode's colour; grey and dim when left alone"""
    if 0 <= eyes["expression"] < len(EXPRESSIONS):
        s = dict(zip(STYLE_FIELDS, PRESETS.get(EXPRESSIONS[eyes["expression"]], PRESETS["neutral"])))
    else:
        s = dict(zip(STYLE_FIELDS, PRESETS["neutral"]))
        s["saturation"], s["brightness"], s["glow_amount"] = 0.0, 0.3, 0.3
    if 0 <= eyes["mode"] < len(MODE_COLOURS):
        s["hue"], s["saturation"] = MODE_COLOURS[eyes["mode"]]
    return s


def blink_scale(frame, last_blink, fps):
    if last_blink is None:
        return 1.0
    p = (frame - last_blink) / fps / 0.2
    if p < 0 or p >= 1:
        return 1.0
    s = 1 - p / 0.4 if p < 0.4 else (p - 0.4) / 0.6
    return max(0.02, s * s * (3 - 2 * s))


def ring(s, side, gaze, blink, n):
    half = 233.0
    rx = s["radius"]
    ry = max(0.6, s["radius"] * s["squash"] * blink)
    reach = max(rx, ry) + 0.5 * s["thickness"] + 6
    travel = max(0.0, half - reach)
    gx, gy = gaze if gaze else (0.0, 0.0)
    ox = gx * travel
    oy = max(-1.0, min(1.0, gy + s["gaze_bias_y"])) * travel
    length = math.hypot(ox, oy)
    if length > travel > 0:
        ox, oy = ox * travel / length, oy * travel / length
    k = n / 466.0
    return dict(cx=(half + ox) * k, cy=(half - oy) * k, rx=rx * k, ry=ry * k, t=s["thickness"] * k, arc=s["arc"],
                facing=s["facing"] + side * s["tilt"], glow=s["glow"] * k, amount=s["glow_amount"], core=s["hot_core"],
                colour=hsv(s["hue"], max(0.0, min(1.0, s["saturation"])), 1.0), bright=max(0.0, min(1.0, s["brightness"])))


def render(e, n):
    """n x n x 3 floats, row 0 at the top, as seen facing the robot"""
    ys, xs = np.mgrid[0:n, 0:n].astype(np.float32) + 0.5
    R = n / 2.0
    inside = (xs - R) ** 2 + (ys - R) ** 2 <= R * R
    px, py = xs - e["cx"], e["cy"] - ys
    rx, ry = max(0.5, e["rx"]), max(0.5, e["ry"])
    ht, glow = max(0.5, e["t"] / 2), max(0.5, e["glow"])
    if abs(rx - ry) < 0.01 * rx:
        rp = np.hypot(px, py)
        d = np.abs(rp - rx) - ht
        safe = np.maximum(rp, 1e-6)
        ux, uy = px / safe, py / safe
    else:
        ax, ay = np.abs(px), np.abs(py)
        tx = np.full_like(ax, 0.70710678)
        ty = np.full_like(ax, 0.70710678)
        a2b2 = rx * rx - ry * ry
        for _ in range(3):
            x, y = rx * tx, ry * ty
            ex, ey = a2b2 * tx ** 3 / rx, -a2b2 * ty ** 3 / ry
            r = np.hypot(x - ex, y - ey)
            q = np.maximum(np.hypot(ax - ex, ay - ey), 1e-9)
            tx = np.clip(((ax - ex) * r / q + ex) / rx, 0, 1)
            ty = np.clip(((ay - ey) * r / q + ey) / ry, 0, 1)
            t = np.hypot(tx, ty)
            tx, ty = tx / t, ty / t
        d = np.hypot(ax - rx * tx, ay - ry * ty) - ht
        ux, uy = np.where(px < 0, -tx, tx), np.where(py < 0, -ty, ty)
    if e["arc"] < 359.5:
        h, phi = math.radians(e["arc"] / 2), math.radians(e["facing"])
        off = ux * math.sin(phi) + uy * math.cos(phi) < math.cos(h)
        caps = [np.hypot(px - rx * math.sin(a), py - ry * math.cos(a)) for a in (phi - h, phi + h)]
        d = np.where(off, np.minimum(*caps) - ht, d)
    edge = np.clip(0.5 - d, 0, 1)
    g = e["amount"] * np.exp(-np.maximum(d, 0) / glow)
    intensity = np.maximum(edge, g)
    white = e["core"] * edge * np.where(d < 0, np.clip(-d / ht, 0, 1), 0)
    colour = np.array(e["colour"], dtype=np.float32)
    rgb = (colour + (1 - colour) * white[..., None]) * (intensity * e["bright"])[..., None]
    rgb[~inside] = 0
    return np.clip(rgb, 0, 1)


_last = {}


def update_preview(scene, depsgraph=None):
    arm = scene.objects.get(ARMATURE)
    if arm is None or np is None:
        return
    frame = scene.frame_current
    fps = scene.render.fps / scene.render.fps_base or FPS_DEFAULT
    eyes = eyes_at(arm, frame)
    s = style_for(eyes)
    blink = blink_scale(frame, eyes["last_blink"], fps)
    signature = (tuple(sorted(s.items())), eyes["gaze"], round(blink, 3))
    for side_name, side in (("R", 1), ("L", -1)):
        image = bpy.data.images.get("eye_%s_preview" % side_name)
        if image is None:
            continue
        if _last.get(side_name) == signature:
            continue
        _last[side_name] = signature
        n = image.size[0]
        rgb = render(ring(s, side, eyes["gaze"], blink, n), n)
        rgba = np.concatenate([np.flipud(rgb), np.ones((n, n, 1), np.float32)], axis=2)   # Blender: row 0 at the bottom
        image.pixels.foreach_set(rgba.astype(np.float32).ravel())
        image.update()


def solid_views():
    """The 3D views' shading settings in every window layout"""
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                for space in area.spaces:
                    if space.type == "VIEW_3D":
                        yield space.shading


def show_in_solid(force=False):
    """Solid shading colours objects by their material's flat colour, which hides the screens' image:
    switch it to Texture, which shows the eyes and colours everything else as before. Without force,
    only views still on the default (Material) are changed."""
    for shading in solid_views():
        if force or shading.color_type == "MATERIAL":
            shading.color_type = "TEXTURE"


# --------------------------------------------------------------------------------------------------
# Setting up a .blend: the properties, the screens, this script (add_eyes.py and build_rig.py call it)
# --------------------------------------------------------------------------------------------------

def install(scene):
    arm = scene.objects[ARMATURE]
    for prop, default, lo, hi, description in PROPS:
        if prop not in arm:
            arm[prop] = default
        ui = arm.id_properties_ui(prop)
        if isinstance(default, float):
            ui.update(min=lo, max=hi, soft_min=lo, soft_max=hi, description=description)
        else:
            ui.update(min=int(lo), max=int(hi), description=description)
    head = scene.objects["link_head"]
    coll = head.users_collection[0]

    bezel_mat = bpy.data.materials.get("eye_bezel") or bpy.data.materials.new("eye_bezel")
    bezel_mat.diffuse_color = (0.01, 0.01, 0.012, 1)
    bezel_mat.use_nodes = True
    bsdf = bezel_mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = (0.01, 0.01, 0.012, 1)
        bsdf.inputs["Roughness"].default_value = 0.15

    for side_name, y in SCREENS.items():
        image = bpy.data.images.get("eye_%s_preview" % side_name) or \
            bpy.data.images.new("eye_%s_preview" % side_name, PREVIEW_PX, PREVIEW_PX, alpha=False)
        image.use_fake_user = True
        mat = bpy.data.materials.get("eye_%s" % side_name) or bpy.data.materials.new("eye_%s" % side_name)
        mat.use_nodes = True
        mat.diffuse_color = (0.02, 0.02, 0.025, 1)
        nodes, links = mat.node_tree.nodes, mat.node_tree.links
        nodes.clear()
        tex = nodes.new("ShaderNodeTexImage")
        tex.image = image
        tex.location = (-400, 0)
        emit = nodes.new("ShaderNodeEmission")
        emit.inputs["Strength"].default_value = 3.0
        emit.location = (-150, 0)
        out = nodes.new("ShaderNodeOutputMaterial")
        out.location = (100, 0)
        links.new(tex.outputs["Color"], emit.inputs["Color"])
        links.new(emit.outputs["Emission"], out.inputs["Surface"])

        for name, x, radius, material, uv in (("eye_screen_%s" % side_name, SCREEN_X, SCREEN_RADIUS, mat, True),
                                              ("eye_bezel_%s" % side_name, SCREEN_X - 0.0003, BEZEL_RADIUS, bezel_mat, False)):
            old = bpy.data.objects.get(name)
            if old is not None:
                bpy.data.objects.remove(old)
            mesh = bpy.data.meshes.new(name)
            segments = 48
            verts = [(0.0, 0.0, 0.0)] + [(0.0, radius * math.cos(2 * math.pi * i / segments),
                                          radius * math.sin(2 * math.pi * i / segments)) for i in range(segments)]
            faces = [(0, 1 + i, 1 + (i + 1) % segments) for i in range(segments)]   # facing +x (out of the face)
            mesh.from_pydata(verts, [], faces)
            if uv:
                layer = mesh.uv_layers.new(name="UVMap")
                for loop in mesh.loops:
                    _, vy, vz = verts[loop.vertex_index]
                    # u to the robot's left (your right facing it), v up
                    layer.data[loop.index].uv = (0.5 + vy / (2 * radius), 0.5 + vz / (2 * radius))
            mesh.materials.append(material)
            obj = bpy.data.objects.new(name, mesh)
            coll.objects.link(obj)
            obj.parent = head
            obj.matrix_parent_inverse.identity()
            obj.location = (x, y, 0.0)
            obj.hide_select = True

    text = bpy.data.texts.get("draxi_eyes.py") or bpy.data.texts.new("draxi_eyes.py")
    here = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() and os.path.exists(__file__) else None
    if here:
        text.from_string(open(os.path.join(here, "draxi_eyes.py")).read())
    text.use_module = True
    show_in_solid()
    update_preview(scene)


# --------------------------------------------------------------------------------------------------
# The panel (View3D sidebar > Draxi)
# --------------------------------------------------------------------------------------------------

class DRAXI_OT_eye_key(bpy.types.Operator):
    """Key this on the Draxi armature at the current frame"""
    bl_idname = "draxi.eye_key"
    bl_label = "Key eyes"
    bl_options = {"REGISTER", "UNDO"}
    prop: bpy.props.StringProperty()
    value: bpy.props.FloatProperty()

    def execute(self, context):
        arm = context.scene.objects.get(ARMATURE)
        if arm is None:
            self.report({"ERROR"}, "No Draxi armature")
            return {"CANCELLED"}
        frame = context.scene.frame_current
        if self.prop == "show_in_solid":
            show_in_solid(force=True)
            return {"FINISHED"}
        if self.prop == "gaze_here":
            key(arm, "eye_gaze", 1, frame)
            key(arm, "eye_gaze_x", arm.get("eye_gaze_x", 0.0), frame)
            key(arm, "eye_gaze_y", arm.get("eye_gaze_y", 0.0), frame)
        elif self.prop == "eye_blink":
            key(arm, "eye_blink", 1, frame)
            key(arm, "eye_blink", 0, frame + 1)   # so the property doesn't stay at 1
        else:
            key(arm, self.prop, self.value, frame)
        _last.clear()
        update_preview(context.scene)
        return {"FINISHED"}


class DRAXI_PT_eyes(bpy.types.Panel):
    bl_label = "Draxi Eyes"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "Draxi"

    def draw(self, context):
        layout = self.layout
        arm = context.scene.objects.get(ARMATURE)
        if arm is None or "eye_expression" not in arm:
            layout.label(text="Run add_eyes.py on this file first")
            return
        frame = context.scene.frame_current
        eyes = eyes_at(arm, frame)
        e, m = eyes["expression"], eyes["mode"]
        layout.label(text="Frame %d: %s, %s colour" % (frame, EXPRESSIONS[e].title() if 0 <= e < len(EXPRESSIONS) else "left alone",
                                                         MODES[m] if 0 <= m < len(MODES) else "its own"))

        layout.label(text="Expression (keys at this frame)")
        grid = layout.grid_flow(columns=4, align=True)
        for i, name in enumerate(EXPRESSIONS):
            op = grid.operator("draxi.eye_key", text=name.title(), depress=(i == e))
            op.prop, op.value = "eye_expression", i
        op = grid.operator("draxi.eye_key", text="Leave", depress=(e < 0))
        op.prop, op.value = "eye_expression", -1

        layout.label(text="Colour")
        grid = layout.grid_flow(columns=3, align=True)
        for i, name in enumerate(MODES):
            op = grid.operator("draxi.eye_key", text=name.title(), depress=(i == m))
            op.prop, op.value = "eye_mode", i
        op = grid.operator("draxi.eye_key", text="Leave", depress=(m < 0))
        op.prop, op.value = "eye_mode", -1

        layout.label(text="Gaze (you facing the robot)")
        col = layout.column(align=True)
        col.prop(arm, '["eye_gaze_x"]', text="Right / left", slider=True)
        col.prop(arm, '["eye_gaze_y"]', text="Up / down", slider=True)
        row = layout.row(align=True)
        op = row.operator("draxi.eye_key", text="Key gaze here", depress=eyes["gaze"] is not None)
        op.prop = "gaze_here"
        op = row.operator("draxi.eye_key", text="Leave gaze")
        op.prop, op.value = "eye_gaze", 0

        op = layout.operator("draxi.eye_key", text="Blink here", depress=eyes["blink"])
        op.prop = "eye_blink"

        shading = context.space_data.shading if context.space_data and context.space_data.type == "VIEW_3D" else None
        if shading is not None and shading.type == "SOLID" and shading.color_type != "TEXTURE":
            layout.separator()
            layout.label(text="Solid view hides the eyes:")
            op = layout.operator("draxi.eye_key", text="Show eyes in Solid view")
            op.prop = "show_in_solid"


CLASSES = (DRAXI_OT_eye_key, DRAXI_PT_eyes)


def register():
    for cls in CLASSES:
        existing = getattr(bpy.types, cls.__name__, None)
        if existing is not None:
            try:
                bpy.utils.unregister_class(existing)
            except RuntimeError:
                pass
        bpy.utils.register_class(cls)
    for handlers in (bpy.app.handlers.frame_change_post, bpy.app.handlers.depsgraph_update_post):
        for h in list(handlers):
            if getattr(h, "__name__", "") == "draxi_eyes_update":
                handlers.remove(h)

    def draxi_eyes_update(scene, depsgraph=None):
        try:
            update_preview(scene, depsgraph)
        except Exception as error:   # never break scrubbing over the preview
            print("draxi_eyes:", error)

    bpy.app.handlers.frame_change_post.append(draxi_eyes_update)
    bpy.app.handlers.depsgraph_update_post.append(draxi_eyes_update)
    try:
        show_in_solid()
    except Exception as error:
        print("draxi_eyes:", error)
    if bpy.context.scene is not None:
        _last.clear()
        draxi_eyes_update(bpy.context.scene)


register()
