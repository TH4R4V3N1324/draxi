"""Draxi's centre of mass, live in Blender: the "CoM" sphere sits on it and "CoM_ground" on the floor
under it, green while it's over the feet on the floor (inside their pads) and red when it isn't, so a
pose that would tip shows straight away. Stored in draxi.blend by build_rig.py and run on load.

The masses are the links' (custom properties "mass" and "com" on the link_* empties, from the URDF);
the pads are the foot links' contact boxes ("pads"). A foot counts as down with a pad within 4 mm of
the floor (z = 0).
"""
import json

import bpy
from mathutils import Vector

DOWN = 0.004   # m


def hull(points):
    """Convex hull, anticlockwise (monotone chain)"""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def inside(p, poly):
    if len(poly) < 3:
        return False
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < 0:
            return False
    return True


def centre_of_mass(scene):
    total, moment = 0.0, Vector()
    for o in scene.objects:
        if o.name.startswith("link_") and "mass" in o:
            m = float(o["mass"])
            total += m
            moment += m * (o.matrix_world @ Vector(o["com"]))
    return moment / total if total > 0 else None


def support(scene):
    corners = []
    for side in "LR":
        foot = scene.objects.get("link_foot_" + side)
        if foot is None or "pads" not in foot:
            continue
        pts = []
        for cx, cy, cz, hx, hy, hz in json.loads(foot["pads"]):
            for sx in (-1, 1):
                for sy in (-1, 1):
                    pts.append(foot.matrix_world @ Vector((cx + sx * hx, cy + sy * hy, cz - hz)))
        if pts and min(p.z for p in pts) < DOWN:
            corners += [(round(p.x, 5), round(p.y, 5)) for p in pts]
    return hull(corners)


def update(scene, depsgraph=None):
    com = centre_of_mass(scene)
    marker, ground = scene.objects.get("CoM"), scene.objects.get("CoM_ground")
    if com is None or marker is None or ground is None:
        return
    # Only write when something moved, so this doesn't set off another update
    if (marker.location - com).length > 1e-6:
        marker.location = com
        ground.location = (com.x, com.y, 0.0)
    ok = inside((com.x, com.y), support(scene))
    colour = (0.1, 0.8, 0.2, 1) if ok else (0.9, 0.15, 0.1, 1)
    mat = ground.active_material
    if mat is not None and tuple(mat.diffuse_color) != colour:
        mat.diffuse_color = colour


def register():
    for handlers in (bpy.app.handlers.frame_change_post, bpy.app.handlers.depsgraph_update_post):
        for h in list(handlers):
            if getattr(h, "__name__", "") == "draxi_com_update":
                handlers.remove(h)

    def draxi_com_update(scene, depsgraph=None):
        update(scene, depsgraph)

    bpy.app.handlers.frame_change_post.append(draxi_com_update)
    bpy.app.handlers.depsgraph_update_post.append(draxi_com_update)
    if bpy.context.scene is not None:
        update(bpy.context.scene)


register()
