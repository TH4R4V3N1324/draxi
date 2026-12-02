"""Swap the link meshes in draxi.blend for the ones in cad/meshes/visual (after generate_geometry.py),
keeping everything else: the rig, the actions, the eyes. Then move the eye screens to match draxi.xml.

    blender cad/blender/draxi.blend --background --python cad/blender/update_meshes.py

It only changes the meshes. If a joint moved in the CAD, the rig is out of date: build a fresh file
with build_rig.py and append your actions into it.
"""
import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_rig  # noqa: E402
import draxi_eyes  # noqa: E402

links, _ = build_rig.read_urdf()
replaced = 0
for link, info in links.items():
    empty = bpy.data.objects.get("link_" + link)
    if empty is None:
        continue
    coll = empty.users_collection[0]
    for child in [c for c in empty.children if c.type == "MESH" and c.name.startswith(link + "_")]:
        mesh = child.data
        bpy.data.objects.remove(child)
        if mesh.users == 0:
            bpy.data.meshes.remove(mesh)
    build_rig.import_link_meshes(link, empty, info["visuals"], coll)
    replaced += len(info["visuals"])

draxi_eyes.install(bpy.context.scene)   # the screens, at the boards' new place
bpy.ops.wm.save_mainfile()
print("Updated %d link meshes in %s" % (replaced, bpy.data.filepath))
