"""Add Draxi's eyes to draxi.blend: the eye tracks on the armature, the two face screens with their
live preview, and the draxi_eyes.py text that runs them (see draxi_eyes.py). Safe to run again: it
updates the script and remakes the screens, and leaves keyed eye tracks as they are.

    blender cad/blender/draxi.blend --background --python cad/blender/add_eyes.py

(build_rig.py does the same for a new file.)
"""
import os
import sys

import bpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import draxi_eyes  # noqa: E402

draxi_eyes.install(bpy.context.scene)
bpy.ops.wm.save_mainfile()
print("Added the eyes to %s" % bpy.data.filepath)
