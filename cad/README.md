## CAD geometry

`draxi.xml` (MuJoCo) and `draxi.urdf` take their meshes and joint positions from the Fusion STEP export.
Regenerate them after changing the CAD with:

```powershell
python -I cad\generate_geometry.py C:\path\to\draxie.step          # writes meshes, updates both files
python -I cad\generate_geometry.py C:\path\to\draxie.step --list   # just lists which link each part goes to
```

It needs Python with the `cadquery-ocp` package. Each top-level STEP component goes to a link (the
neck is split between its three links, and the knee crank and ankle cradle are taken out of the
thigh and foot); every link gets a visual mesh per material and a collision mesh per solid, in
`meshes/visual` and `meshes/collision`. The material comes from the part and Fusion's body names:
motors, steel hardware, electronics (the eye boards, the camera) and printed parts, except the body
named `visor`, drawn clear, the `face-plate`, drawn matte black, and the AMOLEDs' `cover_glass...`
bodies, drawn as black glass. The feet stand on their pads: the flat faces at the bottom of each foot
become box geoms. If you rename or add parts in Fusion, update `COMPONENT_LINKS` (and
`LINK_ORIGINS` if a joint moves) in the script.

Masses and inertias are kept as they are in the two files, since the STEP has no materials. Joint
positions that change in the CAD also need changing in `control/src/draxi.cpp`, which the gait code
uses (the sim checks the joint limits against the model, not the geometry).

The lit eye screens are not from the STEP: `eye_screen_R` and `eye_screen_L` are child bodies of the
head, on the front of the AMOLED boards' cover glass, with the disc mesh `meshes/eyes/eye_screen.obj`
and the textures `eye_R` and `eye_L`, which the sim draws into. `generate_geometry.py` leaves them
alone. If the boards move in the CAD, move the two bodies to match (and `SCREEN_X` / `SCREENS` in
`blender/draxi_eyes.py`). Bring new meshes into the Blender rig with `blender/update_meshes.py`.
