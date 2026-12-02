"""Regenerate Draxi's sim meshes and model geometry from the Fusion STEP export.

    python -I cad/generate_geometry.py path/to/draxie.step          # write meshes, update draxi.xml/.urdf
    python -I cad/generate_geometry.py path/to/draxie.step --list   # just list the parts and where they go

Needs Python with the `cadquery-ocp` package (OpenCascade).

The STEP is in millimetres with Fusion's axes; the robot frame is x forward (STEP +Y), y left (STEP -X),
z up, in metres, with base_link at the STEP origin. The CAD pose is the model's zero pose: thighs hanging
straight down, shins pointing forward, neck level.

Each top-level STEP component goes to one link (the neck is split between its three links by which motor
or pivot each solid sits on). Every link gets one visual mesh per material (printed, motor, steel) and a
collision mesh per solid, all in the link's frame. The feet stand on their pads: the flat faces at the
bottom of each foot become box geoms, so the contact is exactly the pads.

Masses and inertias are left as they are in draxi.xml and draxi.urdf: the STEP has no materials.
"""
import argparse
import re
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

from OCP.BRep import BRep_Builder
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.GeomAbs import GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
from OCP.collections import Sequence_TDF_Label
from OCP.gp import gp_Pnt, gp_Trsf

CAD = Path(__file__).resolve().parent
MESHES = CAD / "meshes"
VISUAL_MIN_MM3 = 50.0       # smaller solids (balls, seals, tiny screws) are left out of the visuals
MOTOR_MIN_MM3 = 1500.0      # and the motors' small parts (fins, bolts, gears), which only bloat the meshes
COLLISION_MIN_MM3 = 1000.0  # and smaller still out of the collision meshes
VISUAL_DEFLECTION_MM = 0.6
MOTOR_DEFLECTION_MM = 2.0     # the motors are dark cylinders in the viewer: their fins and gears needn't be fine
COLLISION_DEFLECTION_MM = 3.0

HIP_Z = -0.077              # the hip axes' crossing point below base_link (m)

# Link frames in the robot frame at the zero pose (m): each on its joint axis (see draxi.cpp)
LINK_ORIGINS = {"base_link": (0.0, 0.0, 0.0),
                "neck_yaw": (0.08, 0.0, 0.035), "neck_link": (0.08, 0.0, 0.067),
                "neck_nod": (0.14, 0.0, 0.067), "head": (0.1815, 0.0, 0.067)}
for _s, _y in (("L", 1), ("R", -1)):
    LINK_ORIGINS.update({
        "hip_yaw_" + _s: (0.0, _y * 0.048, HIP_Z), "hip_roll_" + _s: (0.0, _y * 0.048, HIP_Z),
        "thigh_" + _s: (0.0, _y * 0.048, HIP_Z),
        "knee_crank_" + _s: (0.0, _y * 0.1006, HIP_Z), "pushrod_" + _s: (-0.025, _y * 0.0908, HIP_Z),
        "shin_" + _s: (0.0, _y * 0.092, HIP_Z - 0.09),
        "ankle_" + _s: (0.1, _y * 0.094, HIP_Z - 0.09), "foot_" + _s: (0.1, _y * 0.094, HIP_Z - 0.09),
    })

COMPONENT_LINKS = {"body-frame": "base_link", "head": "head"}
for _s in "LR":
    COMPONENT_LINKS.update({_s + "-hip-yaw-frame": "hip_yaw_" + _s, _s + "-hip-roll-frame": "hip_roll_" + _s,
                            _s + "-thigh": "thigh_" + _s, _s + "-pushrod_c-c90": "pushrod_" + _s,
                            _s + "-shin": "shin_" + _s, _s + "-foot": "foot_" + _s})

STEEL = ("ISO ", "DIN ", "Screw", "Nut", "F688", "6810", "6000", "2RS", "ring", "balls", "seals", "pin",
         "stud", "jam_nuts", "washer", "spacer", "rod_end")


def name_of(label):
    a = TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else ""


def base(name):
    return re.sub(r":\d+$", "", name)


def to_robot_mm(x, y, z):
    return (y, -x, z)


def props(shape):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, p)
    c = p.CentreOfMass()
    return to_robot_mm(c.X(), c.Y(), c.Z()), p.Mass()


# Visual materials, by the body's name (Fusion's body names come through as the last path entry)
MATERIALS = ("printed", "motor", "steel", "electronics", "screen_glass", "visor", "matte_black")


def material(path):
    joined = "/".join(path)
    if path[-1] == "visor":
        return "visor"          # the clear visor in front of the eyes (and the camera)
    if path[-1] == "face-plate":
        return "matte_black"    # the face plate behind it: dark matte black
    if path[-1].startswith("cover_glass"):
        return "screen_glass"   # the AMOLEDs' black cover glass, which the sim's eye screens sit on
    if "RS0" in joined or "FL46" in joined:
        return "motor"
    if "AMOLED" in joined or "Camera" in joined:
        return "electronics"
    if any(k in joined for k in STEEL):
        return "steel"
    return "printed"


def leaves(label, loc, path, names):
    """Every leaf solid under a component label, placed in the assembly, with its name path (ending in
    the solid's body name, from names: the STEP reader's transfer results)"""
    world = loc.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
    target = label
    if XCAFDoc_ShapeTool.IsReference_s(label):
        target = TDF_Label()
        XCAFDoc_ShapeTool.GetReferredShape_s(label, target)
    path = path + [name_of(label)]
    comps = Sequence_TDF_Label()
    if XCAFDoc_ShapeTool.IsAssembly_s(target) and XCAFDoc_ShapeTool.GetComponents_s(target, comps):
        for i in range(1, comps.Length() + 1):
            yield from leaves(comps.Value(i), world, path, names)
    else:
        ex = TopExp_Explorer(XCAFDoc_ShapeTool.GetShape_s(target), TopAbs_SOLID)
        while ex.More():
            entity = names.EntityFromShapeResult(ex.Current(), 1)
            body = entity.Name().ToCString() if entity is not None and hasattr(entity, "Name") else ""
            solid = ex.Current().Moved(world)
            yield path + [body], TopoDS.Solid_s(solid) if hasattr(TopoDS, "Solid_s") else TopoDS.Solid(solid)
            ex.Next()


def neck_link(path, centre):
    """The neck: the pitch motor (x 80) and its bracket ride the yaw, the two side plates between the
    pitch and nod pivots (centred at x 110) are the neck link, the nod motor (x 140) and its bracket
    ride the nod"""
    x = centre[0]
    motor = "RS05" in "/".join(path)
    if x < 95.0:
        return "neck_yaw"
    if x < 125.0 and not motor:
        return "neck_link"
    return "neck_nod"


def link_of(path, centre, volume):
    top = base(path[0])
    side = top[0]
    if top in COMPONENT_LINKS:
        link = COMPONENT_LINKS[top]
        x, y, z = centre
        if link.startswith("thigh_") and material(path) == "printed" and volume > 5000 \
                and abs(x) < 8 and abs(z - HIP_Z * 1000) < 5 and 95 < abs(y) < 106:
            return "knee_crank_" + side   # the crank on the hip pitch axis, turned by the knee motor
        if link.startswith("foot_") and abs(z - (HIP_Z - 0.09) * 1000) < 5 and x < 125:
            return "ankle_" + side        # the cradle on the ankle pitch axis, and its bearing
        return link
    if top.startswith("RS05"):   # the ankle roll motors sit on the feet
        return "foot_L" if centre[1] > 0 else "foot_R"
    if top == "neck":
        return neck_link(path, centre)
    raise ValueError("No link for STEP component " + "/".join(path))


def read(step):
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if not reader.ReadFile(str(step)).name.endswith("RetDone") or not reader.Transfer(doc):
        raise RuntimeError("Could not read " + str(step))
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    names = reader.Reader().WS().TransferReader()
    roots = Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    comps = Sequence_TDF_Label()
    XCAFDoc_ShapeTool.GetComponents_s(roots.Value(1), comps)
    parts = []
    for i in range(1, comps.Length() + 1):
        for path, solid in leaves(comps.Value(i), TopLoc_Location(), [], names):
            centre, volume = props(solid)
            parts.append(dict(path=path, solid=solid, centre=centre, volume=volume,
                              link=link_of(path, centre, volume), material=material(path)))
    return parts


def to_link(shape, link):
    """A shape moved from the STEP (mm) into its link's frame (m)"""
    ox, oy, oz = LINK_ORIGINS[link]
    t = gp_Trsf()
    t.SetValues(0.0, 1.0, 0.0, -ox * 1000.0,
                -1.0, 0.0, 0.0, -oy * 1000.0,
                0.0, 0.0, 1.0, -oz * 1000.0)
    s = gp_Trsf()
    s.SetScale(gp_Pnt(0.0, 0.0, 0.0), 0.001)
    return BRepBuilderAPI_Transform(shape, s.Multiplied(t), True).Shape()


def compound(shapes):
    c = TopoDS_Compound()
    b = BRep_Builder()
    b.MakeCompound(c)
    for s in shapes:
        b.Add(c, s)
    return c


def write_stl(shape, path, deflection_mm, angle=0.5):
    path.parent.mkdir(parents=True, exist_ok=True)
    BRepMesh_IncrementalMesh(shape, deflection_mm / 1000.0, False, angle, True)
    w = StlAPI_Writer()
    w.ASCIIMode = False
    if not w.Write(shape, str(path)) or path.stat().st_size <= 84:
        raise RuntimeError("Could not write " + str(path))


def pads(foot_solids, link):
    """The flat faces at the bottom of a foot, as boxes in the foot's frame: (centre, half sizes), m"""
    faces = []
    for solid in foot_solids:
        ex = TopExp_Explorer(solid, TopAbs_FACE)
        while ex.More():
            f = TopoDS.Face(ex.Current())
            if BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane:
                b = Bnd_Box()
                BRepBndLib.Add_s(f, b)
                lo, hi = b.CornerMin(), b.CornerMax()
                if hi.Z() - lo.Z() < 1e-3:
                    faces.append((lo, hi))
            ex.Next()
    zmin = min(lo.Z() for lo, _ in faces)
    ox, oy, oz = LINK_ORIGINS[link]
    out = []
    for lo, hi in faces:
        if lo.Z() > zmin + 0.01:
            continue
        x0, y0 = to_robot_mm(hi.X(), lo.Y(), 0)[:2]
        x1, y1 = to_robot_mm(lo.X(), hi.Y(), 0)[:2]
        cx, cy = (x0 + x1) / 2000 - ox, (y0 + y1) / 2000 - oy
        out.append(((round(cx, 5), round(cy, 5), round(zmin / 1000 - oz + 0.0025, 5)),
                    (round(abs(x1 - x0) / 2000, 5), round(abs(y1 - y0) / 2000, 5), 0.0025)))
    return sorted(out)


def write_meshes(parts):
    for sub in ("visual", "collision"):
        d = MESHES / sub
        d.mkdir(parents=True, exist_ok=True)
        for f in d.glob("*.stl"):
            f.unlink()
    visuals, collisions, foot_pads = {}, defaultdict(list), {}
    by_link = defaultdict(list)
    for p in parts:
        by_link[p["link"]].append(p)
    for link, ps in sorted(by_link.items()):
        for mat in MATERIALS:
            shapes = [to_link(p["solid"], link) for p in ps if p["material"] == mat and p["volume"] >=
                      (MOTOR_MIN_MM3 if mat == "motor" else VISUAL_MIN_MM3)]
            if shapes:
                name = "%s_%s" % (link, mat)
                write_stl(compound(shapes), MESHES / "visual" / (name + ".stl"),
                          MOTOR_DEFLECTION_MM if mat == "motor" else VISUAL_DEFLECTION_MM)
                visuals.setdefault(link, []).append((name, mat))
        if link.startswith("foot_"):
            foot_pads[link] = pads([p["solid"] for p in ps if p["material"] == "printed"], link)
        k = 0
        for p in ps:
            if p["volume"] < COLLISION_MIN_MM3:
                continue
            if link.startswith("foot_") and p["material"] == "printed":
                continue   # the foot touches the floor through its pads only (box geoms)
            name = "%s_col%02d" % (link, k)
            write_stl(to_link(p["solid"], link), MESHES / "collision" / (name + ".stl"), COLLISION_DEFLECTION_MM, 1.0)
            collisions[link].append(name)
            k += 1
    return visuals, collisions, foot_pads


def fmt(v):
    return " ".join("%.6g" % x for x in v)


def set_header(root, step, what):
    """The file's first comment says where its geometry came from"""
    text = (" Draxi biped. %s from %s (STEP time stamp %s) by cad/generate_geometry.py; masses and inertias\n"
            "       are kept from the earlier model (the STEP has none). Frames: x forward, y left, z up, metres; the\n"
            "       zero pose is the CAD pose. Knee crank and pushrod follow the knee (parallelogram, 1:1). "
            % (what, Path(step).name, step_time(step)))
    first = next((c for c in root if c.tag is ET.Comment), None)
    if first is None:
        first = ET.Comment("")
        root.insert(0, first)
    first.text = text


def step_time(step):
    with open(step, errors="replace") as f:
        head = f.read(4000)
    m = re.search(r"time_stamp \*/ '([^']+)'", head) or re.search(r"'(\d{4}-\d\d-\d\dT[\d:]+Z?)'", head)
    return m.group(1) if m else "unknown"


def update_mjcf(visuals, collisions, foot_pads, step):
    path = CAD / "draxi.xml"
    tree = ET.parse(path, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    set_header(root, step, "MuJoCo model, meshes and joint positions")
    asset = root.find("asset")
    for m in asset.findall("mesh"):
        if (m.get("file") or "").startswith(("visual/", "collision/")):  # keep meshes not from the STEP (the eye screens)
            asset.remove(m)
    for link in sorted(set(visuals) | set(collisions)):
        for name, _ in visuals.get(link, []):
            ET.SubElement(asset, "mesh", name=name, file="visual/%s.stl" % name)
        for name in collisions.get(link, []):
            ET.SubElement(asset, "mesh", name=name, file="collision/%s.stl" % name)
    bodies = {b.get("name"): b for b in root.iter("body")}
    for link in LINK_ORIGINS:
        body = bodies[link]
        for g in [c for c in body if c.tag == "geom" or (c.tag is ET.Comment and "Sole" in (c.text or ""))]:
            body.remove(g)
        at = max([i for i, c in enumerate(body) if c.tag in ("joint", "freejoint", "inertial", "site")] + [-1]) + 1
        new = []
        for name, mat in visuals.get(link, []):
            new.append(ET.Element("geom", {"class": "visual", "mesh": name, "material": mat}))
        for name in collisions.get(link, []):
            new.append(ET.Element("geom", {"class": "collision", "mesh": name}))
        for centre, half in foot_pads.get(link, []):
            new.append(ET.Element("geom", {"class": "collision", "type": "box", "pos": fmt(centre), "size": fmt(half)}))
        for i, g in enumerate(new):
            body.insert(at + i, g)
    # The hips hang from base_link at HIP_Z; raise the body to match in the keyframes
    for s, y in (("L", 0.048), ("R", -0.048)):
        bodies["hip_yaw_" + s].set("pos", fmt((0, y, HIP_Z)))
    base = bodies["base_link"]
    rise = HIP_Z - (-0.062)   # relative to the hip height the keyframes were written for
    base.set("pos", fmt((0, 0, 0.215 - rise)))
    for key in root.iter("key"):
        q = key.get("qpos").split()
        q[2] = "%.6g" % ({"cad_pose": 0.2035, "stand": 0.2235}.get(key.get("name"), float(q[2])) - rise)
        key.set("qpos", " ".join(q))
    ET.indent(tree, "  ")
    tree.write(path, encoding="unicode", xml_declaration=False)


def update_urdf(visuals, collisions, foot_pads, step):
    path = CAD / "draxi.urdf"
    tree = ET.parse(path, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    set_header(root, step, "URDF, meshes and joint positions")
    colours = {"printed": "0.36 0.4 0.46 1", "motor": "0.13 0.13 0.14 1", "steel": "0.72 0.72 0.74 1",
               "electronics": "0.1 0.16 0.12 1", "screen_glass": "0.015 0.015 0.02 1", "visor": "0.9 0.92 0.95 0.08",
               "matte_black": "0.035 0.035 0.04 1"}
    for m in root.findall("material"):
        root.remove(m)
    for i, (mat, rgba) in enumerate(colours.items()):
        el = ET.Element("material", name=mat)
        ET.SubElement(el, "color", rgba=rgba)
        root.insert(i, el)
    for link in root.findall("link"):
        name = link.get("name")
        if name not in LINK_ORIGINS:
            continue
        for c in [c for c in link if c.tag in ("visual", "collision") or c.tag is ET.Comment]:
            link.remove(c)
        def element(tag, geometry, xyz=(0, 0, 0), mat=None):
            el = ET.SubElement(link, tag)
            ET.SubElement(el, "origin", xyz=fmt(xyz), rpy="0 0 0")
            g = ET.SubElement(el, "geometry")
            g.append(geometry)
            if mat:
                ET.SubElement(el, "material", name=mat)
        for mesh, mat in visuals.get(name, []):
            element("visual", ET.Element("mesh", filename="meshes/visual/%s.stl" % mesh), mat=mat)
        for mesh in collisions.get(name, []):
            element("collision", ET.Element("mesh", filename="meshes/collision/%s.stl" % mesh))
        for centre, half in foot_pads.get(name, []):
            element("collision", ET.Element("box", size=fmt([2 * h for h in half])), centre)
    for j in root.findall("joint"):
        if j.get("name") in ("hip_yaw_L", "hip_yaw_R"):
            y = 0.048 if j.get("name").endswith("L") else -0.048
            j.find("origin").set("xyz", fmt((0, y, HIP_Z)))
    ET.indent(tree, "  ")
    tree.write(path, encoding="unicode", xml_declaration=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("--list", action="store_true", help="list the parts and their links, write nothing")
    args = ap.parse_args()
    parts = read(args.step)
    if args.list:
        for p in sorted(parts, key=lambda p: (p["link"], p["material"], -p["volume"])):
            if p["volume"] >= VISUAL_MIN_MM3:
                print("%-12s %-8s %9.0f mm3  centre (%6.1f %6.1f %6.1f)  %s" % (
                    p["link"], p["material"], p["volume"], *p["centre"], "/".join(base(n) for n in p["path"])[:70]))
        return
    visuals, collisions, foot_pads = write_meshes(parts)
    update_mjcf(visuals, collisions, foot_pads, args.step)
    update_urdf(visuals, collisions, foot_pads, args.step)
    n = sum(len(v) for v in visuals.values()), sum(len(v) for v in collisions.values())
    print("Wrote %d visual and %d collision meshes; updated draxi.xml and draxi.urdf" % n)
    for link, ps in sorted(foot_pads.items()):
        print("%s pads (foot frame, m): %s" % (link, "; ".join("centre %s half %s" % (fmt(c), fmt(h)) for c, h in ps)))


if __name__ == "__main__":
    main()
