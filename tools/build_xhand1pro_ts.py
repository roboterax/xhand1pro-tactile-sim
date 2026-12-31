"""Build XHAND1 Pro left/right URDFs with Tashan tactile pads.

Takes the official XHAND1 Pro URDF package (``xhand1_pro/xhand_left`` and
``xhand1_pro/xhand_right``) and the Tashan tactile layout from
``tools/data/tashan_right_ts_reference.urdf`` (finger pads and palm pads),
and writes a self-contained model folder:

    <out>/xhand1pro_left_ts.urdf
    <out>/xhand1pro_right_ts.urdf
    <out>/meshes/left/*.STL      (official left-hand meshes that are used)
    <out>/meshes/right/*.STL     (official right-hand meshes that are used)
    <out>/meshes/tactile/*.STL   (Tashan pad meshes; left palm meshes)
    <out>/meshes/tactile/right/*.STL  (right palm meshes)

What it does, per hand:

1. Removes the official finger-pad cover and sensor links that occupy the
   surface where the Tashan pads are mounted (``*_mcp1_cos``, ``*_pip_cos``,
   ``*_top_cos``, ``*_{mcp1,pip,dip}_sensor`` and ``thumb_top``), exactly as
   Tashan did for their original right-hand model. Also removes the three
   decorative links already absent from the current palm URDF:
   ``*_ltspalm_cos_link``, ``*_plam_cos_0_link``, ``*_plam_cos_1_link``.
2. Copies every Tashan finger pad link and its fixed joint, re-parented onto
   the matching ``<side>_hand_*`` finger link.
3. Left thumb only: the official left thumb frames are the right thumb frames
   mirrored across the local XZ plane. The same (unmirrored) sensor is placed
   on it by rotating each pad pose 180 deg about the link Z axis, which keeps
   the pad normal (+Z) and points the sensor along the mirrored finger (-Y).
   The other four fingers have identical frames on both hands, so their pads
   are copied unchanged.
4. Copies the 25 palm links and joints from the Tashan reference. Palm mesh
   file names follow the link names (``ts_xd3`` / ``ts_xd4`` / ``ts_xd5``).
   Left palm meshes stay in ``meshes/tactile/``; right palm meshes are written
   to ``meshes/tactile/right/`` because the two hands use mirrored STL files
   with the same aligned names.

Pad link names are kept identical on both hands (``index_tsf_pad01`` ...),
because the TSsensor library selects sensors by these names. Each hand is
spawned under its own prim, so the names do not clash.

Usage:
    python tools/build_xhand1pro_ts.py --official <path>/xhand1_pro --out model/xhand1pro
"""

import argparse
import copy
import math
import os
import re
import shutil
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
DEFAULT_TASHAN = os.path.join(HERE, "data", "tashan_right_ts_reference.urdf")
DEFAULT_PAD_MESHES = os.path.join(REPO, "model", "xhand1pro", "meshes", "tactile")

FINGERS = ("thumb", "index", "mid", "ring", "pinky")
# Official links replaced by the Tashan pads (suffix after "<side>_hand_<finger>_").
REMOVED_SUFFIXES = ("mcp1_cos_link", "pip_cos_link", "top_cos_link",
                    "mcp1_sensor_link", "pip_sensor_link", "dip_sensor_link")
PALM_MESH_RE = re.compile(r"(xd[345])_(\d+)_link$")


def removed_links(side):
    names = {f"{side}_hand_{f}_{s}" for f in FINGERS for s in REMOVED_SUFFIXES}
    names.add(f"{side}_hand_thumb_top_link")
    names.update(
        {
            f"{side}_hand_ltspalm_cos_link",
            f"{side}_hand_plam_cos_0_link",
            f"{side}_hand_plam_cos_1_link",
        }
    )
    return names


def is_palm_link(name):
    return ("palm_ts_xd3_" in name) or ("palm_ts_xd4_" in name) or ("ltspalm_ts_xd5_" in name)


def palm_mesh_basename(link_name):
    match = PALM_MESH_RE.search(link_name)
    if not match:
        raise SystemExit(f"cannot derive palm mesh name from {link_name}")
    return f"ts_{match.group(1)}_{match.group(2)}.stl"


def palm_mesh_relpath(side, basename):
    if side == "right":
        return f"meshes/tactile/right/{basename}"
    return f"meshes/tactile/{basename}"


def palm_mesh_srcdir(pad_mesh_dir, side):
    if side == "right":
        return os.path.join(pad_mesh_dir, "right")
    return pad_mesh_dir


# ---------------------------------------------------------------- rotations
def rpy_to_matrix(r, p, y):
    """URDF rpy (fixed axes X, Y, Z) -> 3x3 rotation matrix R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def matrix_to_rpy(m):
    sp = -m[2][0]
    if abs(sp) < 1.0 - 1e-9:
        p = math.asin(sp)
        r = math.atan2(m[2][1], m[2][2])
        y = math.atan2(m[1][0], m[0][0])
    else:  # gimbal lock
        p = math.copysign(math.pi / 2, sp)
        r = 0.0
        y = math.atan2(-m[0][1], m[1][1])
    return r, p, y


def rotate_pose_z180(xyz, rpy):
    """Pre-multiply a pose by Rz(pi): p' = Rz(pi) p, R' = Rz(pi) R."""
    x, y, z = xyz
    m = rpy_to_matrix(*rpy)
    m2 = [[-v for v in m[0]], [-v for v in m[1]], list(m[2])]
    return (-x, -y, z), matrix_to_rpy(m2)


def fmt(vals):
    return " ".join(f"{v:.6g}" if abs(v) > 1e-12 else "0" for v in vals)


# ---------------------------------------------------------------- building
def _copy(src, dst):
    """Copy a file, skipping it when source and destination are the same file."""
    if os.path.exists(dst) and os.path.samefile(src, dst):
        return
    shutil.copy2(src, dst)


def indent(elem, level=0):
    pad = "\n" + "  " * level
    if len(elem):
        if not (elem.text and elem.text.strip()):
            elem.text = pad + "  "
        for child in elem:
            indent(child, level + 1)
        if not (child.tail and child.tail.strip()):
            child.tail = pad
    if level and not (elem.tail and elem.tail.strip()):
        elem.tail = pad


def build_hand(side, official_dir, tashan_root, out_dir, pad_mesh_dir):
    src = os.path.join(official_dir, f"xhand_{side}", "urdf", f"xhand_{side}.urdf")
    mesh_src = os.path.join(official_dir, f"xhand_{side}", "meshes")
    robot = ET.parse(src).getroot()
    robot.set("name", f"xhand1pro_{side}_ts")

    # 1. drop the cover/sensor links (and anything hanging below them)
    drop = removed_links(side)
    changed = True
    while changed:
        changed = False
        for j in list(robot.findall("joint")):
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            if child in drop or parent in drop:
                drop.add(child)
                robot.remove(j)
                changed = True
    for link in list(robot.findall("link")):
        if link.get("name") in drop:
            robot.remove(link)

    # rewrite official mesh paths to the local copy
    used_meshes = set()
    for mesh in robot.iter("mesh"):
        name = os.path.basename(mesh.get("filename"))
        used_meshes.add(name)
        mesh.set("filename", f"meshes/{side}/{name}")

    # 2. copy Tashan finger pads
    pad_links = {l.get("name"): l for l in tashan_root.findall("link") if "_pad" in l.get("name")}
    kept_links = {l.get("name") for l in robot.findall("link")}
    used_pad_meshes = set()
    n_pads = 0
    for j in tashan_root.findall("joint"):
        child = j.find("child").get("link")
        if child not in pad_links:
            continue
        parent = j.find("parent").get("link").replace("right_hand_", f"{side}_hand_")
        if parent not in kept_links:
            raise SystemExit(f"pad {child}: parent link {parent} not found in official {side} URDF")
        nj = copy.deepcopy(j)
        nj.find("parent").set("link", parent)
        if side == "left" and parent.startswith("left_hand_thumb_"):
            o = nj.find("origin")
            xyz = [float(v) for v in o.get("xyz").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            xyz, rpy = rotate_pose_z180(xyz, rpy)
            o.set("xyz", fmt(xyz))
            o.set("rpy", fmt(rpy))
        nl = copy.deepcopy(pad_links[child])
        for mesh in nl.iter("mesh"):
            name = os.path.basename(mesh.get("filename"))
            used_pad_meshes.add(name)
            mesh.set("filename", f"meshes/tactile/{name}")
        robot.append(nl)
        robot.append(nj)
        n_pads += 1

    # 4. copy the 25 palm links from the Tashan reference
    palm_links = {l.get("name"): l for l in tashan_root.findall("link") if is_palm_link(l.get("name", ""))}
    if len(palm_links) != 25:
        raise SystemExit(
            f"Tashan reference has {len(palm_links)} palm links; expected 25. "
            "Update tools/data/tashan_right_ts_reference.urdf so it includes the palm layout."
        )
    kept_after_fingers = {l.get("name") for l in robot.findall("link")}
    used_palm_meshes = set()
    n_palm = 0
    palm_src_dir = palm_mesh_srcdir(pad_mesh_dir, side)
    for j in tashan_root.findall("joint"):
        child = j.find("child").get("link")
        if child not in palm_links:
            continue
        parent = j.find("parent").get("link").replace("right_hand_", f"{side}_hand_")
        if parent not in kept_after_fingers:
            raise SystemExit(f"palm {child}: parent link {parent} not found in official {side} URDF")
        new_child = child.replace("right_hand_", f"{side}_hand_")
        nj = copy.deepcopy(j)
        nj.set("name", j.get("name").replace("right_hand_", f"{side}_hand_"))
        nj.find("parent").set("link", parent)
        nj.find("child").set("link", new_child)
        nl = copy.deepcopy(palm_links[child])
        nl.set("name", new_child)
        mesh_name = palm_mesh_basename(new_child)
        src_mesh = os.path.join(palm_src_dir, mesh_name)
        if not os.path.isfile(src_mesh):
            raise SystemExit(f"{side} palm mesh missing: {src_mesh}")
        used_palm_meshes.add(mesh_name)
        for mesh in nl.iter("mesh"):
            mesh.set("filename", palm_mesh_relpath(side, mesh_name))
            if mesh.get("scale") is None:
                mesh.set("scale", "0.001 0.001 0.001")
        robot.append(nl)
        robot.append(nj)
        n_palm += 1
    if n_palm != 25:
        raise SystemExit(f"{side}: copied {n_palm} palm joints; expected 25")

    # 5. write URDF and copy meshes
    os.makedirs(os.path.join(out_dir, "meshes", side), exist_ok=True)
    os.makedirs(os.path.join(out_dir, "meshes", "tactile"), exist_ok=True)
    os.makedirs(os.path.join(out_dir, "meshes", "tactile", "right"), exist_ok=True)
    for name in sorted(used_meshes):
        _copy(os.path.join(mesh_src, name), os.path.join(out_dir, "meshes", side, name))
    for name in sorted(used_pad_meshes):
        _copy(os.path.join(pad_mesh_dir, name), os.path.join(out_dir, "meshes", "tactile", name))
    palm_dst_dir = palm_mesh_srcdir(os.path.join(out_dir, "meshes", "tactile"), side)
    os.makedirs(palm_dst_dir, exist_ok=True)
    for name in sorted(used_palm_meshes):
        _copy(os.path.join(palm_src_dir, name), os.path.join(palm_dst_dir, name))

    indent(robot)
    out_urdf = os.path.join(out_dir, f"xhand1pro_{side}_ts.urdf")
    header = (
        '<?xml version="1.0" encoding="utf-8"?>\n'
        f"<!-- XHAND1 Pro {side} hand (official URDF V1.1) with Tashan tactile pads.\n"
        "     Generated by tools/build_xhand1pro_ts.py - do not edit by hand. -->\n"
    )
    with open(out_urdf, "w", encoding="utf-8") as f:
        f.write(header + ET.tostring(robot, encoding="unicode") + "\n")
    movable = sum(1 for j in robot.findall("joint") if j.get("type") != "fixed")
    print(f"{side}: {out_urdf}  links={len(robot.findall('link'))} movable_joints={movable} "
          f"pads={n_pads} palm={n_palm} removed={len(drop)} meshes={len(used_meshes)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--official", required=True, help="path to the official 'xhand1_pro' folder")
    ap.add_argument("--tashan", default=DEFAULT_TASHAN, help="Tashan tactile URDF (finger and palm layout)")
    ap.add_argument("--pad-meshes", default=DEFAULT_PAD_MESHES, help="folder with ts_*.STL pad meshes")
    ap.add_argument("--out", default=os.path.join(REPO, "model", "xhand1pro"), help="output folder")
    args = ap.parse_args()

    tashan_root = ET.parse(args.tashan).getroot()
    palm_count = sum(1 for l in tashan_root.findall("link") if is_palm_link(l.get("name", "")))
    if palm_count != 25:
        raise SystemExit(
            f"{args.tashan} has {palm_count} palm links; expected 25. "
            "The reference URDF must include the palm layout."
        )
    for side in ("left", "right"):
        build_hand(side, args.official, tashan_root, args.out, args.pad_meshes)


if __name__ == "__main__":
    main()
