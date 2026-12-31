"""Sanity check: compare tactile pad positions (zero joint pose) between URDFs.

- new right hand vs Tashan right-hand reference
  (tools/data/tashan_right_ts_reference.urdf) -> finger pads should match
- new left hand vs new right hand mirrored across the palm (Y -> -Y) -> should match
- palm tactile links: 25 per hand must exist on the left URDF, right URDF and
  the Tashan reference; mesh files must exist; mesh file names must match the
  palm link names (xd3 / xd4 / xd5)

Palm joint origins almost coincide; pad placement is baked into the STL. This
script therefore checks palm presence, mesh files and mesh names. Missing palm
links or mismatched meshes fail the check and do not print OK.

Usage: python tools/check_pad_poses.py
"""
import math, os, re, sys
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_xhand1pro_ts import rpy_to_matrix

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PALM_EXPECT = (("xd3", 10, "palm_ts_xd3_"), ("xd4", 10, "palm_ts_xd4_"), ("xd5", 5, "ltspalm_ts_xd5_"))
PALM_MESH_RE = re.compile(r"(xd[345])_(\d+)_link$")


def mul(a, b):
    R = [[sum(a[0][i][k] * b[0][k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    p = [sum(a[0][i][k] * b[1][k] for k in range(3)) + a[1][i] for i in range(3)]
    return R, p


def pad_positions(path):
    root = ET.parse(path).getroot()
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    cache = {}

    def T(link):
        if link in cache:
            return cache[link]
        j = joints.get(link)
        if j is None:
            t = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0])
        else:
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            t = mul(T(j.find("parent").get("link")), (rpy_to_matrix(*rpy), xyz))
        cache[link] = t
        return t

    return {l.get("name"): T(l.get("name"))[1] for l in root.findall("link") if "_pad" in l.get("name")}


def compare(a, b, mirror=False):
    worst = (0, None)
    for k in a:
        q = b[k]
        q = [q[0], -q[1], q[2]] if mirror else q
        d = math.dist(a[k], q)
        if d > worst[0]:
            worst = (d, k)
    return worst


def _mesh_files(link):
    files = []
    for tag in ("visual", "collision"):
        mesh = link.find(f"./{tag}/geometry/mesh")
        if mesh is None or not mesh.get("filename"):
            files.append((tag, None))
        else:
            files.append((tag, mesh.get("filename")))
    return files


def expected_palm_mesh(link_name):
    match = PALM_MESH_RE.search(link_name)
    if not match:
        return None
    return f"ts_{match.group(1)}_{match.group(2)}.stl"


def palm_link_names(side):
    names = []
    for _key, count, token in PALM_EXPECT:
        names.extend(f"{side}_hand_{token}{i}_link" for i in range(count))
    return names


def check_palm(side, urdf_path, require_mesh_files=True):
    """Return a list of error strings. Empty list means the palm check passed."""
    errors = []
    root = ET.parse(urdf_path).getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    urdf_dir = os.path.dirname(urdf_path)
    found = []
    for key, count, token in PALM_EXPECT:
        names = [f"{side}_hand_{token}{i}_link" for i in range(count)]
        present = [n for n in names if n in links]
        extra = [n for n in links if token in n and n not in names]
        if len(present) != count:
            missing = [n for n in names if n not in links]
            errors.append(f"{side} {key}: expected {count} links, found {len(present)}; missing {missing}")
        if extra:
            errors.append(f"{side} {key}: unexpected palm links {extra}")
        for name in names:
            link = links.get(name)
            if link is None:
                continue
            found.append(name)
            if name not in joints:
                errors.append(f"{side}: joint missing for {name}")
            expect_mesh = expected_palm_mesh(name)
            for tag, filename in _mesh_files(link):
                if not filename:
                    errors.append(f"{side}: {name} has no {tag} mesh")
                    continue
                base = os.path.basename(filename)
                if expect_mesh and base != expect_mesh:
                    errors.append(
                        f"{side}: {name} {tag} mesh name {base} does not match link ({expect_mesh})"
                    )
                if require_mesh_files:
                    mesh_path = os.path.normpath(os.path.join(urdf_dir, filename))
                    if not os.path.isfile(mesh_path):
                        errors.append(f"{side}: {name} {tag} mesh not found: {filename}")
    if len(found) != 25 and not errors:
        errors.append(f"{side}: expected 25 palm links, found {len(found)}")
    print(f"{side} palm links: {len(found)} / 25")
    return errors


def palm_origins(path, side):
    root = ET.parse(path).getroot()
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    out = {}
    for name in palm_link_names(side):
        joint = joints.get(name)
        if joint is None:
            continue
        origin = joint.find("origin")
        xyz = tuple(float(v) for v in origin.get("xyz", "0 0 0").split())
        out[name] = xyz
    return out


old_path = os.path.join(REPO, "tools/data/tashan_right_ts_reference.urdf")
right_urdf = os.path.join(REPO, "model/xhand1pro/xhand1pro_right_ts.urdf")
left_urdf = os.path.join(REPO, "model/xhand1pro/xhand1pro_left_ts.urdf")

old = pad_positions(old_path)
right = pad_positions(right_urdf)
left = pad_positions(left_urdf)
assert set(old) == set(right) == set(left), "pad name sets differ"
d, k = compare(right, old)
print(f"right (V1.1) vs Tashan original: max diff {d*1000:.3f} mm ({k})")
d, k = compare(left, right, mirror=True)
print(f"left vs mirrored right:          max diff {d*1000:.3f} mm ({k})")
# The left hand carries the same (unmirrored) sensor parts, so pads that sit slightly
# off the finger centre line are not exact mirror images; < 1 mm is expected.
assert d < 1e-3, "left-hand pads deviate more than 1 mm from the mirrored right hand"

palm_errors = []
# The reference URDF uses package:// mesh paths and is not shipped with STL files,
# so only palm link / joint / mesh-name consistency is required there.
palm_errors.extend(check_palm("right", old_path, require_mesh_files=False))
palm_errors.extend(check_palm("left", left_urdf, require_mesh_files=True))
palm_errors.extend(check_palm("right", right_urdf, require_mesh_files=True))

ref_palm = palm_origins(old_path, "right")
right_palm = palm_origins(right_urdf, "right")
if set(ref_palm) == set(right_palm) == set(palm_link_names("right")):
    worst = (0.0, None)
    for name, xyz in right_palm.items():
        dist = math.dist(xyz, ref_palm[name])
        if dist > worst[0]:
            worst = (dist, name)
    print(f"right palm vs Tashan reference: max origin diff {worst[0]*1000:.3f} mm ({worst[1]})")
    if worst[0] > 1e-6:
        palm_errors.append(f"right palm origins differ from reference by {worst[0]*1000:.3f} mm ({worst[1]})")
else:
    palm_errors.append("right palm origin sets differ between the model URDF and the Tashan reference")

if palm_errors:
    print("PALM CHECK FAILED")
    for err in palm_errors:
        print(" ", err)
    sys.exit(1)
print("palm check: 25 links per hand, mesh files present, mesh names match xd3/xd4/xd5")
print("OK")
