"""Sanity check: compare tactile pad positions (zero joint pose) between URDFs.

- new right hand vs Tashan's original right-hand model
  (tools/data/tashan_right_ts_reference.urdf) -> should match
- new left hand vs new right hand mirrored across the palm (Y -> -Y) -> should match

Usage: python tools/check_pad_poses.py
"""
import math, os, sys
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_xhand1pro_ts import rpy_to_matrix

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def mul(a, b):
    R = [[sum(a[0][i][k] * b[0][k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    p = [sum(a[0][i][k] * b[1][k] for k in range(3)) + a[1][i] for i in range(3)]
    return R, p

def pad_positions(path):
    root = ET.parse(path).getroot()
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    cache = {}
    def T(link):
        if link in cache: return cache[link]
        j = joints.get(link)
        if j is None: t = ([[1,0,0],[0,1,0],[0,0,1]], [0,0,0])
        else:
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
            rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
            t = mul(T(j.find("parent").get("link")), (rpy_to_matrix(*rpy), xyz))
        cache[link] = t; return t
    return {l.get("name"): T(l.get("name"))[1] for l in root.findall("link") if "_pad" in l.get("name")}

def compare(a, b, mirror=False):
    worst = (0, None)
    for k in a:
        q = b[k]; q = [q[0], -q[1], q[2]] if mirror else q
        d = math.dist(a[k], q)
        if d > worst[0]: worst = (d, k)
    return worst

old = pad_positions(os.path.join(REPO, "tools/data/tashan_right_ts_reference.urdf"))
right = pad_positions(os.path.join(REPO, "model/xhand1pro/xhand1pro_right_ts.urdf"))
left = pad_positions(os.path.join(REPO, "model/xhand1pro/xhand1pro_left_ts.urdf"))
assert set(old) == set(right) == set(left), "pad name sets differ"
d, k = compare(right, old); print(f"right (V1.1) vs Tashan original: max diff {d*1000:.3f} mm ({k})")
d, k = compare(left, right, mirror=True); print(f"left vs mirrored right:          max diff {d*1000:.3f} mm ({k})")
# The left hand carries the same (unmirrored) sensor parts, so pads that sit slightly
# off the finger centre line are not exact mirror images; < 1 mm is expected.
assert d < 1e-3, "left-hand pads deviate more than 1 mm from the mirrored right hand"
print("OK")
