# SPDX-License-Identifier: BSD-3-Clause

"""Shared helpers for the palm demo copies. Sensor names stay unchanged."""

from __future__ import annotations

import os
import struct
from pathlib import Path

FINGERS = ("thumb", "index", "mid", "ring", "pinky", "palm")
PKG_DIR = Path(__file__).resolve().parent
MESH_DIR = PKG_DIR / "model" / "xhand1pro" / "meshes" / "tactile"


def finger_modules(finger: str, hand: str):
    if finger == "palm":
        m0, m1, m2 = "xd3", "xd4", "xd5"
        return (
            (m0, f"{hand}_hand_palm_ts_{m0}_[0-9]_link"),
            (m1, f"{hand}_hand_palm_ts_{m1}_[0-9]_link"),
            (m2, f"{hand}_hand_ltspalm_ts_{m2}_[0-4]_link"),
        )
    mid_name = "tsmb" if finger == "thumb" else "tsm2"
    return (
        ("tsf", f"{finger}_tsf_pad0[1-6]"),
        ("tsm1", f"{finger}_tsm1_pad[0-9]"),
        ("tsm2", f"{finger}_{mid_name}_pad[0-9]"),
    )


def sensor_name(hand: str, finger: str, module: str) -> str:
    return f"{hand}_{finger}_{module}"


def pad_link_name(hand: str, pad: str) -> str:
    if pad.startswith("xd5_"):
        return f"{hand}_hand_ltspalm_ts_{pad}_link"
    return f"{hand}_hand_palm_ts_{pad}_link"


def pad_mesh_path(hand: str, pad: str) -> Path:
    family, idx = pad.split("_")
    if hand == "right":
        return MESH_DIR / "right" / f"ts_{family}_{idx}.stl"
    return MESH_DIR / f"ts_{family}_{idx}.stl"


def load_stl_unique(path: Path, scale: float = 0.001):
    import numpy as np

    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    verts = np.empty((n * 3, 3), dtype=np.float64)
    off = 84
    for i in range(n):
        vals = struct.unpack_from("<12fH", data, off)
        for v in range(3):
            verts[i * 3 + v] = vals[3 + v * 3 : 6 + v * 3]
        off += 50
    return np.unique(np.round(verts * scale, decimals=8), axis=0)


def quat_apply_wxyz(quat, points):
    """Rotate points by quaternion(s) in wxyz. quat: (N,4) or (4,), points: (N,3)."""
    import torch

    if quat.ndim == 1:
        quat = quat.unsqueeze(0).expand(points.shape[0], 4)
    q_xyz = quat[:, 1:]
    t = 2.0 * torch.cross(q_xyz, points, dim=-1)
    return points + quat[:, :1] * t + torch.cross(q_xyz, t, dim=-1)


def pad_world_points(robot, hand: str, pad: str):
    import torch

    name = pad_link_name(hand, pad)
    idx = robot.body_names.index(name)
    pos = robot.data.body_pos_w[0, idx]
    quat = robot.data.body_quat_w[0, idx]
    local = load_stl_unique(pad_mesh_path(hand, pad), scale=0.001)
    pts = torch.tensor(local, dtype=pos.dtype, device=pos.device)
    q = quat.unsqueeze(0).expand(pts.shape[0], 4)
    world = quat_apply_wxyz(q, pts) + pos
    return world.detach().cpu().numpy()


def palm_pad_ids():
    pads = [f"xd3_{i}" for i in range(10)]
    pads += [f"xd4_{i}" for i in range(10)]
    pads += [f"xd5_{i}" for i in range(5)]
    return pads


def measure_palm_contacts(robot, hand: str) -> dict:
    """Measure actual palm-pad mesh positions from current link poses."""
    import numpy as np

    per_pad = {}
    all_pts = []
    xd34_pts = []
    for pad in palm_pad_ids():
        pts = pad_world_points(robot, hand, pad)
        per_pad[pad] = {
            "center": pts.mean(axis=0).tolist(),
            "z_max": float(pts[:, 2].max()),
            "z_min": float(pts[:, 2].min()),
        }
        all_pts.append(pts)
        if pad.startswith("xd3_") or pad.startswith("xd4_"):
            xd34_pts.append(pts)
    stacked = np.concatenate(all_pts, axis=0)
    xd34 = np.concatenate(xd34_pts, axis=0)
    xd3_pts = np.concatenate([pad_world_points(robot, hand, f"xd3_{i}") for i in range(10)], axis=0)
    xd5_pts = np.concatenate([pad_world_points(robot, hand, f"xd5_{i}") for i in range(5)], axis=0)
    palm_name = f"{hand}_hand_palm_link"
    palm_idx = robot.body_names.index(palm_name)
    palm_pos = robot.data.body_pos_w[0, palm_idx].detach().cpu().numpy().tolist()
    palm_quat = robot.data.body_quat_w[0, palm_idx].detach().cpu().numpy().tolist()
    return {
        "palm_link": palm_name,
        "palm_link_pos": palm_pos,
        "palm_link_quat": palm_quat,
        "pad_center": xd34.mean(axis=0).tolist(),
        "xd3_center": xd3_pts.mean(axis=0).tolist(),
        "xd5_center": xd5_pts.mean(axis=0).tolist(),
        "pad_xy_min": xd34[:, :2].min(axis=0).tolist(),
        "pad_xy_max": xd34[:, :2].max(axis=0).tolist(),
        "pad_z_max": float(stacked[:, 2].max()),
        "xd34_z_max": float(xd34[:, 2].max()),
        "xd3_z_max": float(xd3_pts[:, 2].max()),
        "per_pad": per_pad,
    }


def place_above_palm(measure: dict, thickness: float, gap: float, xy=None) -> tuple[float, float, float]:
    if xy is None:
        cx, cy = measure["pad_center"][0], measure["pad_center"][1]
    else:
        cx, cy = xy
    z = measure["pad_z_max"] + 0.5 * thickness + gap
    return float(cx), float(cy), float(z)


def force_channels(features, module: str):
    import numpy as np

    arr = np.asarray(features, dtype=np.float64).reshape(-1)
    if module == "tsf":
        return arr[1:5] if arr.size >= 5 else arr
    if module == "xd5":
        return arr[:5]
    return arr[:10]


def max_abs_force(features, module: str) -> float:
    import numpy as np

    ch = force_channels(features, module)
    if ch.size == 0:
        return 0.0
    return float(np.max(np.abs(ch)))


def write_root_pose(obj, pos_xyz, env_origins) -> None:
    import torch

    root_state = obj.data.default_root_state.clone()
    root_state[:, 0] = pos_xyz[0]
    root_state[:, 1] = pos_xyz[1]
    root_state[:, 2] = pos_xyz[2]
    root_state[:, 3:7] = torch.tensor([1.0, 0.0, 0.0, 0.0], device=root_state.device)
    root_state[:, :3] += env_origins
    obj.write_root_pose_to_sim(root_state[:, :7])
    obj.write_root_velocity_to_sim(torch.zeros_like(root_state[:, 7:]))


def camera_for_hands(hands: tuple[str, ...]):
    if len(hands) == 2:
        return (0.46, 0.40, 0.58), (0.07, 0.00, 0.32)
    return (0.30, 0.24, 0.50), (0.07, 0.00, 0.32)


def pkg_dir() -> str:
    return os.path.dirname(os.path.abspath(__file__))
