# SPDX-License-Identifier: BSD-3-Clause

"""Two-stage palm demo for XHAND1 Pro.

This is the current demo. Stage 1 drops a thin plate onto the fingertips, then the fingers close.
Stage 2 opens the fingers, places a palm-sized plate onto the palm, then closes the fingers again.
Palm modules xd3 / xd4 / xd5 stay named as in the original demo. Contact debug markers are off
by default; pass --debug_vis to show them. The original fingertip-plate demo remains
tactile_demo_xhand1pro.py.

Examples:
    python tactile_demo_palm_a.py
    python tactile_demo_palm_a.py --hand left
    python tactile_demo_palm_a.py --hand right --print_every 50
    python tactile_demo_palm_a.py --debug_vis
"""

import argparse
import math

from isaaclab.app import AppLauncher

FINGERS = ("thumb", "index", "mid", "ring", "pinky", "palm")

SETTLE_TIME = 1.0
MOVE_TIME = 4.0
STAGE1_TIME = SETTLE_TIME + MOVE_TIME
OPEN_TIME = 0.4
STAGE2_SETTLE = 1.0
STAGE2_MOVE = 4.0
CYCLE_TIME = STAGE1_TIME + OPEN_TIME + STAGE2_SETTLE + STAGE2_MOVE

# Stage 1 keeps the original fingertip plate. Stage 2 uses a palm-sized plate so it can
# lie on the palm pads without being propped up by the open fingers.
PLATE_SIZE = (0.09, 0.142, 0.001)
PLATE_MASS = 0.01
# Stay on the xd3 cluster, with enough width to reach xd5 and clear the open thumb.
PALM_PLATE_SIZE = (0.062, 0.084, 0.004)
PALM_PLATE_MASS = 0.030
FINGERTIP_POS_X = 0.21
FINGERTIP_POS_Z = 0.35
PALM_GAP = 0.001
STAGE2_CLOSE_SCALE = 0.38
PARK_Z = 0.04

parser = argparse.ArgumentParser(description="XHAND1 Pro palm demo A (fingertip then palm).")
parser.add_argument("--num_envs", type=int, default=1, help="Number of environments to spawn.")
parser.add_argument("--hand", choices=("left", "right", "both"), default="both", help="Which hand(s) to spawn.")
parser.add_argument("--fingers", nargs="+", choices=FINGERS, default=list(FINGERS), help="Fingers / palm to print.")
parser.add_argument("--print_every", type=int, default=100, help="Print tactile features every N steps.")
parser.add_argument("--debug_vis", action="store_true", help="Enable contact-sensor debug markers.")
parser.add_argument("--no_debug_vis", action="store_true", help="Disable contact-sensor debug markers. This is the default.")
parser.add_argument("--max_cycles", type=int, default=0, help="Stop after N cycles. 0 means run until closed.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.print_every <= 0:
    parser.error("--print_every must be a positive integer")

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import numpy as np
import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass

from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG  # isort:skip
from palm_demo_common import (  # isort:skip
    camera_for_hands,
    finger_modules,
    max_abs_force,
    measure_palm_contacts,
    place_above_palm,
    sensor_name,
    write_root_pose,
)

HANDS = ("left", "right") if args_cli.hand == "both" else (args_cli.hand,)
HAND_PRIM = {"left": "LeftHand", "right": "RightHand"}
HAND_Y = {"left": 0.15, "right": -0.15} if args_cli.hand == "both" else {args_cli.hand: 0.0}


@configclass
class XHand1ProSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/defaultGroundPlane", spawn=sim_utils.GroundPlaneCfg())
    dome_light = AssetBaseCfg(
        prim_path="/World/Light", spawn=sim_utils.DomeLightCfg(intensity=3000.0, color=(0.75, 0.75, 0.75))
    )


def plate_cfg(prim: str, y: float, size, mass: float, color, pos) -> RigidObjectCfg:
    return RigidObjectCfg(
        prim_path=f"{{ENV_REGEX_NS}}/{prim}",
        spawn=sim_utils.CuboidCfg(
            size=size,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(max_depenetration_velocity=1.0),
            mass_props=sim_utils.MassPropertiesCfg(mass=mass),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=1.5, dynamic_friction=1.2, restitution=0.0
            ),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color, metallic=0.2),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=pos),
    )


def build_scene_cfg() -> XHand1ProSceneCfg:
    cfg = XHand1ProSceneCfg(num_envs=args_cli.num_envs, env_spacing=1.0)
    hand_cfgs = {"left": XHAND1PRO_LEFT_CFG, "right": XHAND1PRO_RIGHT_CFG}
    for hand in HANDS:
        prim = HAND_PRIM[hand]
        y = HAND_Y[hand]
        hand_cfg = hand_cfgs[hand].replace(prim_path=f"{{ENV_REGEX_NS}}/{prim}")
        hand_cfg.init_state = hand_cfg.init_state.replace(pos=(0.0, y, 0.3))
        setattr(cfg, f"{hand}_hand", hand_cfg)
        setattr(
            cfg,
            f"{hand}_plate",
            plate_cfg(
                f"{prim}Plate",
                y,
                PLATE_SIZE,
                PLATE_MASS,
                (1.0, 1.0, 1.0),
                (FINGERTIP_POS_X, y, FINGERTIP_POS_Z),
            ),
        )
        setattr(
            cfg,
            f"{hand}_palm_plate",
            plate_cfg(
                f"{prim}PalmPlate",
                y,
                PALM_PLATE_SIZE,
                PALM_PLATE_MASS,
                (0.85, 0.90, 1.0),
                (1.50, y, PARK_Z),
            ),
        )
        for finger in FINGERS:
            for module, pattern in finger_modules(finger, hand):
                setattr(
                    cfg,
                    sensor_name(hand, finger, module),
                    ContactSensorCfg(
                        prim_path=f"{{ENV_REGEX_NS}}/{prim}/{pattern}",
                        update_period=0.0,
                        track_pose=True,
                        history_length=6,
                        debug_vis=bool(args_cli.debug_vis) and not args_cli.no_debug_vis,
                    ),
                )
    return cfg


def finger_blend(t_local: float, move_time: float) -> float:
    if t_local < SETTLE_TIME:
        return 0.0
    return 0.5 * (1.0 - math.cos(2.0 * math.pi * (t_local - SETTLE_TIME) / move_time))


def apply_fingers(scene: InteractiveScene, blend: float, close_scale: float = 0.6) -> None:
    for hand in HANDS:
        robot = scene[f"{hand}_hand"]
        default = robot.data.default_joint_pos
        lower = robot.data.soft_joint_pos_limits[..., 0]
        upper = robot.data.soft_joint_pos_limits[..., 1]
        closed = lower + close_scale * (upper - lower)
        target = torch.clamp(default + blend * (closed - default), min=lower, max=upper)
        robot.set_joint_position_target(target)


def active_plate(scene: InteractiveScene, hand: str, phase: str):
    if phase == "stage2_palm":
        return scene[f"{hand}_palm_plate"]
    return scene[f"{hand}_plate"]


def palm_summary(scene: InteractiveScene, hand: str, plate) -> dict:
    from ts_sensor_lib import TSsensor

    out = {}
    for module, _ in finger_modules("palm", hand):
        name = sensor_name(hand, "palm", module)
        features = TSsensor(scene[name], cube_ref=None)
        out[module] = {
            "max": max_abs_force(features, module),
            "values": np.asarray(features, dtype=np.float64).reshape(-1).tolist(),
        }
    plate_pos = plate.data.root_pos_w[0].detach().cpu().numpy().tolist()
    out["plate_pos"] = plate_pos
    return out


def print_features(scene: InteractiveScene, step: int, blend: float, phase: str) -> None:
    from ts_sensor_lib import TSsensor

    print(f"------------------------------- step {step}, blend {blend:.2f}, phase {phase}")
    for hand in HANDS:
        plate = active_plate(scene, hand, phase)
        pos = plate.data.root_pos_w[0].detach().cpu().numpy().tolist()
        finger_pos = scene[f"{hand}_plate"].data.root_pos_w[0].detach().cpu().numpy().tolist()
        palm_pos = scene[f"{hand}_palm_plate"].data.root_pos_w[0].detach().cpu().numpy().tolist()
        print(f"[INFO]: {hand} plate pos=({pos[0]:.4f}, {pos[1]:.4f}, {pos[2]:.4f})")
        print(
            f"[INFO]: {hand} fingertip_plate=({finger_pos[0]:.4f}, {finger_pos[1]:.4f}, {finger_pos[2]:.4f}) "
            f"palm_plate=({palm_pos[0]:.4f}, {palm_pos[1]:.4f}, {palm_pos[2]:.4f})"
        )
        palm_bits = []
        finger_nonzero = 0
        finger_total = 0
        for finger in args_cli.fingers:
            for module, _ in finger_modules(finger, hand):
                name = sensor_name(hand, finger, module)
                features = TSsensor(scene[name], cube_ref=plate if module == "tsf" else None)
                print(f"[{name}] {features}")
                mx = max_abs_force(features, module)
                if finger == "palm":
                    palm_bits.append(f"{module}={mx:.6f}")
                else:
                    finger_total += 1
                    if mx > 1e-6:
                        finger_nonzero += 1
        print(f"[INFO]: {hand} palm max force {' '.join(palm_bits)}")
        print(f"[INFO]: {hand} finger modules nonzero {finger_nonzero}/{finger_total}")


def run_simulator(sim: sim_utils.SimulationContext, scene: InteractiveScene):
    sim_dt = sim.get_physics_dt()
    cycle_steps = max(1, int(round(CYCLE_TIME / sim_dt)))
    stage1_steps = int(round(STAGE1_TIME / sim_dt))
    open_steps = int(round(OPEN_TIME / sim_dt))
    stage2_start = stage1_steps + open_steps
    count = 0
    cycle_idx = 0
    placed_stage2 = False
    palm_place = {}

    while simulation_app.is_running():
        if count % cycle_steps == 0:
            count = 0
            cycle_idx += 1
            placed_stage2 = False
            palm_place = {}
            if args_cli.max_cycles > 0 and cycle_idx > args_cli.max_cycles:
                print(f"[INFO]: reached max_cycles={args_cli.max_cycles}; stopping.")
                break
            for hand in HANDS:
                write_root_pose(
                    scene[f"{hand}_plate"],
                    (FINGERTIP_POS_X, HAND_Y[hand], FINGERTIP_POS_Z),
                    scene.env_origins,
                )
                write_root_pose(
                    scene[f"{hand}_palm_plate"],
                    (1.50, HAND_Y[hand], PARK_Z),
                    scene.env_origins,
                )
            scene.reset()
            print("[INFO]: Resetting scene...")
            print(f"[INFO]: Cycle {cycle_idx} stage 1: plate drops onto fingertips.")

        t = count * sim_dt
        if count < stage1_steps:
            phase = "stage1_fingertip"
            blend = finger_blend(t, MOVE_TIME)
        elif count < stage2_start:
            phase = "stage1_open"
            blend = 0.0
        else:
            phase = "stage2_palm"
            if not placed_stage2:
                apply_fingers(scene, 0.0)
                scene.write_data_to_sim()
                sim.step()
                scene.update(sim_dt)
                for hand in HANDS:
                    robot = scene[f"{hand}_hand"]
                    measure = measure_palm_contacts(robot, hand)
                    # Keep the plate on xd3, and shift toward xd5 so it clears the open thumb.
                    xd3 = measure["xd3_center"]
                    xd5 = measure["xd5_center"]
                    place_xy = (
                        xd3[0],
                        0.70 * xd3[1] + 0.30 * xd5[1],
                    )
                    target = place_above_palm(
                        {**measure, "pad_z_max": measure["xd3_z_max"]},
                        PALM_PLATE_SIZE[2],
                        PALM_GAP,
                        xy=place_xy,
                    )
                    palm_place[hand] = {"measure": measure, "target": target}
                    print(
                        "[INFO]: Stage 2 place plate on palm. "
                        f"hand={hand} palm_link={measure['palm_link']} "
                        f"palm_link_pos={measure['palm_link_pos']} "
                        f"pad_center={measure['pad_center']} "
                        f"xd3_center={measure['xd3_center']} "
                        f"xd5_center={measure['xd5_center']} "
                        f"xd3_z_max={measure['xd3_z_max']:.4f} "
                        f"pad_z_max={measure['pad_z_max']:.4f} "
                        f"plate_target=({target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f})"
                    )
                    write_root_pose(
                        scene[f"{hand}_plate"],
                        (1.50, HAND_Y[hand], PARK_Z),
                        scene.env_origins,
                    )
                    write_root_pose(scene[f"{hand}_palm_plate"], target, scene.env_origins)
                placed_stage2 = True
                print("[INFO]: Cycle stage 2: plate placed on palm; fingers will close.")
            t2 = (count - stage2_start) * sim_dt
            blend = finger_blend(t2, STAGE2_MOVE)

        close_scale = STAGE2_CLOSE_SCALE if phase == "stage2_palm" else 0.6
        apply_fingers(scene, blend, close_scale=close_scale)
        scene.write_data_to_sim()
        sim.step()
        count += 1
        scene.update(sim_dt)

        if count % args_cli.print_every == 0:
            print_features(scene, count, blend, phase)

        if count == cycle_steps:
            print(f"[INFO]: Cycle {cycle_idx} complete.")
            for hand in HANDS:
                summary = palm_summary(scene, hand, scene[f"{hand}_palm_plate"])
                print(
                    f"[INFO]: {hand} end-cycle palm "
                    f"xd3={summary['xd3']['max']:.6f} "
                    f"xd4={summary['xd4']['max']:.6f} "
                    f"xd5={summary['xd5']['max']:.6f} "
                    f"plate_pos={summary['plate_pos']}"
                )


def main():
    sim_cfg = sim_utils.SimulationCfg(dt=0.005, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)
    eye, target = camera_for_hands(HANDS)
    sim.set_camera_view(eye=eye, target=target)
    scene = InteractiveScene(build_scene_cfg())
    sim.reset()
    print(f"[INFO]: Setup complete. Hands: {', '.join(HANDS)}")
    print("[INFO]: Demo A camera eye=", eye, " target=", target)
    print(f"[INFO]: Demo A fingertip plate size={PLATE_SIZE} mass={PLATE_MASS}")
    print(f"[INFO]: Demo A palm plate size={PALM_PLATE_SIZE} mass={PALM_PLATE_MASS}")
    for hand in HANDS:
        print(f"[INFO]: {hand} hand joints: {scene[f'{hand}_hand'].joint_names}")
        measure = measure_palm_contacts(scene[f"{hand}_hand"], hand)
        print(
            f"[INFO]: {hand} palm_link_pos={measure['palm_link_pos']} "
            f"pad_center={measure['pad_center']} pad_z_max={measure['pad_z_max']:.4f}"
        )
    run_simulator(sim, scene)


if __name__ == "__main__":
    main()
    simulation_app.close()
    raise SystemExit(0)
