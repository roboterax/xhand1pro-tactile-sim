# SPDX-License-Identifier: BSD-3-Clause

"""XHAND1 Pro + Tashan tactile sensors: left / right / both hands.

Spawns the XHAND1 Pro hand(s) (official URDF V1.1 with Tashan pads), drops a thin plate onto each
hand's fingertips, slowly closes and opens the fingers, and prints the tactile features from the
TSsensor library (finger modules and palm modules).

Examples:
    python XdTactiSim/tactile_demo_xhand1pro.py                      # both hands
    python XdTactiSim/tactile_demo_xhand1pro.py --hand left
    python XdTactiSim/tactile_demo_xhand1pro.py --fingers index thumb --print_every 50
    python XdTactiSim/tactile_demo_xhand1pro.py --headless --fingers index thumb
"""

import argparse
import math

from isaaclab.app import AppLauncher

FINGERS = ("thumb", "index", "mid", "ring", "pinky", "palm")

# One cycle: let the plate settle, then close/open the fingers.
SETTLE_TIME = 1.0   # s
MOVE_TIME = 4.0     # s
CYCLE_TIME = SETTLE_TIME + MOVE_TIME

parser = argparse.ArgumentParser(description="XHAND1 Pro tactile demo (left / right / both hands).")
parser.add_argument("--num_envs", type=int, default=1, help="Number of environments to spawn.")
parser.add_argument("--hand", choices=("left", "right", "both"), default="both", help="Which hand(s) to spawn.")
parser.add_argument("--fingers", nargs="+", choices=FINGERS, default=list(FINGERS), help="Fingers / palm to print.")
parser.add_argument("--print_every", type=int, default=100, help="Print tactile features every N steps.")
parser.add_argument("--no_debug_vis", action="store_true", help="Disable contact-sensor debug markers.")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.print_every <= 0:
    parser.error("--print_every must be a positive integer")

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass

from model import XHAND1PRO_LEFT_CFG, XHAND1PRO_RIGHT_CFG  # isort:skip

HANDS = ("left", "right") if args_cli.hand == "both" else (args_cli.hand,)
HAND_PRIM = {"left": "LeftHand", "right": "RightHand"}
HAND_Y = {"left": 0.15, "right": -0.15} if args_cli.hand == "both" else {args_cli.hand: 0.0}

# Tactile modules per finger (or "palm"): (module key, pad-name pattern).
#   tsf  : fingertip TS-F-B, 6 pads  -> 12 feature channels
#   tsm1 : proximal finger-pad TS-M-XD (on mcp1 link), 10 pads -> 20 feature channels
#   tsm2 : middle finger-pad TS-M-XD (on pip link), 10 pads -> 20 feature channels
#          (named "tsmb" on the thumb)
#   palm : xd3/xd4: palm pad TS-M-XD, 10 pads -> 20 feature channels
#          xd5: thenar (ltspalm) TS-M-XD, 5 pads -> 10 feature channels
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


@configclass
class XHand1ProSceneCfg(InteractiveSceneCfg):
    """Ground and light; hands, plates and sensors are added in build_scene_cfg()."""

    ground = AssetBaseCfg(prim_path="/World/defaultGroundPlane", spawn=sim_utils.GroundPlaneCfg())
    dome_light = AssetBaseCfg(
        prim_path="/World/Light", spawn=sim_utils.DomeLightCfg(intensity=3000.0, color=(0.75, 0.75, 0.75))
    )


def plate_cfg(prim: str, y: float) -> RigidObjectCfg:
    return RigidObjectCfg(
        prim_path=f"{{ENV_REGEX_NS}}/{prim}",
        spawn=sim_utils.CuboidCfg(
            size=(0.09, 0.142, 0.001),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.01),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=1.0),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 1.0, 1.0), metallic=0.2),
        ),
        # Starts above the four fingertips (x≈0.21 m for the hand pose set in build_scene_cfg()).
        # Keep this in sync if the hand model or its initial pose changes.
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.21, y, 0.35)),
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
        setattr(cfg, f"{hand}_plate", plate_cfg(f"{prim}Plate", y))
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
                        debug_vis=not args_cli.no_debug_vis,
                    ),
                )
    return cfg


def run_simulator(sim: sim_utils.SimulationContext, scene: InteractiveScene):
    from ts_sensor_lib import TSsensor

    sim_dt = sim.get_physics_dt()
    # Reset cadence follows the same simulated-time cycle as the finger motion.
    cycle_steps = max(1, int(round(CYCLE_TIME / sim_dt)))
    count = 0
    while simulation_app.is_running():
        if count % cycle_steps == 0:
            count = 0
            for hand in HANDS:
                plate = scene[f"{hand}_plate"]
                root_state = plate.data.default_root_state.clone()
                root_state[:, :3] += scene.env_origins
                plate.write_root_pose_to_sim(root_state[:, :7])
                plate.write_root_velocity_to_sim(root_state[:, 7:])
            scene.reset()
            print("[INFO]: Resetting scene...")

        # After the plate has landed (~1 s), close and open the fingers slowly.
        # Blend from the default joint pose to 60% of the joint range and back. Starting at the
        # default pose (instead of the lower limit) avoids a target step at startup that slams
        # the joints into their hard limits and makes the hand chatter.
        t = count * sim_dt
        blend = 0.0 if t < SETTLE_TIME else 0.5 * (
            1.0 - math.cos(2.0 * math.pi * (t - SETTLE_TIME) / MOVE_TIME)
        )
        for hand in HANDS:
            robot = scene[f"{hand}_hand"]
            default = robot.data.default_joint_pos
            lower = robot.data.soft_joint_pos_limits[..., 0]
            upper = robot.data.soft_joint_pos_limits[..., 1]
            closed = lower + 0.6 * (upper - lower)
            target = torch.clamp(default + blend * (closed - default), min=lower, max=upper)
            robot.set_joint_position_target(target)
        scene.write_data_to_sim()

        sim.step()
        count += 1
        scene.update(sim_dt)

        if count % args_cli.print_every == 0:
            print(f"------------------------------- step {count}, blend {blend:.2f}")
            for hand in HANDS:
                plate = scene[f"{hand}_plate"]
                for finger in args_cli.fingers:
                    for module, _ in finger_modules(finger, hand):
                        name = sensor_name(hand, finger, module)
                        features = TSsensor(scene[name], cube_ref=plate if module == "tsf" else None)
                        print(f"[{name}] {features}")


def main():
    sim_cfg = sim_utils.SimulationCfg(dt=0.005, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)
    sim.set_camera_view(eye=(1.0, 1.0, 0.9), target=(0.0, 0.0, 0.3))
    scene = InteractiveScene(build_scene_cfg())
    sim.reset()
    print(f"[INFO]: Setup complete. Hands: {', '.join(HANDS)}")
    for hand in HANDS:
        print(f"[INFO]: {hand} hand joints: {scene[f'{hand}_hand'].joint_names}")
    run_simulator(sim, scene)


if __name__ == "__main__":
    main()
    simulation_app.close()
