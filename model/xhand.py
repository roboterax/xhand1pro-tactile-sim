# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Configurations for the XHAND1 Pro dexterous hand with Tashan tactile sensors.

The following configurations are available:

* :obj:`XHAND1PRO_RIGHT_CFG`: XHAND1 Pro right hand (official URDF V1.1) with Tashan tactile pads.
* :obj:`XHAND1PRO_LEFT_CFG`: XHAND1 Pro left hand (official URDF V1.1) with Tashan tactile pads.

The two XHAND1 Pro models are loaded from URDF (``model/xhand1pro``) and converted to USD by
Isaac Lab on first use. Fixed joints are NOT merged, so every tactile pad stays a separate rigid
body that a ContactSensor can attach to.
"""


import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg

_MODEL_DIR = os.path.dirname(__file__)

# Joint groups shared by both hands (``.*`` matches ``left`` or ``right``).
_JOINT_GROUPS = {
    "mcp0": ".*_hand_.*_mcp0_joint",
    "mcp1": ".*_hand_.*_mcp1_joint",
    "pip": ".*_hand_.*_pip_joint",
    "dip": ".*_hand_.*_dip_joint",
    "palm": ".*_hand_ltspalm_joint",
}
_EFFORT = {"mcp0": 0.295, "mcp1": 0.884, "pip": 0.302, "dip": 0.295, "palm": 0.295}
# Joint velocity limits from the URDF (<limit velocity="...">).
_VELOCITY = {"mcp0": 2.0, "mcp1": 1.696, "pip": 1.98, "dip": 2.0, "palm": 2.0}
_STIFFNESS = 5.0
_DAMPING = 0.5


def _actuators(velocity_limit: dict[str, float] | None = None):
    return {
        "fingers": ImplicitActuatorCfg(
            joint_names_expr=list(_JOINT_GROUPS.values()),
            effort_limit_sim={_JOINT_GROUPS[k]: v for k, v in _EFFORT.items()},
            stiffness={expr: _STIFFNESS for expr in _JOINT_GROUPS.values()},
            damping={expr: _DAMPING for expr in _JOINT_GROUPS.values()},
            velocity_limit_sim=velocity_limit,
        ),
    }


def _xhand1pro_cfg(side: str) -> ArticulationCfg:
    return ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            asset_path=os.path.join(_MODEL_DIR, "xhand1pro", f"xhand1pro_{side}_ts.urdf"),
            fix_base=True,
            merge_fixed_joints=False,  # keep each tactile pad as its own rigid body
            self_collision=False,
            activate_contact_sensors=True,
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=_STIFFNESS, damping=_DAMPING)
            ),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False, solver_position_iteration_count=8, solver_velocity_iteration_count=4
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.3),
            rot=(0.0, 0.7071, 0.0, 0.7071),
            joint_pos={".*": 0.0},
        ),
        actuators=_actuators({_JOINT_GROUPS[k]: v for k, v in _VELOCITY.items()}),
        soft_joint_pos_limit_factor=1.0,
    )


XHAND1PRO_RIGHT_CFG = _xhand1pro_cfg("right")
"""XHAND1 Pro right hand (official URDF V1.1) with Tashan tactile pads."""

XHAND1PRO_LEFT_CFG = _xhand1pro_cfg("left")
"""XHAND1 Pro left hand (official URDF V1.1) with Tashan tactile pads."""
