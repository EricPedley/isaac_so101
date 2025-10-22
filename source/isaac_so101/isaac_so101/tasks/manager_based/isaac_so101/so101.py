import os
from pathlib import Path
import math
import isaaclab.sim as sim_utils
from isaaclab.actuators import DelayedPDActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg


# Use absolute path relative to this file's location
SO101_USD = os.path.join(os.path.dirname(__file__), "robot.usd")

JOINT_NAMES = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

_JOINT_META = {
    "dof_right_shoulder_pitch_03": {
        "kp": 100.0,
        "kd": 8.284,
        "torque": 2.9,
        "vmax": 2,
        "arm": 0.02,
    },
}


# Build one ImplicitActuatorCfg per joint
# If sim dt is 0.005 seconds (5 milliseconds), then max_delay=8 means 40ms delay
# # Build one ImplicitActuatorCfg per joint
# _ACTUATORS = {
#     jn: ImplicitActuatorCfg(
#         joint_names_expr=[jn],
#         effort_limit=meta["torque"],
#         velocity_limit=meta["vmax"],
#         stiffness={jn: meta["kp"]},
#         damping={jn: meta["kd"]},
#         armature=meta["arm"],
#     )
#     for jn, meta in _JOINT_META.items()
# }

# Build one DelayedPDActuatorCfg per joint
_ACTUATORS = {
    jn: DelayedPDActuatorCfg(
        joint_names_expr=[jn],
        effort_limit=meta["torque"],
        velocity_limit=meta["vmax"],
        stiffness={jn: meta["kp"]},
        damping={jn: meta["kd"]},
        armature=meta["arm"],
        min_delay=0,
        max_delay=4,
    )
    for jn, meta in _JOINT_META.items()
}


SO101_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=SO101_USD,
        activate_contact_sensors=True,
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False,
            max_depenetration_velocity=5.0,
        ),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=True, solver_position_iteration_count=8, solver_velocity_iteration_count=0
        ),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.0),
        joint_pos={
            key: 0.0 for key in JOINT_NAMES
        },
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=1.0,
)