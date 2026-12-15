# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Configuration for the Staubli TS2-80 SCARA robot."""

from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets.articulation import ArticulationCfg
from isaaclab.sim.schemas.schemas_cfg import ArticulationRootPropertiesCfg, RigidBodyPropertiesCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg

import math
SCARA_TS2_80_CFG = ArticulationCfg(
    # 1. Where is the USD file for this robot?
    spawn=UsdFileCfg(
        usd_path="/workspace/staubli/output_with_gripper/ts2_80_6/ts2_80.usda",
        activate_contact_sensors=False,
        rigid_props=RigidBodyPropertiesCfg(
            rigid_body_enabled=True,
            max_linear_velocity=1000.0,
            max_angular_velocity=1000.0,
            max_depenetration_velocity=1.0,
        ),
        articulation_props=ArticulationRootPropertiesCfg(
            enabled_self_collisions=False, 
            solver_position_iteration_count=16, 
            solver_velocity_iteration_count=4
        ),
    ),
    
    # 2. What is its initial position of the robot, and its joints?
    init_state=ArticulationCfg.InitialStateCfg(
        joint_pos={
            # Staubli TS2-80 SCARA joints
            "Revolute_1": 0.0,
            "Revolute_2": 0.0,
            "Slider_1": 0.0, 
            "Revolute_3": 0.0,
            
            # Gripper Joints (Matching your URDF)
            "tn__Slider_11_tD": 0.0, 
            "Slider_2": 0.0,
        },
    ),
    
    # 3. What parts of the robot move, and how stiff / damped are they?
    actuators={
        "arm": ImplicitActuatorCfg(
            # Explicitly declaring the 4 joints of your SCARA
            joint_names_expr=["Revolute_1", "Revolute_2", "Slider_1", "Revolute_3"],
            
            effort_limit_sim={
                "Revolute_1": 300.0,
                "Revolute_2": 200.0,
                "Slider_1": 1000.0, 
                "Revolute_3": 100.0,
            },
            velocity_limit_sim={
                "Revolute_1": 10.0,
                "Revolute_2": 10.0,
                "Slider_1": 2.0,
                "Revolute_3": 10.0,
            },
            stiffness={
                "Revolute_1": 800.0,
                "Revolute_2": 600.0,
                "Slider_1": 10000.0,
                "Revolute_3": 200.0,
            },
            damping={
                "Revolute_1": 40.0,
                "Revolute_2": 30.0,
                "Slider_1": 200.0,
                "Revolute_3": 10.0,
            },
            armature=0.01,
        ),
        
        # New Actuator Group for the Gripper
        "gripper": ImplicitActuatorCfg(
                # Group both fingers perfectly together
                joint_names_expr=["Slider_2", "tn__Slider_11_tD"],
                
                # Picked from your range for a strong, stable grip
              # Massive muscle power mapped from your successful GUI test
                stiffness=10000.0,
                
                # Scaled damping up to 5% of stiffness so the grip is rock-solid and doesn't vibrate
                damping=500.0,
                
                # The high max force prevents one finger from giving up against the other
                effort_limit=1000.0,
        ),
    }
)