# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg, ArticulationCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import ActionTermCfg as ActionTerm
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.utils.configclass import configclass
from isaaclab.sensors import FrameTransformerCfg
from isaaclab.sensors.frame_transformer import OffsetCfg
from isaaclab.markers.config import FRAME_MARKER_CFG
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR

from isaaclab_physx.physics import PhysxCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import GroundPlaneCfg, UsdFileCfg
from isaaclab.sim.schemas.schemas_cfg import CollisionPropertiesCfg, RigidBodyPropertiesCfg
from isaaclab.sim.spawners.shapes.shapes_cfg import CuboidCfg
from isaaclab.sim.spawners.materials.visual_materials_cfg import PreviewSurfaceCfg
from scara_new.tasks.scara import mdp

import math
##
# Pre-defined configs
##

from .ts2_80_config import SCARA_TS2_80_CFG  # isort:skip

##
# Scene definition
##

@configclass
class ScaraLiftSceneCfg(InteractiveSceneCfg):
    """Configuration for the lift scene with SCARA robot and custom object."""

    # Table
    table = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/Table",
        spawn=sim_utils.UsdFileCfg(
            usd_path=f"{ISAAC_NUCLEUS_DIR}/Props/Mounts/SeattleLabTable/table.usd",
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=(0.45, 0.0, 0.0),
            rot=(0.0, 0.0, 0.707, 0.707),
        ),
    )

    # Robot (Child of the table)
    robot = SCARA_TS2_80_CFG.replace(
        prim_path="{ENV_REGEX_NS}/Table/Robot",
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, -0.35), 
            # pos=(-0.55, -0.4, -0.35), 
            rot=(0.0, 0.0, -1.0, 0.0), 
            joint_pos={
                "Revolute_1": math.pi/2,  # Rotate the base joint by 180 degrees to face the object
                "Revolute_2": 0.0,
                "Slider_1": 0.0, 
                "Revolute_3": 0.0,
                "tn__Slider_11_tD": 0.0,
                "Slider_2": 0.0,   # Gripper joint
            },
        ),
    )

    # Custom Target Object (Renamed to 'object' to match Franka config dependencies)
    # object = RigidObjectCfg(
    #     prim_path="{ENV_REGEX_NS}/object",
    #     spawn=sim_utils.CuboidCfg(
    #         size=(0.013, 0.013, 0.013),
    #         visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
            
    #         # 1. ADD HIGH FRICTION AND ZERO BOUNCE
    #         physics_material=sim_utils.RigidBodyMaterialCfg(
    #             static_friction=2.0, 
    #             dynamic_friction=2.0,
    #             restitution=0.0, 
    #         ),
            
    #         rigid_props=sim_utils.RigidBodyPropertiesCfg(
    #             rigid_body_enabled=True,
    #             enable_gyroscopic_forces=True,
    #             solver_position_iteration_count=16, # Increased to match robot
    #             solver_velocity_iteration_count=4,
    #         ),
            
    #         # 2. FIX THE MASS (5 grams instead of 100 grams)
    #         mass_props=sim_utils.MassPropertiesCfg(mass=0.005), 
            
    #         # 3. TIGHTEN THE COLLISION FORCE FIELD
    #         collision_props=sim_utils.CollisionPropertiesCfg(
    #             collision_enabled=True,
    #             contact_offset=0.001, 
    #             rest_offset=0.0,
    #         ),
    #     ),
    #     init_state=RigidObjectCfg.InitialStateCfg(
    #         pos=(0.3, 0.0, 0.02),
    #         rot=(0.0, 0.0, 0.0, 1.0),
    #     ),
    # )

    # Custom Real-World Target Object (Your Part)
    object = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/object",
        spawn=sim_utils.UsdFileCfg(

            # Using forward slashes (/) to prevent Windows path escape errors
            usd_path="/workspace/scara_new/scara_new/assets/part_new.usda",
            scale=(0.13, 0.13, 0.13),
            
            # 1. High friction and zero bounce for stable gripping
            physics_material=sim_utils.RigidBodyMaterialCfg(
                static_friction=2.0, 
                dynamic_friction=2.0,
                restitution=0.0, 
            ),
            
            # 2. Solver iterations matched to the robot for stability
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                rigid_body_enabled=True,
                enable_gyroscopic_forces=True,
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=4,
            ),
            
            # 3. 5-gram mass so it doesn't drag the SCARA arm down
            mass_props=sim_utils.MassPropertiesCfg(mass=0.005), 
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            # Spawn on the near side of the wall (X=0.10), slightly above the table
            pos=(0.4, -0.0, 0.0),
            rot=(0.0, 0.0, 0.0, 1.0),
        ),
    )


    # Object XYZ frame visualization
    object_frame = FrameTransformerCfg(
        prim_path="{ENV_REGEX_NS}/Table/Robot/Geometry/base_link_1",

        target_frames=[
            FrameTransformerCfg.FrameCfg(
                prim_path="{ENV_REGEX_NS}/object",
                name="object",
            ),
        ],

        debug_vis=True,

        visualizer_cfg=FRAME_MARKER_CFG.replace(
            prim_path="/Visuals/object_frame",
            markers={
                "frame": FRAME_MARKER_CFG.markers["frame"].replace(
                    scale=(0.03, 0.03, 0.03)
                )
            },
        ),
    )

    # Plane
    plane = AssetBaseCfg(
        prim_path="/World/GroundPlane",
        init_state=AssetBaseCfg.InitialStateCfg(pos=[0, 0, -1.05]),
        spawn=GroundPlaneCfg(),
    )

    # Lights
    light = AssetBaseCfg(
        prim_path="/World/DomeLight",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )

    # End-Effector Frame (Renamed to 'ee_frame' to match Franka conventions)
    ee_frame = FrameTransformerCfg(
        prim_path="{ENV_REGEX_NS}/Table/Robot/Geometry/base_link_1", 
        debug_vis=False,
        visualizer_cfg=FRAME_MARKER_CFG.replace(
            prim_path="/Visuals/ee_frame_visual",
            markers={
                "frame": FRAME_MARKER_CFG.markers["frame"].replace(scale=(0.01, 0.01, 0.01))
            }
        ),
        target_frames=[
            FrameTransformerCfg.FrameCfg(
                prim_path="{ENV_REGEX_NS}/Table/Robot/Geometry/base_link_1/arm_link_1_1/arm_2_below_link_1/arm_2_top_link_1/slider_link_1/flange_1", 
                name="ee", 
                offset=OffsetCfg(
                    pos=(0.0, 0.0, -0.11), 
                ),
            ),
        ],
    )

#     1. The Left Wall
#    1. The Left Wall
    wall_left = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/WallLeft",
        spawn=sim_utils.CuboidCfg(
            # Increased Y-width from 0.16 to 0.30
            size=(0.02, 0.30, 1.0),  
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.2, 0.2)),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            # Shifted center so the inner edge stays at the 8cm gap (-0.04)
            pos=(0.22, -0.32, 0.02), 
            rot=(1.0, 0.0, 0.0, 0.0),
        ),
    )

    # 2. The Right Wall
    wall_right = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/WallRight",
        spawn=sim_utils.CuboidCfg(
            # Increased Y-width from 0.16 to 0.30
            size=(0.02, 0.40, 0.14), 
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.8, 0.2, 0.2)),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            # Shifted center so the inner edge stays at the 8cm gap (+0.04)
            pos=(0.22, 0.0, 0.02), 
            rot=(1.0, 0.0, 0.0, 0.0),
        ),
    )

    # platform = RigidObjectCfg(
    #     prim_path="{ENV_REGEX_NS}/Platform",
    #     spawn=CuboidCfg(
    #         size=(0.15, 0.15, 0.02),
    #         rigid_props=RigidBodyPropertiesCfg(
    #             rigid_body_enabled=True,
    #             kinematic_enabled=True,
    #             disable_gravity=True,
    #         ),
    #         collision_props=CollisionPropertiesCfg(
    #             collision_enabled=True,
    #         ),
    #         visual_material=PreviewSurfaceCfg(
    #             diffuse_color=(0.1, 0.8, 0.2),
    #         ),
    #     ),
    #     init_state=RigidObjectCfg.InitialStateCfg(
    #         pos=(-0.25, -0.25, 0.1),
    #         rot=(1.0, 0.0, 0.0, 0.0),
    #     ), i
    # )

##
# MDP settings
##


# class CommandsCfg:
#     """Command terms for the MDP."""
#     object_pose = mdp.TransportPoseCommandCfg(
#         asset_name="robot",
#         body_name="base_link_1",
#         # Keep the same goal throughout the eight-second episode.
#         resampling_time_range=(1.0e9, 1.0e9),
#         debug_vis=True,
#         ranges=mdp.UniformPoseCommandCfg.Ranges(
#             # Robot-frame ranges, accounting for the offset shoulder and 180-degree yaw.
#             # World targets: x [-0.20, -0.10], y [0.01, 0.11], z [0.055, 0.075].
#             # Maximum shoulder distance is 0.709 m, below the 0.800 m arm reach.
#             pos_x=(0.05, 0.15),
#             pos_y=(-0.15, -0.05),
#             pos_z=(0.405, 0.425),
            
#             roll=(0.0, 0.0), pitch=(0.0, 0.0), yaw=(0.0, 0.0)
#         ),
#     )


@configclass
class CommandsCfg:
    """Command terms for the MDP."""
    object_pose = mdp.UniformPoseCommandCfg(
        asset_name="robot",
        body_name="base_link_1",
        resampling_time_range=(1.0e9, 1.0e9),
        debug_vis=True,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
        pos_x=(0.05, 0.15),
        pos_y=(-0.15, -0.05),
        pos_z=(0.405, 0.425),
        
        roll=(0.0, 0.0), pitch=(0.0, 0.0), yaw=(0.0, 0.0)
        ),
    )

@configclass
class ActionsCfg:
    """Action specifications for the MDP."""
    arm_action: ActionTerm = mdp.JointPositionActionCfg(
        asset_name="robot", 
        joint_names=["Revolute_1", "Revolute_2", "Slider_1", "Revolute_3"], 
        scale={
            "Revolute.*": 1.0,  # Applies 0.5 to Revolute_1, Revolute_2, and Revolute_3
            "Slider_1": 0.1,    # Applies 0.2 just to the Z-axis slider
        },
        use_default_offset=True, 
        debug_vis=True
    )
    
    gripper_action = mdp.BinaryJointPositionActionCfg(
        asset_name="robot",
        joint_names=["Slider_2", "tn__Slider_11_tD"], 
        open_command_expr={
            "Slider_2": 0.0,
            "tn__Slider_11_tD": -0.005,
        },
        close_command_expr={
            "Slider_2": 0.005,
            "tn__Slider_11_tD": 0.0, 
        },
    )

@configclass
class ObservationsCfg:
    """Observation specifications for the MDP."""
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(func=mdp.joint_pos_rel)
        joint_vel = ObsTerm(func=mdp.joint_vel_rel)
        object_position = ObsTerm(func=mdp.object_position_in_robot_root_frame)
        target_object_position = ObsTerm(func=mdp.generated_commands, params={"command_name": "object_pose"})
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()

@configclass
class EventCfg:
    """Configuration for events."""
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode="reset")

    reset_object_position = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "pose_range": {"x": (0.25, 0.35), "y": (-0.1, 0.1), "z": (0.02, 0.02)},
            "velocity_range": {},
            "asset_cfg": SceneEntityCfg("object"),
        },
    )
@configclass
class RewardsCfg:
    """Reward terms for the MDP."""

    # 1. THE STICK: Increased tax for existing.
    time_penalty = RewTerm(func=mdp.is_alive, weight=-3.0)

    reaching_object = RewTerm(func=mdp.object_ee_distance, params={"std": 0.1}, weight=1.0)
    
    # 2. THE FIX: Nerfed lifting reward. 
    # (1.5 - 2.0 = -0.5). The robot now LOSES points if it stands still holding the cube!
    lifting_object = RewTerm(func=mdp.object_is_lifted, params={"minimal_height": 0.06}, weight=1.5)
    
    # 3. THE CARROT: Kept high. The only way to survive the -0.5 drain is to move toward this.
    object_goal_tracking = RewTerm(
        func=mdp.object_goal_distance,
        params={"std": 0.5, "minimal_height": 0.04, "command_name": "object_pose", "success_threshold": 0.05},
        weight=50.0,
    )
    
    object_goal_tracking_fine_grained = RewTerm(
        func=mdp.object_goal_distance,
        params={"std": 0.05, "minimal_height": 0.04, "command_name": "object_pose"},
        weight=5.0,
    )
    
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-4)
    
    joint_vel = RewTerm(
        func=mdp.joint_vel_l2,
        weight=-1e-4,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )

@configclass
class TerminationsCfg:
    """Termination terms for the MDP."""
    time_out = DoneTerm(func=mdp.time_out, time_out=True)

    object_dropping = DoneTerm(
        func=mdp.root_height_below_minimum, params={"minimum_height": -0.05, "asset_cfg": SceneEntityCfg("object")}
    )

@configclass
class CurriculumCfg:
    """Curriculum terms for the MDP."""
    action_rate = CurrTerm(
        func=mdp.modify_reward_weight, params={"term_name": "action_rate", "weight": -1e-2, "num_steps": 10000}
    )

    joint_vel = CurrTerm(
        func=mdp.modify_reward_weight, params={"term_name": "joint_vel", "weight": -1e-2, "num_steps": 10000}
    )

##
# Environment configuration
##

@configclass
class ScaraLiftEnvCfg(ManagerBasedRLEnvCfg):
    """Configuration for the lifting environment."""
    scene: ScaraLiftSceneCfg = ScaraLiftSceneCfg(num_envs=4096, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    curriculum: CurriculumCfg = CurriculumCfg()

    def __post_init__(self):
        self.decimation = 2
        self.episode_length_s = 6.0
        self.sim.dt = 0.01  # 100Hz
        self.sim.render_interval = self.decimation

        self.sim.physics = PhysxCfg(
            bounce_threshold_velocity=0.01,
            friction_correlation_distance=0.00625,
            
            # --- ADD OR UPDATE THESE LINES ---
            # Allocates ~2 million patches (safely clearing the 269,927 limit)
            gpu_max_rigid_patch_count=1024 * 1024 * 2,
            
            # Always scale contacts up with patches to prevent the next bottleneck
            gpu_max_rigid_contact_count=1024 * 1024 * 4,
            
            # (Keep your previous fixes here as well)
            gpu_found_lost_aggregate_pairs_capacity=1024 * 1024 * 4,
            gpu_total_aggregate_pairs_capacity=64 * 1024,
            # ---------------------------------
        )

@configclass
class ScaraLiftEnvCfg_PLAY(ScaraLiftEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 50
        self.scene.env_spacing = 2.5
        self.observations.policy.enable_corruption = False

# Backwards compatibility: previous code expected `ScaraEnvCfg` as the env class name.
# Provide an alias so older registration strings continue to work.
ScaraEnvCfg = ScaraLiftEnvCfg