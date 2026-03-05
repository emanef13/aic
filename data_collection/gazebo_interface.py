"""
Gazebo interface for data collection.
Provides spawn/delete/reset/set_pose services for connector manipulation.
"""

import subprocess
import math
from typing import Optional
from dataclasses import dataclass

import rclpy
from rclpy.node import Node
from rclpy.client import Client

from simulation_interfaces.srv import SpawnEntity, DeleteEntity
from aic_engine_interfaces.srv import ResetJoints
from aic_control_interfaces.srv import ChangeTargetMode
from aic_control_interfaces.msg import TargetMode
from std_srvs.srv import Trigger


# Home joint positions from aic_engine/config/sample_config.yaml
HOME_JOINT_POSITIONS = {
    "shoulder_pan_joint": -0.1597,
    "shoulder_lift_joint": -1.3542,
    "elbow_joint": -1.6648,
    "wrist_1_joint": -1.6933,
    "wrist_2_joint": 1.5710,
    "wrist_3_joint": 1.4110,
}

# Cable spawn configurations (from sample_config.yaml)
CABLE_CONFIGS = {
    "sfp_sc_cable": {
        "gripper_offset": {"x": 0.0, "y": 0.015385, "z": 0.04245},
        "roll": 0.4432,
        "pitch": -0.4838,
        "yaw": 1.3303,
    },
    "sfp_sc_cable_reversed": {
        "gripper_offset": {"x": 0.0, "y": 0.015385, "z": 0.04045},
        "roll": 0.4432,
        "pitch": -0.4838,
        "yaw": 1.3303,
    },
}


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Convert Euler angles (rad) to quaternion (w, x, y, z)."""
    cr = math.cos(roll / 2)
    sr = math.sin(roll / 2)
    cp = math.cos(pitch / 2)
    sp = math.sin(pitch / 2)
    cy = math.cos(yaw / 2)
    sy = math.sin(yaw / 2)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    return qw, qx, qy, qz


@dataclass
class GazeboInterface:
    """Interface for Gazebo services needed for data collection."""

    node: Node
    spawn_client: Client
    delete_client: Client
    reset_joints_client: Client
    change_mode_client: Client
    tare_ft_client: Client

    @classmethod
    def create(cls, node: Node, timeout_sec: float = 30.0) -> "GazeboInterface":
        """Create GazeboInterface with all service clients."""
        spawn_client = node.create_client(SpawnEntity, "/gz_server/spawn_entity")
        delete_client = node.create_client(DeleteEntity, "/gz_server/delete_entity")
        reset_joints_client = node.create_client(ResetJoints, "/scoring/reset_joints")
        change_mode_client = node.create_client(ChangeTargetMode, "/aic_controller/change_target_mode")
        tare_ft_client = node.create_client(Trigger, "/aic_controller/tare_force_torque_sensor")

        # Wait for services
        services = [
            (spawn_client, "/gz_server/spawn_entity"),
            (delete_client, "/gz_server/delete_entity"),
            (reset_joints_client, "/scoring/reset_joints"),
            (change_mode_client, "/aic_controller/change_target_mode"),
            (tare_ft_client, "/aic_controller/tare_force_torque_sensor"),
        ]

        for client, name in services:
            if not client.wait_for_service(timeout_sec=timeout_sec):
                raise RuntimeError(f"Service {name} not available after {timeout_sec}s")
            node.get_logger().info(f"Connected to service: {name}")

        return cls(
            node=node,
            spawn_client=spawn_client,
            delete_client=delete_client,
            reset_joints_client=reset_joints_client,
            change_mode_client=change_mode_client,
            tare_ft_client=tare_ft_client,
        )

    def spawn_cable(
        self,
        name: str,
        cable_type: str,
        gripper_x: float,
        gripper_y: float,
        gripper_z: float,
        gripper_qw: float,
        gripper_qx: float,
        gripper_qy: float,
        gripper_qz: float,
        urdf_content: str,
        timeout_sec: float = 10.0,
    ) -> bool:
        """
        Spawn a cable entity in Gazebo.

        Args:
            name: Entity name (e.g., "cable_0")
            cable_type: Type of cable ("sfp_sc_cable" or "sfp_sc_cable_reversed")
            gripper_*: Gripper pose in world frame
            urdf_content: URDF/SDF content string from xacro
            timeout_sec: Service call timeout

        Returns:
            True if spawn succeeded
        """
        config = CABLE_CONFIGS.get(cable_type)
        if not config:
            self.node.get_logger().error(f"Unknown cable type: {cable_type}")
            return False

        # Compute spawn pose (gripper pose + offset)
        # Note: This is a simplified version; full impl would apply rotation
        offset = config["gripper_offset"]
        x = gripper_x + offset["x"]
        y = gripper_y + offset["y"]
        z = gripper_z + offset["z"]

        # Use cable orientation from config
        qw, qx, qy, qz = euler_to_quaternion(
            config["roll"], config["pitch"], config["yaw"]
        )

        request = SpawnEntity.Request()
        request.name = name
        request.allow_renaming = True
        request.uri = ""
        request.resource_string = urdf_content
        request.entity_namespace = ""
        request.initial_pose.header.frame_id = "world"
        request.initial_pose.pose.position.x = x
        request.initial_pose.pose.position.y = y
        request.initial_pose.pose.position.z = z
        request.initial_pose.pose.orientation.w = qw
        request.initial_pose.pose.orientation.x = qx
        request.initial_pose.pose.orientation.y = qy
        request.initial_pose.pose.orientation.z = qz

        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)

        if not future.done():
            self.node.get_logger().error(f"Spawn service call timed out for {name}")
            return False

        response = future.result()
        if response.result.result != 1:  # RESULT_OK = 1
            self.node.get_logger().error(
                f"Failed to spawn {name}: {response.result.error_message}"
            )
            return False

        self.node.get_logger().info(f"Spawned {name} as {response.entity_name}")
        return True

    def delete_entity(self, name: str, timeout_sec: float = 10.0) -> bool:
        """Delete an entity from Gazebo."""
        request = DeleteEntity.Request()
        request.entity = name

        future = self.delete_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)

        if not future.done():
            self.node.get_logger().error(f"Delete service call timed out for {name}")
            return False

        response = future.result()
        if response.result.result != 1:  # RESULT_OK = 1
            self.node.get_logger().error(
                f"Failed to delete {name}: {response.result.error_message}"
            )
            return False

        self.node.get_logger().info(f"Deleted entity: {name}")
        return True

    def home_robot(self, timeout_sec: float = 30.0) -> bool:
        """Reset robot to home joint positions."""
        request = ResetJoints.Request()
        request.joint_names = list(HOME_JOINT_POSITIONS.keys())
        request.initial_positions = list(HOME_JOINT_POSITIONS.values())

        future = self.reset_joints_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)

        if not future.done():
            self.node.get_logger().error("Reset joints service call timed out")
            return False

        response = future.result()
        if not response.success:
            self.node.get_logger().error("Failed to home robot")
            return False

        self.node.get_logger().info("Robot homed successfully")
        return True

    def set_cartesian_mode(self, timeout_sec: float = 5.0) -> bool:
        """Set controller to Cartesian target mode."""
        request = ChangeTargetMode.Request()
        request.target_mode.mode = TargetMode.MODE_CARTESIAN

        future = self.change_mode_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)

        if not future.done():
            self.node.get_logger().error("Change target mode service call timed out")
            return False

        response = future.result()
        if not response.success:
            self.node.get_logger().error("Failed to set Cartesian mode")
            return False

        self.node.get_logger().info("Set Cartesian target mode")
        return True

    def tare_ft_sensor(self, timeout_sec: float = 5.0) -> bool:
        """Zero the force/torque sensor."""
        request = Trigger.Request()

        future = self.tare_ft_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)

        if not future.done():
            self.node.get_logger().error("Tare F/T sensor service call timed out")
            return False

        response = future.result()
        if not response.success:
            self.node.get_logger().error(f"Failed to tare F/T sensor: {response.message}")
            return False

        self.node.get_logger().info("F/T sensor tared")
        return True


def set_task_board_pose(
    x: float, y: float, z: float,
    roll: float = 0.0, pitch: float = 0.0, yaw: float = math.pi,
    timeout_ms: int = 5000,
) -> bool:
    """
    Set task board pose via Gazebo gz service CLI.

    Args:
        x, y, z: Position in world frame (meters)
        roll, pitch, yaw: Orientation in world frame (radians)
        timeout_ms: Service call timeout in milliseconds

    Returns:
        True if pose was set successfully
    """
    qw, qx, qy, qz = euler_to_quaternion(roll, pitch, yaw)

    # Build gz service request
    pose_str = (
        f'name: "task_board", '
        f'position: {{x: {x}, y: {y}, z: {z}}}, '
        f'orientation: {{w: {qw}, x: {qx}, y: {qy}, z: {qz}}}'
    )

    cmd = [
        "gz", "service",
        "-s", "/world/aic_world/set_pose",
        "--reqtype", "gz.msgs.Pose",
        "--reptype", "gz.msgs.Boolean",
        "--timeout", str(timeout_ms),
        "--req", pose_str,
    ]

    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_ms / 1000 + 2)
        return result.returncode == 0
    except subprocess.TimeoutExpired:
        return False
    except FileNotFoundError:
        # gz CLI not available
        return False


def generate_cable_urdf(
    cable_type: str,
    cable_name: str,
    attach_to_gripper: bool = True,
    ground_truth: bool = True,
) -> Optional[str]:
    """
    Generate cable URDF content using xacro.

    Args:
        cable_type: Type of cable ("sfp_sc_cable" or "sfp_sc_cable_reversed")
        cable_name: Name for the cable entity
        attach_to_gripper: Whether to attach cable to gripper
        ground_truth: Whether to include ground truth TF

    Returns:
        URDF content string, or None if xacro failed
    """
    import os
    from ament_index_python.packages import get_package_share_directory

    try:
        aic_description_dir = get_package_share_directory("aic_description")
    except Exception:
        # Fallback path
        aic_description_dir = "/home/manolis/ws_aic/src/aic/aic_description"

    xacro_file = os.path.join(aic_description_dir, "urdf", "cable.sdf.xacro")

    cmd = [
        "xacro", xacro_file,
        f"cable_name:={cable_name}",
        f"cable_type:={cable_type}",
        f"attach_cable_to_gripper:={'true' if attach_to_gripper else 'false'}",
        f"ground_truth:={'true' if ground_truth else 'false'}",
    ]

    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        if result.returncode != 0:
            return None
        return result.stdout
    except Exception:
        return None
