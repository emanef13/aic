"""
CheatCode runner for data collection.
Provides direct invocation of CheatCode policy without ROS 2 action server.
"""

import threading
from typing import Callable, Optional
from dataclasses import dataclass

from rclpy.node import Node
from rclpy.publisher import Publisher
from tf2_ros import Buffer, TransformListener

from aic_control_interfaces.msg import MotionUpdate, JointMotionUpdate
from aic_task_interfaces.msg import Task

# Import CheatCode policy
from aic_example_policies.ros.CheatCode import CheatCode


@dataclass
class TaskConfig:
    """Configuration for a cable insertion task."""
    cable_name: str
    cable_type: str
    plug_name: str
    plug_type: str
    port_name: str
    port_type: str
    target_module_name: str
    time_limit: int = 180

    def to_task_msg(self) -> Task:
        """Convert to ROS Task message."""
        task = Task()
        task.cable_name = self.cable_name
        task.cable_type = self.cable_type
        task.plug_name = self.plug_name
        task.plug_type = self.plug_type
        task.port_name = self.port_name
        task.port_type = self.port_type
        task.target_module_name = self.target_module_name
        task.time_limit = self.time_limit
        return task


# Task configurations for each cable type
TASK_CONFIGS = {
    "sfp_sc_cable": TaskConfig(
        cable_name="cable_0",  # Will be overridden
        cable_type="sfp_sc",
        plug_name="sfp_tip",
        plug_type="sfp",
        port_name="sfp_port_0",
        port_type="sfp",
        target_module_name="nic_card_mount_0",
    ),
    "sfp_sc_cable_reversed": TaskConfig(
        cable_name="cable_0",  # Will be overridden
        cable_type="sfp_sc",
        plug_name="sc_tip",
        plug_type="sc",
        port_name="sc_port_base",
        port_type="sc",
        target_module_name="sc_port_1",
    ),
}


class CheatCodeRunner:
    """
    Wrapper for running CheatCode policy directly without action server.

    This class creates a minimal ROS 2 node environment that satisfies
    CheatCode's requirements (TF buffer, clock, logger) and provides
    a simple interface for running insertions.
    """

    def __init__(self, node: Node, motion_pub: Publisher):
        """
        Initialize CheatCode runner.

        Args:
            node: ROS 2 node with TF buffer already configured
            motion_pub: Publisher for MotionUpdate messages
        """
        self.node = node
        self.motion_pub = motion_pub

        # Ensure TF buffer exists on the node
        if not hasattr(node, "_tf_buffer"):
            node._tf_buffer = Buffer()
            node._tf_listener = TransformListener(node._tf_buffer, node)

        # Create CheatCode policy instance
        self.policy = CheatCode(node)

        # Track action data during insertion
        self.recorded_actions: list[MotionUpdate] = []
        self._recording = False

    def _move_robot_callback(
        self,
        motion_update: Optional[MotionUpdate] = None,
        joint_motion_update: Optional[JointMotionUpdate] = None,
    ) -> None:
        """
        Callback for robot motion commands from CheatCode.

        Publishes motion commands and records them for episode data.
        """
        if motion_update is not None:
            # Record the action if we're recording
            if self._recording:
                self.recorded_actions.append(motion_update)

            # Publish to controller
            self.motion_pub.publish(motion_update)

        elif joint_motion_update is not None:
            # CheatCode uses Cartesian mode, but handle joint mode just in case
            self.node.get_logger().warn(
                "CheatCode sent joint motion update (unexpected)"
            )

    def run_insertion(
        self,
        cable_type: str,
        cable_name: str,
        on_action: Optional[Callable[[MotionUpdate], None]] = None,
        timeout_sec: float = 30.0,
    ) -> tuple[bool, list[MotionUpdate]]:
        """
        Run a cable insertion using CheatCode.

        Args:
            cable_type: Type of cable ("sfp_sc_cable" or "sfp_sc_cable_reversed")
            cable_name: Name of the spawned cable entity
            on_action: Optional callback called for each action (for recording)
            timeout_sec: Maximum time to wait for insertion

        Returns:
            Tuple of (success, list of MotionUpdate actions)
        """
        # Get task config
        config = TASK_CONFIGS.get(cable_type)
        if config is None:
            self.node.get_logger().error(f"Unknown cable type: {cable_type}")
            return False, []

        # Create task message with correct cable name
        task = config.to_task_msg()
        task.cable_name = cable_name

        # Reset recorded actions
        self.recorded_actions = []
        self._recording = True

        # Create custom move_robot callback that also calls on_action
        def move_robot_with_callback(
            motion_update: Optional[MotionUpdate] = None,
            joint_motion_update: Optional[JointMotionUpdate] = None,
        ):
            self._move_robot_callback(motion_update, joint_motion_update)
            if on_action and motion_update:
                on_action(motion_update)

        # Run insertion in thread with timeout
        result = [False]
        exception = [None]

        def run_insertion_thread():
            try:
                result[0] = self.policy.insert_cable(
                    task=task,
                    get_observation=lambda: None,  # CheatCode doesn't use observations
                    move_robot=move_robot_with_callback,
                    send_feedback=lambda msg: None,  # Ignore feedback
                )
            except Exception as e:
                exception[0] = e

        thread = threading.Thread(target=run_insertion_thread, daemon=True)
        thread.start()
        thread.join(timeout=timeout_sec)

        self._recording = False

        if thread.is_alive():
            self.node.get_logger().error(
                f"CheatCode insertion timed out after {timeout_sec}s"
            )
            return False, self.recorded_actions

        if exception[0]:
            self.node.get_logger().error(f"CheatCode exception: {exception[0]}")
            return False, self.recorded_actions

        return result[0], self.recorded_actions


def extract_action_from_motion_update(msg: MotionUpdate) -> dict:
    """
    Extract action dictionary from MotionUpdate message.

    Returns dict compatible with lerobot_robot_aic action format.
    """
    if msg.trajectory_generation_mode.mode == 1:  # MODE_VELOCITY
        # Velocity mode - use velocity field
        return {
            "linear.x": msg.velocity.linear.x,
            "linear.y": msg.velocity.linear.y,
            "linear.z": msg.velocity.linear.z,
            "angular.x": msg.velocity.angular.x,
            "angular.y": msg.velocity.angular.y,
            "angular.z": msg.velocity.angular.z,
        }
    else:
        # Position mode - compute velocity from pose delta
        # For now, return zeros since CheatCode uses position mode
        # In practice, we'd need to track previous pose and compute delta
        return {
            "linear.x": 0.0,
            "linear.y": 0.0,
            "linear.z": 0.0,
            "angular.x": 0.0,
            "angular.y": 0.0,
            "angular.z": 0.0,
        }
