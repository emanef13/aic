#!/usr/bin/env python3
"""
Automated data collection pipeline for AIC cable insertion.

Collects episodes using CheatCode oracle policy and stores in LeRobot v3 format.

Usage:
    # Start environment first:
    distrobox enter -r aic_eval -- /entrypoint.sh ground_truth:=true start_aic_engine:=false

    # Then run collection:
    distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
        --output ./aic_demos --episodes 50

    # Resume after interruption:
    distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
        --output ./aic_demos --episodes 50 --resume
"""

import argparse
import math
import random
import sys
import time
from pathlib import Path
from threading import Thread

import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from tf2_ros import Buffer, TransformListener

from aic_control_interfaces.msg import MotionUpdate

# Local imports
from gazebo_interface import (
    GazeboInterface,
    generate_cable_urdf,
    set_task_board_pose,
    CABLE_CONFIGS,
)
from cheatcode_runner import CheatCodeRunner, extract_action_from_motion_update
from episode_recorder import EpisodeRecorder
from progress import ProgressTracker


class DataCollectionNode(Node):
    """ROS 2 node for data collection with TF buffer."""

    def __init__(self):
        super().__init__("data_collection_node")

        # Initialize TF buffer (required by CheatCode)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Publisher for robot motion commands
        self.motion_pub = self.create_publisher(
            MotionUpdate, "/aic_controller/pose_commands", 10
        )

        self.get_logger().info("Data collection node initialized")


def load_config(config_path: Path) -> dict:
    """Load configuration from YAML file."""
    with open(config_path, "r") as f:
        return yaml.safe_load(f)


def sample_board_perturbation(config: dict) -> tuple[float, float, float, float]:
    """
    Sample random perturbation for task board pose.

    Returns:
        Tuple of (dx, dy, dz, dyaw) in meters and radians
    """
    rand = config.get("randomization", {})

    if not rand.get("enable_board_randomization", True):
        return 0.0, 0.0, 0.0, 0.0

    xy_std = rand.get("board_xy_std_m", 0.003)
    z_std = rand.get("board_z_std_m", 0.001)
    yaw_std_deg = rand.get("board_yaw_std_deg", 2.0)

    dx = random.gauss(0, xy_std)
    dy = random.gauss(0, xy_std)
    dz = random.gauss(0, z_std)
    dyaw = math.radians(random.gauss(0, yaw_std_deg))

    return dx, dy, dz, dyaw


def get_gripper_pose(tf_buffer: Buffer) -> tuple[float, float, float, float, float, float, float]:
    """
    Get current gripper TCP pose from TF.

    Returns:
        Tuple of (x, y, z, qw, qx, qy, qz)
    """
    from rclpy.time import Time

    try:
        tf = tf_buffer.lookup_transform("world", "gripper/tcp", Time())
        t = tf.transform.translation
        r = tf.transform.rotation
        return t.x, t.y, t.z, r.w, r.x, r.y, r.z
    except Exception:
        # Return default pose if TF not available
        return 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0


def main():
    parser = argparse.ArgumentParser(
        description="Automated data collection for AIC cable insertion"
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="Output directory for dataset",
    )
    parser.add_argument(
        "--episodes",
        type=int,
        default=50,
        help="Number of episodes to collect",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Resume from existing progress",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path(__file__).parent / "config.yaml",
        help="Path to config file",
    )
    args = parser.parse_args()

    # Load configuration
    config = load_config(args.config)

    # Initialize ROS 2
    rclpy.init()
    node = DataCollectionNode()

    # Start executor in background thread
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor_thread = Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    # Wait for node to be ready
    time.sleep(2.0)

    robot = None  # Will be initialized later
    try:
        # Initialize components
        node.get_logger().info("Initializing Gazebo interface...")
        gazebo = GazeboInterface.create(node)

        node.get_logger().info("Initializing CheatCode runner...")
        cheatcode = CheatCodeRunner(node, node.motion_pub)

        node.get_logger().info("Initializing episode recorder...")
        recorder = EpisodeRecorder(
            output_dir=args.output,
            fps=config.get("fps", 20),
            task_description=config.get("task_description", "Insert cable connector into port"),
            resume=args.resume,
        )

        node.get_logger().info("Initializing progress tracker...")
        progress = ProgressTracker(args.output / "progress.json")

        # Resume or start fresh
        if args.resume and progress.exists():
            progress.load()
            start_episode = progress.progress.episodes_collected
            node.get_logger().info(f"Resuming from episode {start_episode}")
        else:
            start_episode = 0
            progress.start_collection(str(args.output))

        # Set controller to Cartesian mode
        node.get_logger().info("Setting Cartesian control mode...")
        if not gazebo.set_cartesian_mode():
            node.get_logger().error("Failed to set Cartesian mode")
            return 1

        # Tare F/T sensor
        node.get_logger().info("Taring F/T sensor...")
        gazebo.tare_ft_sensor()

        # Get task board default pose from config
        board_config = config.get("task_board", {})
        board_x = board_config.get("x", 0.15)
        board_y = board_config.get("y", -0.2)
        board_z = board_config.get("z", 1.14)
        board_yaw = board_config.get("yaw", math.pi)

        timeout_sec = config.get("episode_timeout_sec", 30)
        settle_sec = config.get("settle_pause_sec", 0.5)

        # Create robot interface for observations (once, outside the loop)
        from lerobot_robot_aic import AICRobotAICController, AICRobotAICControllerConfig
        node.get_logger().info("Initializing robot interface for observations...")
        robot_config = AICRobotAICControllerConfig(id="aic_collector")
        robot = AICRobotAICController(config=robot_config)
        robot.connect(calibrate=False)

        # Main collection loop
        for episode_idx in range(start_episode, args.episodes):
            node.get_logger().info(f"\n{'='*50}")
            node.get_logger().info(f"Episode {episode_idx + 1}/{args.episodes}")
            node.get_logger().info(f"{'='*50}")

            # 1. SELECT CONNECTOR TYPE (balance distribution)
            cable_type = progress.select_connector_type()
            cable_name = f"cable_{episode_idx}"
            node.get_logger().info(f"Cable type: {cable_type}")

            # 2. RANDOMIZE SCENE
            dx, dy, dz, dyaw = sample_board_perturbation(config)
            board_offset = [dx, dy, dz, dyaw]

            if any(abs(v) > 1e-6 for v in board_offset):
                node.get_logger().info(
                    f"Board perturbation: dx={dx*1000:.1f}mm dy={dy*1000:.1f}mm "
                    f"dz={dz*1000:.1f}mm dyaw={math.degrees(dyaw):.2f}deg"
                )
                success = set_task_board_pose(
                    board_x + dx,
                    board_y + dy,
                    board_z + dz,
                    yaw=board_yaw + dyaw,
                )
                if not success:
                    node.get_logger().warn("Failed to set board pose (continuing anyway)")

            # 3. SPAWN CONNECTOR
            node.get_logger().info(f"Spawning {cable_name}...")

            # Generate cable URDF
            urdf_content = generate_cable_urdf(
                cable_type=cable_type,
                cable_name=cable_name,
                attach_to_gripper=True,
                ground_truth=True,
            )
            if urdf_content is None:
                node.get_logger().error("Failed to generate cable URDF")
                progress.update(failure=True)
                progress.save()
                continue

            # Get gripper pose for spawn
            gx, gy, gz, gqw, gqx, gqy, gqz = get_gripper_pose(node._tf_buffer)

            # Spawn cable
            success = gazebo.spawn_cable(
                name=cable_name,
                cable_type=cable_type,
                gripper_x=gx,
                gripper_y=gy,
                gripper_z=gz,
                gripper_qw=gqw,
                gripper_qx=gqx,
                gripper_qy=gqy,
                gripper_qz=gqz,
                urdf_content=urdf_content,
            )
            if not success:
                node.get_logger().error("Failed to spawn cable")
                progress.update(failure=True)
                progress.save()
                continue

            # Wait for physics to settle
            time.sleep(settle_sec)

            # 4. START RECORDING
            node.get_logger().info("Starting episode recording...")
            recorder.start_episode(cable_type=cable_type, board_offset=board_offset)

            # 5. RUN CHEATCODE
            node.get_logger().info("Running CheatCode insertion...")

            def on_action(motion_update: MotionUpdate):
                """Record frame when action is sent."""
                try:
                    obs = robot.get_observation()
                    if obs:
                        action = extract_action_from_motion_update(motion_update)
                        recorder.add_frame(obs, action)
                except Exception as e:
                    node.get_logger().warn(f"Failed to record frame: {e}")

            success, actions = cheatcode.run_insertion(
                cable_type=cable_type,
                cable_name=cable_name,
                on_action=on_action,
                timeout_sec=timeout_sec,
            )

            # 6. SAVE OR DISCARD
            if success:
                node.get_logger().info(
                    f"Insertion successful ({recorder.episode_duration:.1f}s, "
                    f"{recorder.frame_count} frames)"
                )
                if recorder.save_episode():
                    progress.increment_connector_count(cable_type)
                    progress.update(episodes_collected=episode_idx + 1)
                    node.get_logger().info("Episode saved")
                else:
                    node.get_logger().error("Failed to save episode")
                    progress.update(failure=True)
            else:
                node.get_logger().warn("Insertion timed out or failed, discarding episode")
                recorder.discard_episode()
                progress.update(timeout=True)

            # 7. CLEANUP
            node.get_logger().info("Cleaning up...")
            gazebo.delete_entity(cable_name)
            gazebo.home_robot()
            time.sleep(settle_sec)

            # 8. CHECKPOINT
            progress.save()
            node.get_logger().info(f"Progress: {progress.get_summary()}")

        # Finalize
        node.get_logger().info("\n" + "="*50)
        node.get_logger().info("Data collection complete!")
        node.get_logger().info("="*50)
        node.get_logger().info(progress.get_summary())

        recorder.finalize()
        node.get_logger().info(f"Dataset saved to: {args.output}")

        return 0

    except KeyboardInterrupt:
        node.get_logger().info("\nInterrupted by user")
        progress.save()
        return 1

    except Exception as e:
        node.get_logger().error(f"Error: {e}")
        import traceback
        traceback.print_exc()
        return 1

    finally:
        # Cleanup
        if robot is not None:
            try:
                robot.disconnect()
            except Exception:
                pass
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
