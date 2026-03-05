"""
Episode recorder for data collection.
Wraps LeRobot v3 dataset API for episode-by-episode recording.
"""

import json
import time
from pathlib import Path
from typing import Any, Optional
from dataclasses import dataclass, field

import numpy as np

from lerobot.datasets.lerobot_dataset import LeRobotDataset


# Feature definitions for AIC dataset (32-dim state with F/T)
AIC_FEATURES = {
    # State observations (32 dimensions total)
    "observation.state": {
        "dtype": "float32",
        "shape": (32,),
        "names": [
            "tcp_pose.position.x",
            "tcp_pose.position.y",
            "tcp_pose.position.z",
            "tcp_pose.orientation.x",
            "tcp_pose.orientation.y",
            "tcp_pose.orientation.z",
            "tcp_pose.orientation.w",
            "tcp_velocity.linear.x",
            "tcp_velocity.linear.y",
            "tcp_velocity.linear.z",
            "tcp_velocity.angular.x",
            "tcp_velocity.angular.y",
            "tcp_velocity.angular.z",
            "tcp_error.x",
            "tcp_error.y",
            "tcp_error.z",
            "tcp_error.rx",
            "tcp_error.ry",
            "tcp_error.rz",
            "joint_positions.0",
            "joint_positions.1",
            "joint_positions.2",
            "joint_positions.3",
            "joint_positions.4",
            "joint_positions.5",
            "joint_positions.6",
            "wrench.force.x",
            "wrench.force.y",
            "wrench.force.z",
            "wrench.torque.x",
            "wrench.torque.y",
            "wrench.torque.z",
        ],
    },
    # Actions (6 dimensions - Cartesian velocity)
    "action": {
        "dtype": "float32",
        "shape": (6,),
        "names": [
            "linear.x",
            "linear.y",
            "linear.z",
            "angular.x",
            "angular.y",
            "angular.z",
        ],
    },
    # Camera observations
    "observation.images.left_camera": {
        "dtype": "video",
        "shape": (256, 288, 3),
        "names": ["height", "width", "channels"],
    },
    "observation.images.center_camera": {
        "dtype": "video",
        "shape": (256, 288, 3),
        "names": ["height", "width", "channels"],
    },
    "observation.images.right_camera": {
        "dtype": "video",
        "shape": (256, 288, 3),
        "names": ["height", "width", "channels"],
    },
}

# Keys to extract state vector from observation dict
STATE_KEYS = [
    "tcp_pose.position.x",
    "tcp_pose.position.y",
    "tcp_pose.position.z",
    "tcp_pose.orientation.x",
    "tcp_pose.orientation.y",
    "tcp_pose.orientation.z",
    "tcp_pose.orientation.w",
    "tcp_velocity.linear.x",
    "tcp_velocity.linear.y",
    "tcp_velocity.linear.z",
    "tcp_velocity.angular.x",
    "tcp_velocity.angular.y",
    "tcp_velocity.angular.z",
    "tcp_error.x",
    "tcp_error.y",
    "tcp_error.z",
    "tcp_error.rx",
    "tcp_error.ry",
    "tcp_error.rz",
    "joint_positions.0",
    "joint_positions.1",
    "joint_positions.2",
    "joint_positions.3",
    "joint_positions.4",
    "joint_positions.5",
    "joint_positions.6",
    "wrench.force.x",
    "wrench.force.y",
    "wrench.force.z",
    "wrench.torque.x",
    "wrench.torque.y",
    "wrench.torque.z",
]

ACTION_KEYS = [
    "linear.x",
    "linear.y",
    "linear.z",
    "angular.x",
    "angular.y",
    "angular.z",
]


@dataclass
class EpisodeMetadata:
    """Metadata for a single episode."""
    episode_index: int
    cable_type: str
    board_offset: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    duration_sec: float = 0.0
    num_frames: int = 0
    timestamp: str = ""


class EpisodeRecorder:
    """
    Recorder for data collection episodes.

    Wraps LeRobot dataset API and provides:
    - Episode start/stop tracking
    - Frame buffering
    - Automatic save/discard
    - Metadata tracking
    """

    def __init__(
        self,
        output_dir: Path,
        repo_id: str = "local/aic_demos",
        fps: int = 20,
        task_description: str = "Insert cable connector into port",
        resume: bool = False,
    ):
        """
        Initialize episode recorder.

        Args:
            output_dir: Directory to save dataset
            repo_id: LeRobot repository ID
            fps: Frames per second for recording
            task_description: Task description string
            resume: Whether to resume from existing dataset
        """
        self.output_dir = Path(output_dir)
        self.repo_id = repo_id
        self.fps = fps
        self.task_description = task_description

        self.dataset: Optional[LeRobotDataset] = None
        self.episode_start_time: Optional[float] = None
        self.current_metadata: Optional[EpisodeMetadata] = None
        self.frame_count = 0

        # Initialize or load dataset
        if resume and (self.output_dir / "meta" / "info.json").exists():
            self._load_existing_dataset()
        else:
            self._create_new_dataset()

    def _create_new_dataset(self):
        """Create a new LeRobot dataset."""
        self.dataset = LeRobotDataset.create(
            repo_id=self.repo_id,
            fps=self.fps,
            root=self.output_dir,
            features=AIC_FEATURES,
            robot_type="ur5e_aic",
            use_videos=True,
        )
        # Start image writer for async image saving
        self.dataset.start_image_writer(num_processes=0, num_threads=4)

    def _load_existing_dataset(self):
        """Load existing dataset for resuming."""
        self.dataset = LeRobotDataset(
            repo_id=self.repo_id,
            root=self.output_dir,
        )

    @property
    def num_episodes(self) -> int:
        """Number of episodes recorded so far."""
        if self.dataset is None:
            return 0
        return self.dataset.meta.total_episodes

    def start_episode(self, cable_type: str, board_offset: list[float] = None):
        """
        Start recording a new episode.

        Args:
            cable_type: Type of cable being used
            board_offset: [dx, dy, dz, dyaw] task board perturbation
        """
        if self.dataset is None:
            raise RuntimeError("Dataset not initialized")

        self.episode_start_time = time.time()
        self.frame_count = 0
        self.current_metadata = EpisodeMetadata(
            episode_index=self.num_episodes,
            cable_type=cable_type,
            board_offset=board_offset or [0.0, 0.0, 0.0, 0.0],
            timestamp=time.strftime("%Y-%m-%dT%H:%M:%S"),
        )

        # Create episode buffer
        self.dataset.episode_buffer = self.dataset.create_episode_buffer()

    def add_frame(
        self,
        observation: dict[str, Any],
        action: dict[str, float],
    ):
        """
        Add a frame to the current episode.

        Args:
            observation: Observation dict from lerobot_robot_aic
            action: Action dict with linear.x/y/z, angular.x/y/z
        """
        if self.dataset is None or self.dataset.episode_buffer is None:
            raise RuntimeError("Episode not started")

        # Extract state vector
        state = np.array([observation.get(k, 0.0) for k in STATE_KEYS], dtype=np.float32)

        # Extract action vector
        action_vec = np.array([action.get(k, 0.0) for k in ACTION_KEYS], dtype=np.float32)

        # Build frame dict
        frame = {
            "observation.state": state,
            "action": action_vec,
            "task": self.task_description,
        }

        # Add camera images
        for cam_key in ["left_camera", "center_camera", "right_camera"]:
            if cam_key in observation:
                frame[f"observation.images.{cam_key}"] = observation[cam_key]

        # Add frame to dataset
        self.dataset.add_frame(frame)
        self.frame_count += 1

    def save_episode(self) -> bool:
        """
        Save the current episode to disk.

        Returns:
            True if episode was saved successfully
        """
        if self.dataset is None or self.dataset.episode_buffer is None:
            return False

        if self.frame_count == 0:
            return False

        # Update metadata
        if self.current_metadata and self.episode_start_time:
            self.current_metadata.duration_sec = time.time() - self.episode_start_time
            self.current_metadata.num_frames = self.frame_count

        try:
            # Save episode using LeRobot API
            self.dataset.save_episode()
            return True
        except Exception as e:
            print(f"Error saving episode: {e}")
            return False

    def discard_episode(self):
        """Discard the current episode without saving."""
        if self.dataset is not None:
            self.dataset.clear_episode_buffer()

        self.episode_start_time = None
        self.current_metadata = None
        self.frame_count = 0

    @property
    def episode_duration(self) -> float:
        """Duration of current episode in seconds."""
        if self.episode_start_time is None:
            return 0.0
        return time.time() - self.episode_start_time

    def finalize(self):
        """
        Finalize the dataset after all episodes are recorded.

        This must be called at the end to properly close all writers
        and ensure the dataset is valid.
        """
        if self.dataset is not None:
            self.dataset.finalize()

    def get_stats(self) -> dict:
        """Get current dataset statistics."""
        if self.dataset is None:
            return {}

        return {
            "total_episodes": self.dataset.meta.total_episodes,
            "total_frames": self.dataset.meta.total_frames,
            "fps": self.fps,
        }


def observation_to_dict(obs: dict) -> dict:
    """
    Convert lerobot_robot_aic observation to flat dict for state extraction.

    The lerobot_robot_aic returns observations as a dict with nested keys.
    This function flattens it for compatibility with STATE_KEYS.
    """
    # The observation from lerobot_robot_aic is already flat with keys like
    # "tcp_pose.position.x", so we can use it directly
    return obs
