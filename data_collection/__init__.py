"""
Data collection package for AIC cable insertion task.

This package provides automated data collection using the CheatCode oracle
policy, storing episodes in LeRobot v3 format for ACT model training.
"""

from .gazebo_interface import GazeboInterface, set_task_board_pose
from .cheatcode_runner import CheatCodeRunner, TaskConfig
from .episode_recorder import EpisodeRecorder
from .progress import ProgressTracker, CollectionProgress

__all__ = [
    "GazeboInterface",
    "set_task_board_pose",
    "CheatCodeRunner",
    "TaskConfig",
    "EpisodeRecorder",
    "ProgressTracker",
    "CollectionProgress",
]
