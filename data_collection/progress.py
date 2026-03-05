"""
Progress tracking and checkpointing for data collection.
Enables resuming data collection after interruption.
"""

import json
import time
from pathlib import Path
from dataclasses import dataclass, field, asdict
from typing import Optional


@dataclass
class CollectionProgress:
    """Tracks progress of data collection."""

    episodes_collected: int = 0
    per_connector_counts: dict[str, int] = field(
        default_factory=lambda: {"sfp_sc_cable": 0, "sfp_sc_cable_reversed": 0}
    )
    total_timeouts: int = 0
    total_failures: int = 0
    last_episode_timestamp: str = ""
    dataset_path: str = ""
    started_at: str = ""
    last_updated_at: str = ""


class ProgressTracker:
    """
    Tracks and persists data collection progress.

    Enables resuming collection after crashes or interruptions.
    """

    def __init__(self, progress_file: Path):
        """
        Initialize progress tracker.

        Args:
            progress_file: Path to progress.json file
        """
        self.progress_file = Path(progress_file)
        self.progress = CollectionProgress()

    def exists(self) -> bool:
        """Check if progress file exists."""
        return self.progress_file.exists()

    def load(self) -> CollectionProgress:
        """Load progress from file."""
        if not self.exists():
            return self.progress

        try:
            with open(self.progress_file, "r") as f:
                data = json.load(f)
                self.progress = CollectionProgress(
                    episodes_collected=data.get("episodes_collected", 0),
                    per_connector_counts=data.get(
                        "per_connector_counts",
                        {"sfp_sc_cable": 0, "sfp_sc_cable_reversed": 0},
                    ),
                    total_timeouts=data.get("total_timeouts", 0),
                    total_failures=data.get("total_failures", 0),
                    last_episode_timestamp=data.get("last_episode_timestamp", ""),
                    dataset_path=data.get("dataset_path", ""),
                    started_at=data.get("started_at", ""),
                    last_updated_at=data.get("last_updated_at", ""),
                )
        except (json.JSONDecodeError, KeyError) as e:
            print(f"Warning: Could not load progress file: {e}")
            # Start fresh if file is corrupted
            self.progress = CollectionProgress()

        return self.progress

    def save(self):
        """Save progress to file."""
        self.progress.last_updated_at = time.strftime("%Y-%m-%dT%H:%M:%S")

        # Ensure parent directory exists
        self.progress_file.parent.mkdir(parents=True, exist_ok=True)

        with open(self.progress_file, "w") as f:
            json.dump(asdict(self.progress), f, indent=2)

    def update(
        self,
        episodes_collected: Optional[int] = None,
        per_connector_counts: Optional[dict[str, int]] = None,
        timeout: bool = False,
        failure: bool = False,
    ):
        """
        Update progress.

        Args:
            episodes_collected: New total episode count
            per_connector_counts: Updated per-connector counts
            timeout: Increment timeout counter
            failure: Increment failure counter
        """
        if episodes_collected is not None:
            self.progress.episodes_collected = episodes_collected

        if per_connector_counts is not None:
            self.progress.per_connector_counts = per_connector_counts

        if timeout:
            self.progress.total_timeouts += 1

        if failure:
            self.progress.total_failures += 1

        self.progress.last_episode_timestamp = time.strftime("%Y-%m-%dT%H:%M:%S")

    def start_collection(self, dataset_path: str):
        """Mark the start of a collection session."""
        if not self.progress.started_at:
            self.progress.started_at = time.strftime("%Y-%m-%dT%H:%M:%S")
        self.progress.dataset_path = dataset_path
        self.save()

    def select_connector_type(self) -> str:
        """
        Select the connector type with fewest collected episodes.

        This ensures balanced distribution across connector types.

        Returns:
            Connector type string ("sfp_sc_cable" or "sfp_sc_cable_reversed")
        """
        counts = self.progress.per_connector_counts
        return min(counts, key=counts.get)

    def increment_connector_count(self, connector_type: str):
        """Increment the count for a specific connector type."""
        if connector_type in self.progress.per_connector_counts:
            self.progress.per_connector_counts[connector_type] += 1

    def get_summary(self) -> str:
        """Get a human-readable summary of progress."""
        p = self.progress
        lines = [
            f"Episodes collected: {p.episodes_collected}",
            f"Per connector: {p.per_connector_counts}",
            f"Timeouts: {p.total_timeouts}",
            f"Failures: {p.total_failures}",
        ]
        if p.started_at:
            lines.append(f"Started: {p.started_at}")
        if p.last_updated_at:
            lines.append(f"Last updated: {p.last_updated_at}")
        return "\n".join(lines)
