"""Load the existing YAML configuration set used to build the lab scene."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


CONFIG_FILES = (
    "simulation.yaml",
    "robot.yaml",
    "tube.yaml",
    "rack.yaml",
    "layout.yaml",
    "gripper.yaml",
)


def load_configs(config_dir: Path) -> dict[str, dict[str, Any]]:
    """Load the Phase 2 configuration files as validated YAML mappings."""
    configs: dict[str, dict[str, Any]] = {}
    for filename in CONFIG_FILES:
        path = config_dir / filename
        with path.open("r", encoding="utf-8") as stream:
            value = yaml.safe_load(stream)
        if not isinstance(value, dict):
            raise ValueError(f"configuration must contain a YAML mapping: {path}")
        configs[path.stem] = value
    return configs
