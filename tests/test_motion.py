"""Headless physical approach, hold, and return-home acceptance test."""

from pathlib import Path

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.simulation.runtime import run_headless_motion_demo


def test_headless_motion_demo_reaches_target_returns_home_and_preserves_tubes():
    root = Path(__file__).resolve().parents[1]
    configs = load_configs(root / "configs")
    scene = build_scene(configs, root / "configs")
    result = run_headless_motion_demo(scene, configs)
    demo = configs["robot"]["motion_demo"]
    assert result.position_error <= demo["position_tolerance"]
    assert result.orientation_error <= demo["orientation_tolerance"]
    assert result.home_joint_error <= demo["home_joint_tolerance"]
    assert result.max_tube_translation <= demo["tube_translation_tolerance"]
    assert result.max_tube_orientation <= demo["tube_orientation_tolerance"]
    assert result.contact_events == ()
