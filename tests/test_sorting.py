"""Headless sorting integration test."""

from pathlib import Path

from tubesim.config import load_configs
from tubesim.model.scene_builder import build_scene
from tubesim.simulation.sorting import Sorter


ROOT = Path(__file__).resolve().parents[1]


def test_one_seed_sorts_all_tubes() -> None:
    configs = load_configs(ROOT / "configs")
    configs["seed"] = 1
    scene = build_scene(configs, ROOT / "configs")

    results = Sorter(scene, configs).run()

    assert len(results) == len(scene.tube_placements)
    assert all(result["ok"] for result in results)
