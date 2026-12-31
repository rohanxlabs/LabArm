from pathlib import Path

import mujoco
import mujoco_menagerie
import numpy as np
import pytest
from collections import Counter

from tubesim.config import load_configs
from tubesim.model.scene_builder import SceneBundle, build_scene
from tubesim.simulation.runtime import reset_simulation, run_headless


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def scene_and_configs() -> tuple[SceneBundle, dict]:
    configs = load_configs(ROOT / "configs")
    return build_scene(configs, ROOT / "configs"), configs


def _id(model: mujoco.MjModel, obj: mujoco.mjtObj, name: str) -> int:
    result = mujoco.mj_name2id(model, obj, name)
    assert result >= 0, f"missing {obj}: {name}"
    return result


def _body_name(model: mujoco.MjModel, geom_id: int) -> str:
    body_id = int(model.geom_bodyid[geom_id])
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""


def test_menagerie_panda_and_integrated_model_preserve_original_mechanisms(scene_and_configs):
    scene, _ = scene_and_configs
    source = mujoco_menagerie.load("franka_emika_panda", entry="panda")
    model = scene.model
    assert source.nq == source.nv == 9
    assert source.nu == 8
    assert source.ntendon == 1
    assert source.neq == 1
    assert model.nq == 65
    assert model.nv == 57
    assert model.nu == source.nu
    assert model.ntendon == source.ntendon
    assert model.neq == source.neq
    assert _id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "actuator8") >= 0
    assert model.actuator_trntype[7] == mujoco.mjtTrn.mjTRN_TENDON
    tendon_id = _id(model, mujoco.mjtObj.mjOBJ_TENDON, "split")
    assert model.actuator_trnid[7, 0] == tendon_id
    assert model.eq_type[0] == mujoco.mjtEq.mjEQ_JOINT
    finger_joint_ids = {
        _id(model, mujoco.mjtObj.mjOBJ_JOINT, "finger_joint1"),
        _id(model, mujoco.mjtObj.mjOBJ_JOINT, "finger_joint2"),
    }
    assert {int(model.eq_obj1id[0]), int(model.eq_obj2id[0])} == finger_joint_ids
    assert np.array_equal(model.jnt_range[:source.njnt], source.jnt_range)
    assert np.array_equal(model.actuator_trnid, source.actuator_trnid)
    assert np.array_equal(model.actuator_gainprm, source.actuator_gainprm)
    for name in [*(f"joint{i}" for i in range(1, 8)), "finger_joint1", "finger_joint2"]:
        assert _id(model, mujoco.mjtObj.mjOBJ_JOINT, name) >= 0
    assert _id(model, mujoco.mjtObj.mjOBJ_SITE, "labarm_tcp") >= 0
    assert source.nsite == 0  # upstream site was not assumed; LabArm adds its configured TCP


def test_eight_independent_tubes_have_one_free_joint_and_two_collision_geoms(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    assert len(scene.tube_placements) == 8
    assert Counter(item.category for item in scene.tube_placements) == {
        "LAVENDER": 2, "LIGHT_BLUE": 2, "RED": 2, "GREEN": 2
    }
    assert sum(name.startswith("tube_") for name in (mujoco.mj_id2name(
        model, mujoco.mjtObj.mjOBJ_BODY, i) or "" for i in range(model.nbody))) == 8
    for tube in scene.tube_placements:
        body_id = _id(model, mujoco.mjtObj.mjOBJ_BODY, tube.body_name)
        joint_id = _id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{tube.body_name}_free")
        assert model.body_jntnum[body_id] == 1
        assert model.jnt_bodyid[joint_id] == body_id
        assert model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE
        body_geom = _id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{tube.body_name}_body_geom")
        cap_geom = _id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{tube.body_name}_cap_geom")
        assert model.geom_bodyid[body_geom] == body_id == model.geom_bodyid[cap_geom]
        assert model.geom_type[body_geom] == model.geom_type[cap_geom] == mujoco.mjtGeom.mjGEOM_CYLINDER
        assert model.geom_rgba[cap_geom] == pytest.approx(
            configs["tube"]["categories"][tube.category]["cap_color"]
        )
        assert model.geom_size[cap_geom] == pytest.approx(
            [
                configs["tube"]["dimensions"]["cap_diameter"] / 2,
                configs["tube"]["dimensions"]["cap_height"] / 2,
                0.0,
            ]
        )
        assert model.geom_pos[cap_geom][2] == pytest.approx(
            configs["tube"]["dimensions"]["body_length"]
            + configs["tube"]["dimensions"]["cap_height"] / 2
        )
        assert model.body_mass[body_id] == pytest.approx(
            configs["tube"]["physical_properties"]["mass"]
        )
        assert model.body_ipos[body_id] == pytest.approx(
            configs["tube"]["physical_properties"]["com_offset"]
        )
        assert model.body_inertia[body_id] == pytest.approx(
            configs["tube"]["physical_properties"]["inertia_com"]
        )


def test_rack_capacity_and_explicit_open_collision_components(scene_and_configs):
    scene, _ = scene_and_configs
    model = scene.model
    input_pads = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
        for i in range(model.ngeom)
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith(
            "input_rack_support_pad_"
        )
    ]
    assert len(input_pads) == 8
    for name in ("output_lavender", "output_light_blue", "output_red", "output_green"):
        pads = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
            for i in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith(
                f"{name}_support_pad_"
            )
        ]
        assert len(pads) == 4
    assert len(scene.rack_layout.holes["input_rack"]) == 8
    assert sum(len(scene.rack_layout.holes[name]) for name in (
        "output_lavender", "output_light_blue", "output_red", "output_green"
    )) == 16
    # At every aperture centre, no wall/web collision box spans the guide passage.
    for rack_name, holes in scene.rack_layout.holes.items():
        rack_id = _id(model, mujoco.mjtObj.mjOBJ_BODY, rack_name)
        for geom_id in range(model.ngeom):
            if model.geom_bodyid[geom_id] != rack_id:
                continue
            geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            if "support_pad" in geom_name:
                continue
            center = model.geom_pos[geom_id]
            halfsize = model.geom_size[geom_id]
            for hole_x, hole_y, _ in holes:
                assert not (
                    abs(hole_x - center[0]) < halfsize[0] - 1e-12
                    and abs(hole_y - center[1]) < halfsize[1] - 1e-12
                ), f"rack collision box {geom_name} blocks an aperture"


def test_input_pitch_override_leaves_output_rack_spacing_unchanged(scene_and_configs):
    scene, configs = scene_and_configs
    rack_config = configs["rack"]
    input_pitch = rack_config["racks"]["input"]["pitch"]
    output_pitch = rack_config["geometry"]["pitch"]
    assert input_pitch == pytest.approx(0.027)
    assert output_pitch == pytest.approx(0.022)
    input_holes = np.asarray(scene.rack_layout.holes["input_rack"]).reshape(2, 4, 3)
    assert np.diff(input_holes[0, :, 0]) == pytest.approx([input_pitch] * 3)
    assert input_holes[1, 0, 1] - input_holes[0, 0, 1] == pytest.approx(input_pitch)
    for rack_name in (
        "output_lavender", "output_light_blue", "output_red", "output_green"
    ):
        output_holes = np.asarray(scene.rack_layout.holes[rack_name])
        assert np.diff(output_holes[:, 0]) == pytest.approx([output_pitch] * 3)


def test_initial_tubes_are_seated_without_interpenetration_and_reset_is_repeatable(scene_and_configs):
    scene, configs = scene_and_configs
    model = scene.model
    data = mujoco.MjData(model)
    reset_simulation(scene, data, configs)
    for index, expected in enumerate(configs["robot"]["workspace"]["home_position"], start=1):
        joint_id = _id(model, mujoco.mjtObj.mjOBJ_JOINT, f"joint{index}")
        assert data.qpos[model.jnt_qposadr[joint_id]] == pytest.approx(expected)
    tube_support_contacts: set[str] = set()
    for index in range(data.ncon):
        contact = data.contact[index]
        assert contact.dist >= -1e-6
        geom_names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            for geom_id in (contact.geom1, contact.geom2)
        ]
        tube_geom = next((name for name in geom_names if name.startswith("tube_")), None)
        if tube_geom and any("input_rack_support_pad_" in name for name in geom_names):
            tube_support_contacts.add(tube_geom.split("_")[0] + "_" + tube_geom.split("_")[1])
    assert tube_support_contacts == {f"tube_{index:02d}" for index in range(8)}
    initial = data.qpos.copy()
    for _ in range(250):
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
    reset_simulation(scene, data, configs)
    assert np.array_equal(initial, data.qpos)
    assert data.time == 0.0


def test_headless_smoke_advances_two_seconds_and_resets(scene_and_configs):
    scene, configs = scene_and_configs
    result = run_headless(scene, configs, duration=2.0)
    assert result.steps == 1000
    assert result.simulated_seconds == pytest.approx(2.0)
    assert result.contacts_at_reset > 0
    assert result.reset_deterministic is True


def test_v_groove_visuals_and_collision_faces_are_attached_to_original_fingers(scene_and_configs):
    scene, _ = scene_and_configs
    model = scene.model
    for finger in ("left_finger", "right_finger"):
        body_id = _id(model, mujoco.mjtObj.mjOBJ_BODY, finger)
        finger_geoms = [
            geom_id for geom_id in range(model.ngeom)
            if model.geom_bodyid[geom_id] == body_id
        ]
        stock_pads = [
            geom_id for geom_id in finger_geoms
            if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_BOX
            and not (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or "")
            .startswith(f"{finger}_v_contact_")
        ]
        assert len(stock_pads) == 5
        assert all(model.geom_contype[geom_id] == 0 for geom_id in stock_pads)
        assert all(model.geom_conaffinity[geom_id] == 0 for geom_id in stock_pads)

        structural_meshes = [
            geom_id for geom_id in finger_geoms
            if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_MESH
            and model.geom_contype[geom_id] != 0
        ]
        assert structural_meshes
        visual_meshes = [
            geom_id for geom_id in finger_geoms
            if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_MESH
            and model.geom_contype[geom_id] == 0
        ]
        assert visual_meshes

        visual_id = _id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{finger}_v_visual")
        assert model.geom_bodyid[visual_id] == body_id
        assert model.geom_contype[visual_id] == 0
        assert model.geom_conaffinity[visual_id] == 0
        for side in ("negative_x", "positive_x"):
            contact_id = _id(model, mujoco.mjtObj.mjOBJ_GEOM, f"{finger}_v_contact_{side}")
            assert model.geom_bodyid[contact_id] == body_id
            assert model.geom_contype[contact_id] != 0
            assert model.geom_conaffinity[contact_id] != 0
