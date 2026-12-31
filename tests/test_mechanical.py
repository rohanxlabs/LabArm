import math

import pytest

from tubesim.mechanical import (
    insertion_budget,
    rack_boxes,
    rack_hole_centers,
    transform_point,
    tube_mass_properties,
    v_groove_geometry,
)


def test_tube_mass_allocation_and_com_inertia():
    result = tube_mass_properties(0.013, 0.075, 0.0165, 0.006, 0.008)
    assert result.body_mass + result.cap_mass == pytest.approx(0.008)
    assert result.body_mass == pytest.approx(0.00708669671873362)
    assert result.cap_mass == pytest.approx(0.00091330328126638)
    assert result.com_z == pytest.approx(0.0421235978614111)
    assert result.inertia_com[0][0] == pytest.approx(4.74204710661193e-6)
    assert result.inertia_com[2][2] == pytest.approx(1.80787320473844e-7)


def test_showcase_tube_mass_properties_match_reduced_cap_geometry():
    result = tube_mass_properties(0.013, 0.075, 0.013, 0.006, 0.008)
    assert result.body_mass + result.cap_mass == pytest.approx(0.008)
    assert result.body_mass == pytest.approx(0.007407407407407407)
    assert result.cap_mass == pytest.approx(0.0005925925925925926)
    assert result.com_z == pytest.approx(0.0405)
    assert result.inertia_com[0][0] == pytest.approx(4.4585e-6)
    assert result.inertia_com[2][2] == pytest.approx(1.69e-7)


def test_ninety_degree_groove_tangency_and_envelope():
    result = v_groove_geometry(0.013, math.pi / 2)
    assert result["depth"] == pytest.approx(0.0091923881554251)
    assert result["mouth_width"] == pytest.approx(0.0183847763108502)
    assert result["contact_x"] == pytest.approx(0.00459619407771256)
    assert result["contact_y"] == pytest.approx(0.00459619407771256)


def test_insertion_candidate_pass_and_14mm_round_candidate_fail():
    candidate = insertion_budget(0.0005, 0.040, math.radians(1), 0.0015)
    failed = insertion_budget(0.0005, 0.040, math.radians(1), 0.0005)
    assert candidate["total_error"] == pytest.approx(0.0011982025971287)
    assert candidate["margin"] == pytest.approx(0.0003017974028713)
    assert candidate["passes"] is True
    assert failed["margin"] == pytest.approx(-0.0006982025971287)
    assert failed["passes"] is False


def test_rack_indexing_and_open_composite_collision_geometry():
    centers = rack_hole_centers(2, 4, 0.022)
    assert len(centers) == 8
    assert centers[0] == pytest.approx((-0.033, -0.011, 0.0))
    assert centers[-1] == pytest.approx((0.033, 0.011, 0.0))
    boxes = rack_boxes(2, 4, 0.022, 0.016, 0.005, 0.045, 0.045, 0.003, 0.048)
    assert sum(box.role == "support_pad" for box in boxes) == 8
    assert all(box.size[0] > 0 and box.size[1] > 0 and box.size[2] > 0 for box in boxes)
    # At each aperture centre, no rail/web occupies the open insertion guide volume.
    for x, y, _ in centers:
        for box in boxes:
            if box.role == "support_pad":
                continue
            assert not (abs(x - box.center[0]) < box.size[0] / 2 - 1e-12
                        and abs(y - box.center[1]) < box.size[1] / 2 - 1e-12)
    assert min(box.center[2] - box.size[2] / 2 for box in boxes
               if box.role != "support_pad") == pytest.approx(0.003)
    assert max(box.center[2] + box.size[2] / 2 for box in boxes
               if box.role != "support_pad") == pytest.approx(0.048)


def test_frame_transform_translation_rotation_and_unit_quaternion():
    result = transform_point((1.0, 2.0, 3.0),
                             (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)),
                             (1.0, 0.0, 0.0))
    assert result == pytest.approx((1.0, 3.0, 3.0))
    with pytest.raises(ValueError):
        transform_point((0.0, 0.0, 0.0), (2.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
