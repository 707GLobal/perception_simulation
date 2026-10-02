import time

import numpy as np
import pytest

from lidar_sim.lidar_simulator import (
    LidarConfig,
    LidarSimulator,
    angle_judge,
    distance_judge,
    front,
    judge,
    lidar_to_world,
    load_track_yaml,
    normalize_cone,
    occlusion_judge,
    world_to_lidar,
)


def test_coordinate_round_trip():
    pose = [1.0, 2.0, 0.0, np.pi / 4.0]
    point = np.array([5.0, 3.0, 0.0])

    lidar_point = world_to_lidar(point, pose)
    assert np.allclose(lidar_to_world(lidar_point, pose), point)


def test_visibility_gates():
    origin = np.zeros(3)

    assert front(origin, 0.0, [5.0, 0.0, 0.0]) is True
    assert angle_judge(origin, 0.0, [5.0, 0.0, 0.0]) is True
    assert angle_judge(origin, 0.0, [0.0, 5.0, 0.0]) is False
    assert distance_judge(origin, [5.0, 0.0, 0.0]) is True
    assert distance_judge(origin, [1.0, 0.0, 0.0]) is False


def test_cone_aabb_occlusion():
    origin = np.zeros(3)

    assert (
        occlusion_judge(
            origin,
            [5.0, 0.0, -2.0],
            [{"position": [2.5, 0.0, -1.1], "color": "yellow"}],
        )
        is True
    )
    assert (
        occlusion_judge(
            origin,
            [5.0, 0.0, -2.0],
            [{"position": [2.5, 0.2, -1.1], "color": "yellow"}],
        )
        is False
    )


def test_scan_is_reproducible():
    cones = [
        {"position": [5.0, 0.0, 0.0], "color": "yellow"},
        {"position": [8.0, 1.0, 0.0], "color": "blue"},
        {"position": [-5.0, 0.0, 0.0], "color": "red"},
    ]
    config = LidarConfig(ground_points_min=10, ground_points_max=10)

    scan1 = LidarSimulator(config, seed=7).simulate_scan(cones, [0.0, 0.0, 0.0])
    scan2 = LidarSimulator(config, seed=7).simulate_scan(cones, [0.0, 0.0, 0.0])

    assert len(scan1["visible_cones"]) == 2
    assert scan1["point_cloud"].shape[1] == 3
    assert np.allclose(scan1["point_cloud"], scan2["point_cloud"])


def test_vectorized_visibility_matches_reference_occlusion():
    rng = np.random.default_rng(19)
    cones = [
        {
            "position": [
                float(rng.uniform(-5.0, 20.0)),
                float(rng.uniform(-10.0, 10.0)),
                0.0,
            ],
            "color": "blue" if index % 2 == 0 else "yellow",
        }
        for index in range(80)
    ]
    config = LidarConfig(
        fov_deg=360.0,
        max_range=20.0,
        center_noise_std=0.0,
        include_ground=False,
        enable_occlusion=True,
    )
    simulator = LidarSimulator(config, seed=7)
    lidar_cones = simulator.transform_cones_to_lidar(
        cones,
        [1.5, -2.0, 0.0, 0.7],
    )

    expected_indices = []
    origin = np.zeros(3)
    for index, cone in enumerate(lidar_cones):
        if not judge(
            origin,
            0.0,
            cone.position,
            None,
            config.fov_deg,
            config.min_range,
            config.max_range,
        ):
            continue
        obstacles = [
            other
            for other_index, other in enumerate(lidar_cones)
            if other_index != index
        ]
        if not occlusion_judge(origin, cone.position, obstacles):
            expected_indices.append(index)
    expected_indices.sort(
        key=lambda index: np.linalg.norm(lidar_cones[index].position[:2])
    )

    actual_indices = [
        cone["index"]
        for cone in simulator.visible_cones(
            cones,
            [1.5, -2.0, 0.0, 0.7],
        )
    ]
    assert actual_indices == expected_indices


def test_large_track_visibility_meets_realtime_budget():
    angles = np.linspace(-np.pi / 2.0, np.pi / 2.0, 531)
    radii = 4.0 + 15.0 * ((np.arange(531) % 31) / 30.0)
    cones = [
        {
            "position": [
                float(radius * np.cos(angle)),
                float(radius * np.sin(angle)),
                0.0,
            ],
            "color": "blue" if index % 2 == 0 else "yellow",
        }
        for index, (angle, radius) in enumerate(zip(angles, radii))
    ]
    simulator = LidarSimulator(
        LidarConfig(
            fov_deg=360.0,
            max_range=20.0,
            center_noise_std=0.0,
            include_ground=False,
            enable_occlusion=True,
        ),
        seed=7,
    )

    simulator.visible_cones(cones, [0.0, 0.0, 0.0])
    started = time.perf_counter()
    simulator.visible_cones(cones, [0.0, 0.0, 0.0])
    elapsed = time.perf_counter() - started

    assert elapsed < 0.5


def test_load_track_yaml_directly():
    cones, start_pose = load_track_yaml("tracks/acceleration.yaml")

    assert start_pose == [-0.3, 0.0, 0.0, 0.0]
    assert len(cones) == 70
    assert cones[0]["color"] == "blue"


def test_skidpad_uses_four_cone_classes_and_sizes():
    cones, start_pose = load_track_yaml("tracks/skidpad.yaml")

    assert start_pose == [-15.0, 0.0, 0.0, 0.0]
    assert len(cones) == 66
    assert sum(cone["type"] == "small_blue" for cone in cones) == 29
    assert sum(cone["type"] == "small_red" for cone in cones) == 29
    assert sum(cone["type"] == "small_yellow" for cone in cones) == 4
    assert sum(cone["type"] == "large_yellow" for cone in cones) == 4

    high_yellow = normalize_cone(
        next(cone for cone in cones if cone["type"] == "large_yellow")
    )
    low_yellow = normalize_cone(
        next(cone for cone in cones if cone["type"] == "small_yellow")
    )
    assert high_yellow.color == low_yellow.color == "yellow"
    assert np.allclose(low_yellow.size, [0.20, 0.20, 0.30])
    assert np.allclose(high_yellow.size, [0.35, 0.35, 0.70])

    outer_arc_endpoints = [
        cone["position"]
        for cone in cones
        if cone["type"] in {"small_blue", "small_red"}
        and np.isclose(abs(cone["position"][0]), 7.399, atol=1e-3)
        and np.isclose(abs(cone["position"][1]), 1.5)
    ]
    assert len(outer_arc_endpoints) == 4
    for x, y, _ in outer_arc_endpoints:
        circle_center_y = 9.125 if y > 0.0 else -9.125
        assert np.isclose(x**2 + (y - circle_center_y) ** 2, 10.625**2, atol=2e-2)


@pytest.mark.parametrize(
    "color,color_id,cone_type,height",
    [
        ("red", 0, "small_red", 0.30),
        ("yellow", 1, "small_yellow", 0.30),
        ("blue", 2, "small_blue", 0.30),
        ("orange", 3, "large_orange", 0.70),
        ("unknown", 4, "unknown", 0.30),
    ],
)
def test_color_without_type_selects_matching_id_and_dimensions(
    color, color_id, cone_type, height
):
    # Callers may supply only a physical color, without a YAML type field.
    record = normalize_cone({"position": [5.0, 0.0, 0.0], "color": color})
    assert record.color == color
    assert record.color_id == color_id
    assert record.cone_type == cone_type
    assert record.size[2] == height


@pytest.mark.parametrize(
    "fields",
    [{"color": "red", "color_id": 4}, {"color": "red", "type": "small_blue"}],
)
def test_inconsistent_color_metadata_is_rejected(fields):
    with pytest.raises(ValueError, match="color"):
        normalize_cone({"position": [5.0, 0.0, 0.0], **fields})


def test_uncolored_input_retains_explicit_default_type():
    record = normalize_cone({"position": [5.0, 0.0, 0.0]}, default_type="large_yellow")
    assert record.color == "yellow"
    assert record.color_id == 1
    assert record.cone_type == "large_yellow"
    assert record.size[2] == 0.70


def test_yaml_colors_and_ids_survive_scan(tmp_path):
    track_file = tmp_path / "colors.yaml"
    track_file.write_text(
        "track:\n"
        "  red_cones: [[5, 2]]\n"
        "  blue_cones: [[5, -2]]\n"
        "  yellow_cones: [[7, 2]]\n"
        "  orange_cones: [[7, -2]]\n"
        "  unknown_cones: [[9, 0]]\n",
        encoding="utf-8",
    )
    cones, start_pose = load_track_yaml(track_file)
    scan = LidarSimulator(
        LidarConfig(include_ground=False, enable_occlusion=False, center_noise_std=0.0),
        seed=7,
    ).simulate_scan(cones, start_pose)
    assert scan["point_cloud"].shape[0] > 0
    assert {(cone["color"], cone["color_id"]) for cone in scan["visible_cones"]} == {
        ("red", 0), ("yellow", 1), ("blue", 2), ("orange", 3), ("unknown", 4),
    }
