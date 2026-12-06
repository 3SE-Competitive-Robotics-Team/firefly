from pathlib import Path
import tomllib

import numpy as np


def test_mission_sensor_profile_parses():
    from firefly_sim.main import decode_config
    path = Path(__file__).resolve().parents[1] / "configs/sim-mission.toml"
    decode_config(tomllib.loads(path.read_text()))


def test_cuboid_covers_twelve_edges_at_two_flight_levels():
    configs = Path(__file__).resolve().parents[1] / "configs"
    points = tomllib.loads((configs / "mission/cuboid.toml").read_text())["waypoints"]
    red = np.array([p["offset"] for p in points])
    assert all(len(np.unique(axis)) == 2 for axis in red.T)
    assert np.unique(red, axis=0).shape == (8, 3)
    assert np.all(np.count_nonzero(np.diff(red, axis=0), axis=1) == 1)
    assert len({frozenset((tuple(a), tuple(b))) for a, b in zip(red, red[1:])}) == 12
    desktop = tomllib.loads((configs / "planner-cuboid-sil.toml").read_text())
    assert desktop["virtual_ceiling"] >= red[:, 2].max() + desktop["obstacle_clearance"]
