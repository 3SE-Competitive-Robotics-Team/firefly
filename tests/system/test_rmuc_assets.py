"""真实 RMUC 资产的 provenance 与物理接触验收；须显式启用。"""
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np
import pytest


def test_asset_provenance():
    from firefly_mujoco.scene import resolve, load_scene_name

    manifest = json.loads((resolve(load_scene_name()).dir / "asset_manifest.json").read_text())
    assert manifest["status"] == "passed"
    for name, expected in manifest["artifacts"].items():
        with Path(name).open("rb") as stream:
            assert hashlib.file_digest(stream, "sha256").hexdigest() == expected, name


@pytest.mark.parametrize("team", ["red", "blue"])
def test_spawn_contact_and_passive_rest(team):
    from firefly_mujoco.scene import build_scene, load_scene_name, resolve
    scene_name = load_scene_name()
    model = mujoco.MjModel.from_xml_string(build_scene(name=scene_name, team=team))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert all(data.contact[i].dist >= -0.002 for i in range(data.ncon)), "spawn penetrates field"
    x, y, surface = resolve(scene_name).hangar(team)
    while data.time < 0.4:
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all()
    assert np.linalg.norm(data.qpos[:2] - [x, y]) < 0.02
    assert data.ncon > 0
    np.testing.assert_allclose([contact.pos[2] for contact in data.contact], surface, atol=.002)
    assert np.linalg.norm(data.qvel) < 0.02
