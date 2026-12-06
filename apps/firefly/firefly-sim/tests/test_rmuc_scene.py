"""RMUC 资产边界与物理执行器契约；几何夹具仅供单元测试。"""

import json
from functools import partial

import numpy as np
import pytest

from firefly_mujoco import DroneEnv
from firefly_mujoco import scene


def test_scene_config_requires_rmuc(tmp_path):
    config = tmp_path / "scene.toml"
    config.write_text('scene = "rmuc2027"\n')
    assert scene.load_scene_name(config) == "rmuc2027"
    config.write_text('scene = "unsupported"\n')
    with pytest.raises(ValueError, match="未注册的场景"):
        scene.load_scene_name(config)


def test_collision_asset_is_required(tmp_path):
    with pytest.raises(FileNotFoundError, match="RMUC 碰撞资产缺失"):
        scene.build_scene(name="rmuc2027", asset_dir=tmp_path)
    (tmp_path / "rmuc2027_collision.json").write_text('{"boxes": []}')
    with pytest.raises(ValueError, match="RMUC 碰撞资产为空"):
        scene.build_scene(name="rmuc2027", asset_dir=tmp_path)


@pytest.fixture
def red_hangar_scene(tmp_path):
    field = scene.resolve("rmuc2027")
    x, y, height = field.hangar("red")
    (tmp_path / "rmuc2027_collision.json").write_text(json.dumps({
        "boxes": [[x, y, height / 2, 0.5, 0.5, height / 2]],
    }))
    return partial(scene.build_scene, name=field.name, team="red", asset_dir=tmp_path)


@pytest.mark.parametrize("rate", [200, 1000])
def test_physics_and_imu_without_renderer(red_hangar_scene, rate):
    env = DroneEnv(scene_factory=red_hangar_scene, timestep=1.0 / rate, gyro_density=0.0, accel_density=0.0)
    np.testing.assert_allclose(env.state()[0], scene.drone_pad("rmuc2027", team="red"))
    assert env.model.nu == 4
    assert env.model.ncam == 0
    assert np.all(env.inertia_body() > 0)
    env.apply_motor_thrusts(np.zeros(4))
    for _ in range(2 * rate):
        env.step()
    gyro, accel = env.imu()
    np.testing.assert_allclose(gyro, 0.0, atol=1e-5)
    np.testing.assert_allclose(accel, -env.model.opt.gravity, atol=1e-3)
    assert env.state()[0][2] > scene.resolve("rmuc2027").hangar("red")[2]
    env.apply_motor_thrusts(np.full(4, env.airframe()["max_thrust_per_motor"]))
    for _ in range(round(0.2 * rate)):
        env.step()
    assert env.state()[1][2] > 0


@pytest.mark.parametrize("buffered", [False, True])
def test_sensor_snapshot_uses_integrated_state(red_hangar_scene, buffered):
    env = DroneEnv(scene_factory=red_hangar_scene, gyro_density=0.0, accel_density=0.0)
    origin = np.array([0.0, 0.0, 5.0])
    env.reset(origin, np.array([0.0, 0.0, 0.0, 1.0]))
    env.data.qvel[:3] = [1.0, 0.0, 0.0]
    env.data.qvel[3:6] = [0.0, 0.0, 0.4]
    state_out = (np.empty(3), np.empty(3), np.empty(4), np.empty(3)) if buffered else None
    imu_out = (np.empty(3), np.empty(3)) if buffered else None
    snapshot = env.state()
    snapshot_values = tuple(value.copy() for value in snapshot)
    for _ in range(3):
        env.step()
        state = env.state(out=state_out)
        if buffered:
            assert state is state_out
        position, velocity, quaternion, rate = state
        np.testing.assert_allclose(position, env.data.qpos[:3], atol=1e-12)
        np.testing.assert_allclose(quaternion, env.data.qpos[[4, 5, 6, 3]], atol=1e-12)
        np.testing.assert_allclose(position[:2], [env.time, 0.0], atol=1e-12)
        np.testing.assert_allclose(velocity[2], env.model.opt.gravity[2] * env.time, atol=1e-12)
        imu = env.imu(out=imu_out)
        if buffered:
            assert imu is imu_out
        gyro, accel = imu
        np.testing.assert_allclose(gyro, rate, atol=1e-12)
        np.testing.assert_allclose(accel, 0.0, atol=1e-10)
        gt_position, gt_quaternion, gt_velocity = env.gt_pose()
        np.testing.assert_array_equal(gt_position, position)
        np.testing.assert_array_equal(gt_quaternion, quaternion)
        np.testing.assert_array_equal(gt_velocity, velocity)
    for value, expected in zip(snapshot, snapshot_values, strict=True):
        np.testing.assert_array_equal(value, expected)
    for value in state:
        value[:] = np.nan
    assert all(np.isfinite(value).all() for value in env.state())


@pytest.mark.parametrize("gyro_density,accel_density", [(2e-4, 2e-3), (2e-4, 0), (0, 2e-3), (0, 0)])
@pytest.mark.parametrize("buffered", [False, True])
def test_imu_batches_preserve_seeded_samples_and_snapshots(red_hangar_scene, gyro_density, accel_density, buffered):
    rng = np.random.default_rng(20260930)
    expected_rng = np.random.default_rng(20260930)
    imu_period = 0.004
    env = DroneEnv(scene_factory=red_hangar_scene, timestep=imu_period, imu_period=imu_period,
                   gyro_density=gyro_density, accel_density=accel_density, rng=rng)
    sensor_data = env.data.sensordata.copy()
    snapshot = env.imu()
    snapshot_values = tuple(value.copy() for value in snapshot)
    imu_out = (np.empty(3), np.empty(3)) if buffered else None
    for i in range(1025):
        expected_gyro = sensor_data[:3].copy()
        expected_accel = sensor_data[3:].copy()
        if gyro_density > 0:
            expected_gyro += expected_rng.normal(0, gyro_density / np.sqrt(imu_period), 3)
        if accel_density > 0:
            expected_accel += expected_rng.normal(0, accel_density / np.sqrt(imu_period), 3)
        imu = snapshot if i == 0 else env.imu(out=imu_out)
        if buffered and i > 0:
            assert imu is imu_out
        np.testing.assert_array_equal(imu[0], expected_gyro)
        np.testing.assert_array_equal(imu[1], expected_accel)
    for value, expected in zip(snapshot, snapshot_values, strict=True):
        np.testing.assert_array_equal(value, expected)
    if gyro_density == accel_density == 0:
        assert rng.bit_generator.state == expected_rng.bit_generator.state
    for value in imu:
        value[:] = np.nan
    np.testing.assert_array_equal(env.data.sensordata, sensor_data)


@pytest.mark.parametrize("imu_rate", [100, 1000])
@pytest.mark.parametrize("buffered", [False, True])
def test_imu_noise_preserves_continuous_density(red_hangar_scene, imu_rate, buffered):
    gyro_density, accel_density = 0.0003, 0.004
    env = DroneEnv(scene_factory=red_hangar_scene, timestep=1.0 / imu_rate,
                   imu_period=1.0 / imu_rate, gyro_density=gyro_density, accel_density=accel_density,
                   rng=np.random.default_rng(20260930))
    imu_out = (np.empty(3), np.empty(3)) if buffered else None
    samples = np.array([np.concatenate(env.imu(out=imu_out)) for _ in range(20000)])
    variance = samples.var(axis=0, ddof=1)
    density_squared = np.repeat([gyro_density, accel_density], 3) ** 2
    # 由实际噪声样本估计每秒积分方差：N·Var(sample)·Δt²。
    np.testing.assert_allclose(variance / imu_rate, density_squared, rtol=0.03)
