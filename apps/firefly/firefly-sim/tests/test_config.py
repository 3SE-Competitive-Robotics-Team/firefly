import subprocess
import sys

import pytest


@pytest.mark.parametrize(("field", "value"), [
    ("pose", '"fast"'), ("pose", "-1"), ("physics", "false"), ("imu", "inf"),
])
def test_invalid_rate_reports_field_and_config(tmp_path, field, value):
    config = tmp_path / "sim.toml"
    config.write_text(f"[rates]\n{field} = {value}\n")
    result = subprocess.run(
        [sys.executable, "-m", "firefly_sim", "--config", str(config)],
        capture_output=True, text=True, timeout=10,
    )
    assert result.returncode == 1
    assert f"rates.{field}" in result.stderr
    assert str(config) in result.stderr
    assert "Traceback" not in result.stderr
