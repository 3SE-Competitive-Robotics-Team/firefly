"""Run SIL mission commands and check their archive paths; opt-in GPU test."""
import json
import os
from pathlib import Path
import time

import pytest
from firefly_workspace.process import ManagedProcess


ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("route", ["square", "triangle", "cuboid"])
def test_sil_completes_commands_and_reports_recording(route):
    reports = []

    def observe(line):
        if line.startswith("{") and '"commands_completed":' in line:
            reports.append(json.loads(line))

    process = ManagedProcess(
        ["cargo", "xtask", "sil", f"configs/mission/{route}.toml"],
        cwd=ROOT, env={**os.environ, "RUST_LOG": "info"}, on_line=observe,
    )
    try:
        deadline = time.monotonic() + 300.
        while process.process.poll() is None and time.monotonic() < deadline:
            time.sleep(.1)
        assert process.process.poll() is not None, "mission exceeded the system-test deadline"
    finally:
        code = process.stop(45.)
    assert code == 0, "\n".join(process.tail)
    assert len(reports) == 1
    report = reports[0]
    assert set(report) == {"commands_completed", "cleanup_errors", "recording"}
    assert report["commands_completed"] and not report["cleanup_errors"], report
    assert (Path(report["recording"]) / "manifest.json").is_file()
