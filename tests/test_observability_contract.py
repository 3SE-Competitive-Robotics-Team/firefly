"""Central topic definitions and the default viewer's observation contracts."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]


def test_application_topics_are_not_private_contracts():
    for source in (ROOT / "apps/firefly").rglob("*.rs"):
        assert not re.search(r'const \w+_TOPIC: &str = "Firefly/', source.read_text()), source


def test_default_blueprint_only_selects_registered_observations():
    from rerun.chunk import RrdReader

    registered = set(re.findall(r'"([a-z][a-z_/]+)"', (ROOT / "apps/firefly/mimir/src/schema.rs").read_text()))
    registered.add("logs")
    registered.update(("cameras/down/image", "cameras/down/points"))
    reader = RrdReader(ROOT / "configs/firefly.rbl")
    [store] = reader.blueprints()
    assert store.application_id == "firefly"
    found_status = set()
    selected = set()
    for chunk in reader.stream(store=store):
        batch = chunk.to_record_batch()
        for name in ("ViewBlueprint:space_origin", "ViewContents:query"):
            if name not in batch.schema.names:
                continue
            for row in batch.column(name).to_pylist():
                for value in row:
                    if value == "$origin/**":
                        continue
                    path = value.removeprefix("+ ").removeprefix("- ").removesuffix("/**").strip("/")
                    selected.add(path)
                    assert not path or path in registered or any(item.startswith(path + "/") for item in registered), path
                    if path.startswith("mimir/status/"):
                        found_status.add(path)
    assert found_status == {path for path in registered if path.startswith("mimir/status/")}
    assert {
        "planner/loop_hz", "planner/fsm_hz", "planner/fsm_timing_ms",
        "planner/replan_submitted_hz", "planner/replan_hz", "planner/replan_ms",
        "traj/sample_hz", "traj/reference_hz", "traj/timing_ms",
        "map/frame_ms", "map/update_ms", "map/fusion_ms", "map/work",
    } <= selected
    assert {"cameras/down", "cameras/left/depth", "landing/target", "landing/quality", "fc/debug/precision"} <= selected


def test_camera_grid_order_and_landing_quality_series():
    from rerun.chunk import RrdReader

    reader = RrdReader(ROOT / "configs/firefly.rbl")
    values = {}
    for chunk in reader.stream(store=reader.blueprints()[0]):
        batch = chunk.to_record_batch()
        for name in batch.schema.names:
            if name.startswith(("ContainerBlueprint:", "ViewBlueprint:", "ViewContents:query",
                                "SpatialInformation:target_frame", "SeriesLines:", "DepthImage:depth_range",
                                "VisualBounds2D:range")):
                for row in batch.column(name).to_pylist():
                    if row is not None:
                        values.setdefault(str(chunk.entity_path), {})[name] = row
    [cameras] = [fields for fields in values.values() if fields.get("ContainerBlueprint:display_name") == ["Cameras"]]
    stereo, lower = cameras["ContainerBlueprint:contents"]
    depth_view, down = values["/" + lower]["ContainerBlueprint:contents"]
    assert values[f"/{stereo}/ViewContents"]["ViewContents:query"] == [
        "/cameras/stereo/image", "/cameras/stereo/left_points", "/cameras/stereo/right_points",
    ]
    assert values[f"/{stereo}/VisualBounds2D"]["VisualBounds2D:range"] == [
        {"x_range": [0., 640.], "y_range": [0., 240.]},
    ]
    assert values[f"/{depth_view}/ViewContents"]["ViewContents:query"] == ["/cameras/left/depth"]
    assert values[f"/{down}/ViewContents"]["ViewContents:query"] == ["/cameras/down/image", "/cameras/down/points"]
    [scene] = [path for path, fields in values.items() if "/plan/collision" in fields.get("ViewContents:query", [])]
    assert "/cameras/left/depth" not in values[scene]["ViewContents:query"]
    assert values[scene.removesuffix("/ViewContents") + "/SpatialInformation"]["SpatialInformation:target_frame"] == ["odom"]
    assert values[f"/{depth_view}/defaults"]["DepthImage:depth_range"] == [[0., 5.]]
    assert any("/landing/quality/visualizers/" in path
               and fields.get("SeriesLines:visible_series") == [False, False, True, True]
               for path, fields in values.items())
