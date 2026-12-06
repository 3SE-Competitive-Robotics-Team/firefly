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
                    assert not path or path in registered or any(item.startswith(path + "/") for item in registered), path
                    if path.startswith("mimir/status/"):
                        found_status.add(path)
    assert found_status == {path for path in registered if path.startswith("mimir/status/")}


def test_stereo_view_has_fixed_bounds_and_depth_stays_out_of_the_3d_scene():
    from rerun.chunk import RrdReader

    reader = RrdReader(ROOT / "configs/firefly.rbl")
    values = {}
    for chunk in reader.stream(store=reader.blueprints()[0]):
        batch = chunk.to_record_batch()
        for name in batch.schema.names:
            if name in ("ViewContents:query", "VisualBounds2D:range"):
                for row in batch.column(name).to_pylist():
                    if row is not None:
                        values.setdefault(str(chunk.entity_path), {})[name] = row
    [stereo] = [path for path, fields in values.items() if "/cameras/stereo/image" in fields.get("ViewContents:query", [])]
    [bounds] = values[stereo.removesuffix("/ViewContents") + "/VisualBounds2D"]["VisualBounds2D:range"]
    for axis in ("x_range", "y_range"):
        assert bounds[axis][0] < bounds[axis][1]
    [scene] = [path for path, fields in values.items() if "/plan/collision" in fields.get("ViewContents:query", [])]
    assert "/cameras/left/depth" not in values[scene]["ViewContents:query"]
