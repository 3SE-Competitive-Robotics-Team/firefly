"""Real IPC → release mimir → indexed RRD; requires an idle workspace."""

from pathlib import Path
import os
import signal
import threading
import time
import json
import re

import iceoryx2 as iox2
import psutil
import pytest
from rerun.chunk import RrdReader
from rerun.encodings import ChannelDatatype

from firefly_workspace.process import ManagedProcess, archive_session
from firefly_workspace.recording import recording_chunks, recording_files
from firefly_ipc.messages import (
    CAMERA_RIG_TOPIC, CAMERA_STEREO_TOPIC, CameraRig, VIO_PREDICTION_TOPIC, VIO_PREDICTION_BUFFER_SIZE, VioPrediction,
    FC_STATUS_BUFFER_SIZE, FC_STATUS_TOPIC, FcStatusMessage,
    SCALAR_BUFFER_SIZE, VIZ_MAX_PUBLISHERS, DepthImageMessage, DownImageMessage, StereoImageMessage,
    LandingTargetMessage, LogMessage, NavigationMessage, OdomMessage,
    ScalarMessage, TraceContext, VizMessage,
)
from firefly_workspace import digest

ROOT = Path(__file__).resolve().parents[2]


def publisher(node, topic, payload, capacity=None, publishers=None):
    builder = node.service_builder(iox2.ServiceName.new(topic)).publish_subscribe(payload).user_header(TraceContext)
    if capacity is not None:
        builder = builder.subscriber_max_buffer_size(capacity)
    if publishers is not None:
        builder = builder.max_publishers(publishers)
    return builder.open_or_create().publisher_builder().create()


def scalar(name, stamp, sequence, values):
    message = ScalarMessage(kind=4, timestamp=stamp, sequence=sequence, scalar_count=len(values))
    encoded = name.encode()
    message.entity_len, message.entity[:len(encoded)] = len(encoded), encoded
    message.scalars[:len(values)] = values
    return message


def event(port, sequence, text):
    message = LogMessage(sim_time=-1., wall_secs=int(time.time()), log_level=3, sequence=sequence)
    tag, data = b"test-mimir", text.encode()
    assert len(data) <= len(message.text)
    message.tag_len, message.tag[:len(tag)] = len(tag), tag
    message.text_len, message.text[:len(data)] = len(data), data
    port.loan_uninit().write_payload(message).send()


def recording(*, env=None):
    binary = ROOT / "target/release/mimir"
    assert binary.is_file(), "build release mimir first"
    ready = threading.Event()
    process = ManagedProcess([str(binary)], cwd=ROOT,
                             env={**os.environ, "RUST_LOG": "info", **(env or {})},
                             on_line=lambda line: ready.set() if "mimir subscriptions ready" in line else None)
    try:
        assert ready.wait(10.), list(process.tail)
    except BaseException:
        process.stop()
        raise
    return process, process.wait_recording()


@pytest.mark.parametrize("zone", ["Asia/Shanghai", "America/New_York"])
def test_numbered_archive_seals_one_segment_in_any_timezone(zone):
    with archive_session(ROOT):
        start = time.time_ns() // 1_000_000
        process, path = recording(env={"TZ": zone})
        try:
            assert path.parent == ROOT / "logs/runs"
            assert re.fullmatch(r"log_[0-9]{4}", path.name) and path.name != "log_0000"
            manifest = json.loads((path / "manifest.json").read_text())
            assert start <= manifest["started_ms"] <= time.time_ns() // 1_000_000
        finally:
            assert process.stop() == 0, list(process.tail)
        with recording_files(path) as files:
            assert files == [path / "rrd/000001.rrd"]
        _, logs = read(path)
        assert "recording complete" in logs


def test_consecutive_recordings_preserve_existing_files():
    with archive_session(ROOT):
        process, first = recording()
        assert process.stop() == 0
        with recording_files(first) as files:
            fingerprint = [digest(file) for file in files]
    with archive_session(ROOT):
        process, second = recording()
        assert process.stop() == 0
        assert second != first
        with recording_files(first) as files:
            assert [digest(file) for file in files] == fingerprint
        for path in (first, second):
            _, logs = read(path)
            assert "recording complete" in logs


@pytest.mark.parametrize("argument", ["--save", "--output", "--output-dir"])
def test_output_path_overrides_are_rejected(argument):
    import subprocess
    result = subprocess.run([str(ROOT / "target/release/mimir"), argument, "alternate.rrd"],
                            cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 2
    assert argument in result.stderr


def read(path, *, complete=True):
    with recording_files(path, complete=complete) as files:
        for file in files:
            reader = RrdReader(file)
            [blueprint] = reader.blueprints()
            assert blueprint.application_id == "firefly"
            assert reader.store(store=reader.recordings()[0]).schema() is not None
    result, logs = {}, []
    for chunk in recording_chunks(path, complete=complete):
        if chunk.is_static:
            continue
        batch = chunk.to_record_batch()
        if "Scalars:scalars" in batch.schema.names:
            result.setdefault(chunk.entity_path.lstrip("/"), []).extend(zip(
                batch.column("sim_time").cast("int64").to_pylist(),
                batch.column("Scalars:scalars").to_pylist(),
            ))
        if chunk.entity_path == "/logs/mimir" and "TextLog:text" in batch.schema.names:
            logs.extend(value for row in batch.column("TextLog:text").to_pylist() for value in row)
    return result, logs


def test_map_worker_to_recorded_map_panel(tmp_path):
    """Drive only mapping inputs and check the original IPC rows against the sealed recording."""
    with archive_session(ROOT):
        recorder, path = recording()
        worker = None
        live = {}
        stamps = [1 + i / 8 for i in range(24)]
        try:
            node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
            poses = publisher(node, "Firefly/Odometry", OdomMessage)
            images = publisher(node, "Firefly/Depth", DepthImageMessage)
            scalars = (node.service_builder(iox2.ServiceName.new("Firefly/VizScalars"))
                       .publish_subscribe(ScalarMessage).user_header(TraceContext)
                       .subscriber_max_buffer_size(SCALAR_BUFFER_SIZE).max_publishers(VIZ_MAX_PUBLISHERS)
                       .open_or_create().subscriber_builder().buffer_size(SCALAR_BUFFER_SIZE).create())

            def drain():
                while (sample := scalars.receive()) is not None:
                    message = sample.payload().contents
                    entity = bytes(message.entity[:message.entity_len]).decode()
                    if entity.startswith("map/"):
                        row = round(message.timestamp * 1e9), list(message.scalars[:message.scalar_count])
                        live.setdefault(entity, []).append(row)

            ready = threading.Event()
            config = tmp_path / "planner.toml"
            config.write_text("[mapping]\nresolution = 0.125\nrange = [6, 6, 6]\n"
                              "[mapping.depth]\nuse_depth_filter = true\ndepth_filter_mindist = 0.3\n"
                              "fading_time = 5\n")
            worker = ManagedProcess([str(ROOT / "target/release/planner"), "--config", str(config)], cwd=ROOT,
                                    env={**os.environ, "RUST_LOG": "info"},
                                    on_line=lambda line: ready.set() if "主循环启动" in line else None)
            assert ready.wait(10), list(worker.tail)
            image = DepthImageMessage(width=320, height=240)
            for i, stamp in enumerate(stamps):
                pose = OdomMessage(timestamp=stamp, position_x=.25 if i % 8 >= 4 else 0.,
                                   quat_w=1., is_initialized=True)
                poses.loan_uninit().write_payload(pose).send()
                image.timestamp = stamp
                image.data[:] = [0. if i % 8 == 7 else 2.] * len(image.data)
                images.loan_uninit().write_payload(image).send()
                deadline = time.monotonic() + 2
                while len(live.get("map/work", [])) <= i:
                    drain()
                    assert time.monotonic() < deadline, (i, list(worker.tail))
                    time.sleep(.005)
            # A maintenance-only update reuses the last measurement timestamp.
            last_stamp = round(stamps[-1] * 1e9)
            deadline = time.monotonic() + 5
            while not any(t == last_stamp and fusion == 0 and fade > 0
                          for t, (fusion, fade, _, _) in live.get("map/update_ms", [])):
                drain()
                assert time.monotonic() < deadline, list(worker.tail)
                time.sleep(.005)
        finally:
            try:
                if worker is not None:
                    assert worker.stop() == 0, list(worker.tail)
                    drain()
            finally:
                assert recorder.stop() == 0, list(recorder.tail)
        rows, logs = read(path)
        assert "recording complete" in logs
        assert {name: values for name, values in rows.items() if name.startswith("map/")} == live
        fields = {
            "map/frame_ms": ["pair_wait_ms", "update_ms"],
            "map/update_ms": ["integrate_ms", "maintenance_ms", "snapshot_ms", "handoff_ms"],
            "map/fusion_ms": ["projection_ms", "window_ms", "raycast_ms", "inflation_ms"],
            "map/work": ["projected_rays", "voted_voxels", "cleared_voxels"],
        }
        labels = {}
        for chunk in recording_chunks(path):
            name = chunk.entity_path.lstrip("/")
            if chunk.is_static and name in fields:
                batch = chunk.to_record_batch()
                if "SeriesLines:names" in batch.schema.names:
                    labels[name] = batch.column("SeriesLines:names").to_pylist()[0]
        assert labels == {name: [f"{name}/{field}" for field in columns] for name, columns in fields.items()}
        expected = [round(t * 1e9) for t in stamps]
        for name in ("map/work", "map/frame_ms", "map/fusion_ms"):
            assert [t for t, _ in rows[name]] == expected
        updates = [(t, values) for t, values in rows["map/update_ms"] if values[0] > 0]
        assert [t for t, _ in updates] == expected
        for i, ((_, work), (_, stages), (_, frame), (_, update)) in enumerate(zip(
            rows["map/work"], rows["map/fusion_ms"], rows["map/frame_ms"], updates, strict=True
        )):
            empty = i == 0 or i % 8 == 7
            rays, voted, cleared = work
            assert (rays > 0) == (not empty)
            assert (voted > 0) == (not empty)
            assert (cleared > 0) == (i > 0 and i % 4 == 0)
            assert (stages[2:] == [0., 0.]) == empty
            assert all(d >= 0 for d in stages + frame + update)
            assert sum(stages) <= update[0] + 1e-8
            assert sum(update) <= frame[1] + 1e-8
        print(f"map recording: {path}")


@pytest.mark.parametrize("rate", [1000, 5000])
@pytest.mark.parametrize("repeat", range(3))
def test_ipc_recording_retains_every_sample(rate, repeat):
    with archive_session(ROOT):
        iox2.set_log_level(iox2.LogLevel.Error)
        process, path = recording()
        node = port = events = camera_port = navigation_port = None
        try:
            node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
            port = publisher(node, "Firefly/VizScalars", ScalarMessage, SCALAR_BUFFER_SIZE, VIZ_MAX_PUBLISHERS)
            camera_port = publisher(node, CAMERA_STEREO_TOPIC, StereoImageMessage, 2, 2)
            events = publisher(node, "Firefly/Log", LogMessage, 256, 10)
            navigation_port = publisher(node, "Firefly/Navigation", NavigationMessage)
            event(events, 0, f"rate={rate} repeat={repeat} cpu_percent={psutil.cpu_percent(interval=.1)} "
                  f"mimir_sha256={digest(ROOT / 'target/release/mimir')} "
                  "GPU/temperature/throttling counters unavailable in this portable test")
            names = ["fc/loop/" + name for name in ("timing", "roll", "pitch", "control", "motors")]
            expected = {name: [] for name in names}
            samples = rate * 3
            start = time.monotonic()
            for first in range(0, samples, 5):
                deadline = start + first / rate
                while time.monotonic() < deadline:
                    time.sleep(min(.0005, max(0., deadline - time.monotonic())))
                assert process.process.poll() is None, list(process.tail)
                navigation = NavigationMessage(odom=OdomMessage(timestamp=first / rate, quat_w=1., is_initialized=True))
                navigation.rotation[:] = (0., 0., 0., 1.)
                navigation_port.loan_uninit().write_payload(navigation).send()
                if first % (rate // 10) == 0:
                    frame = StereoImageMessage(timestamp=first / rate)
                    frame.data[:] = bytes((pixel + first) % 256 for pixel in range(len(frame.data)))
                    camera_port.loan_uninit().write_payload(frame).send()
                for index in range(first, first + 5):
                    name = names[index % 5]
                    # Each entity gets repeated timestamps, which must remain distinct rows.
                    stamp = (index // 10) / 1024
                    values = [index, -index, index / 4, index / 8]
                    port.loan_uninit().write_payload(scalar(name, stamp, index, values)).send()
                    expected[name].append((int(stamp * 1e9 + .5), values))
            time.sleep(.1)
            event(events, 1, f"samples={samples} cpu_percent={psutil.cpu_percent(interval=.1)}")
        finally:
            code = process.stop()
            node = port = events = camera_port = navigation_port = None
            assert code == 0, list(process.tail)
        actual, logs = read(path)
        assert {name: sorted(actual.get(name, [])) for name in names} == expected
        assert "recording complete" in logs
        assert any(f"scalar_samples={samples} " in entry for entry in logs)
        print({"rate": rate, "repeat": repeat, "samples": samples,
               "seconds": time.monotonic() - start, "statistics": logs, "rrd": str(path)})


@pytest.mark.parametrize("fault", ["sequence", "producer_loss", "unknown_entity", "fc_status_gap", "prediction_gap"])
def test_incomplete_recording_is_an_error(fault):
    with archive_session(ROOT):
        process, path = recording()
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        try:
            if fault == "producer_loss":
                port = publisher(node, "Firefly/Log", LogMessage, 256, 10)
                message = LogMessage(dropped_records=1)
                port.loan_uninit().write_payload(message).send()
            elif fault == "prediction_gap":
                port = publisher(node, VIO_PREDICTION_TOPIC, VioPrediction, VIO_PREDICTION_BUFFER_SIZE, 1)
                for seq in (0, 2):
                    row = VioPrediction(timestamp=1., sequence=seq)
                    row.quat_xyzw[3] = 1.
                    port.loan_uninit().write_payload(row).send()
            elif fault == "fc_status_gap":
                port = publisher(node, FC_STATUS_TOPIC, FcStatusMessage, FC_STATUS_BUFFER_SIZE, 1)
                for seq in (0, 2):
                    port.loan_uninit().write_payload(FcStatusMessage(1., seq, 3)).send()
            else:
                port = publisher(node, "Firefly/VizScalars", ScalarMessage, SCALAR_BUFFER_SIZE, VIZ_MAX_PUBLISHERS)
                name = "unknown/value" if fault == "unknown_entity" else "fc/debug/altitude"
                for seq in (0, 2):
                    port.loan_uninit().write_payload(scalar(name, 1., seq, [1.])).send()
            assert process.process.wait(timeout=10.) != 0
        finally:
            assert process.stop() != 0
        _, logs = read(path, complete=False)
        assert "recording complete" not in logs
        assert any(("sequence gap" in entry or "lost 1 log" in entry or "unregistered" in entry) for entry in logs)


@pytest.mark.parametrize("stream", ["scalars", "logs"])
def test_shutdown_drains_delivered_backlog(stream):
    with archive_session(ROOT):
        process, path = recording()
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        ports = []
        try:
            if stream == "scalars":
                ports = [publisher(node, "Firefly/VizScalars", ScalarMessage, SCALAR_BUFFER_SIZE, VIZ_MAX_PUBLISHERS)]
                count = 600
            else:
                ports = [publisher(node, "Firefly/Log", LogMessage, 256, 10) for _ in range(3)]
                count = 200
            pid = process.process.pid
            os.kill(pid, signal.SIGSTOP)
            stopped_pid, status = os.waitpid(pid, os.WUNTRACED)
            assert stopped_pid == pid and os.WIFSTOPPED(status)
            for port_index, port in enumerate(ports):
                for index in range(count):
                    if stream == "scalars":
                        port.loan_uninit().write_payload(
                            scalar("fc/debug/altitude", index / 1024, index, [index])
                        ).send()
                    else:
                        event(port, index, f"shutdown backlog {port_index}:{index}")
            # All sends have completed; no producer writes after the stop request.
            os.kill(pid, signal.SIGINT)
            os.kill(pid, signal.SIGCONT)
            assert process.process.wait(timeout=10.) == 0
        finally:
            if process.process.poll() is None:
                os.kill(process.process.pid, signal.SIGCONT)
            code = process.stop()
            ports.clear()
            assert code == 0, list(process.tail)
        actual, logs = read(path)
        assert "recording complete" in logs
        if stream == "scalars":
            assert actual["fc/debug/altitude"] == [
                (int(index / 1024 * 1e9 + .5), [float(index)]) for index in range(count)
            ]
        else:
            recorded = []
            for chunk in recording_chunks(path):
                if chunk.entity_path == "/logs/test-mimir":
                    recorded.extend(text for row in chunk.to_record_batch().column("TextLog:text").to_pylist()
                                    for text in row)
            assert sorted(recorded) == sorted(
                f"shutdown backlog {port_index}:{index}" for port_index in range(3) for index in range(count)
            )


def test_stereo_images_and_keypoint_ids_survive_recording():
    with archive_session(ROOT):
        process, path = recording()
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        stereo = publisher(node, CAMERA_STEREO_TOPIC, StereoImageMessage, 2, 2)
        geometry = publisher(node, "Firefly/Viz", VizMessage, 256, 8)
        down = publisher(node,"Firefly/CameraDown",DownImageMessage)
        depth = publisher(node, "Firefly/Depth", DepthImageMessage)
        target = publisher(node,"Firefly/LandingTarget",LandingTargetMessage)
        try:
            frame=DownImageMessage(timestamp=2.,sensor_id=3,width=352,height=288)
            frame.data[:]=bytes([173])*len(frame.data)
            down.loan_uninit().write_payload(frame).send()
            inferred = DepthImageMessage(timestamp=2., sensor_id=0, width=320, height=240)
            inferred.data[:] = [0., 1.25, 2.5, 48.] * (320 * 240 // 4)
            depth.loan_uninit().write_payload(inferred).send()
            observation=LandingTargetMessage(timestamp=2.,session=42,position=(.1,-.2,.3),reprojection_px=.7,confidence=.91,team=1,valid=1)
            observation.h_pose_valid = 1
            observation.body_from_h_translation[:] = [.2, -.1, -.9]
            observation.body_from_h_xyzw[:] = [0., 0., .6, .8]
            observation.h_pose_reprojection_px = .4
            target.loan_uninit().write_payload(observation).send()
            left_rows = [bytes([(y + 30) % 256]) * 320 for y in range(240)]
            right_rows = [bytes([(y + 31) % 256]) * 320 for y in range(240)]
            msg = StereoImageMessage(timestamp=2.)
            msg.data[:] = b"".join(left + right for left, right in zip(left_rows, right_rows))
            stereo.loan_uninit().write_payload(msg).send()
            time.sleep(.05)
            for camera in range(2):
                msg = VizMessage(kind=10, timestamp=2., sequence=camera, scalar_count=3, point_count=2)
                name = ("vio/diagnostics/keypoints/" + ("left" if camera == 0 else "right")).encode()
                msg.entity_len, msg.entity[:len(name)] = len(name), name
                msg.scalars[:] = [320., 240., 2., 0.]
                msg.points[0][:], msg.points[1][:] = [4., 6., 42.], [8., 10., 43.]
                geometry.loan_uninit().write_payload(msg).send()
            time.sleep(.1)
        finally:
            assert process.stop() == 0, list(process.tail)
        actual, logs=read(path)
        assert actual["landing/target"]==[(2_000_000_000,[.1,-.2,.3,1.])]
        assert actual["landing/quality"]==[(2_000_000_000,[42.,1.,.7,.91])]
        assert actual["landing/h_pose_body"]==[(2_000_000_000,[.2,-.1,-.9,0.,0.,.6,.8,.4])]
        assert "recording complete" in logs
        found_images, found_points = set(), set()
        for chunk in recording_chunks(path):
            batch = chunk.to_record_batch()
            if chunk.entity_path=="/cameras/down/image":
                assert batch.column("sim_time").cast("int64").to_pylist()==[2_000_000_000]
                assert bytes(batch.column("Image:buffer")[0].as_py()[0])==bytes([173])*(352*288)
                found_images.add("down")
            if chunk.entity_path == "/cameras/left/depth":
                assert batch["sim_time"].cast("int64").to_pylist() == [2_000_000_000]
                fmt, = batch["DepthImage:format"][0].as_py()
                assert (fmt["width"], fmt["height"], fmt["channel_datatype"]) == (320, 240, ChannelDatatype.F32.value)
                assert batch["DepthImage:meter"].to_pylist() == [[1.]]
                assert bytes(batch["DepthImage:buffer"][0].as_py()[0]) == bytes(inferred.data)
                found_images.add("depth")
            if chunk.entity_path == "/cameras/stereo/image":
                assert batch["sim_time"].cast("int64").to_pylist() == [2_000_000_000]
                assert bytes(batch["Image:buffer"][0].as_py()[0]) == b"".join(l + r for l, r in zip(left_rows, right_rows))
                found_images.add("stereo")
            for camera, side in enumerate(("left", "right")):
                if chunk.entity_path == f"/cameras/stereo/{side}_points":
                    if "track_id" in batch.schema.names:
                        assert batch["track_id"].to_pylist() == [[42., 43.]]
                        assert batch["detected_count"].to_pylist() == [[2.]]
                        assert batch["sim_time"].cast("int64").to_pylist() == [2_000_000_000]
                        off = 320 * camera
                        assert batch["Points2D:positions"].to_pylist() == [[[4.5 + off, 6.5], [8.5 + off, 10.5]]]
                        found_points.add(side)
        assert found_images == {"stereo", "down", "depth"}
        assert found_points == {"left","right"}


def test_spatial_batches_retain_repeated_and_out_of_order_times():
    with archive_session(ROOT):
        process, path = recording()
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        geometry = publisher(node, "Firefly/Viz", VizMessage, 256, 8)
        expected = []
        try:
            for index in range(129):
                # Delayed measurements and equal timestamps remain separate observations.
                stamp = (index // 2 if index < 96 else index - 96) / 1024
                msg = VizMessage(kind=1, timestamp=stamp, sequence=index)
                name = b"plan/drone"
                msg.entity_len, msg.entity[:len(name)] = len(name), name
                msg.xyz[:], msg.quat_xyzw[:] = (float(index), 0., .25), (0., 0., 0., 1.)
                geometry.loan_uninit().write_payload(msg).send()
                expected.append((int(stamp * 1e9 + .5), [[float(index), 0., .25]]))
                if index % 32 == 31:
                    time.sleep(.02)
        finally:
            assert process.stop() == 0, list(process.tail)
        _, logs = read(path)
        assert "recording complete" in logs
        actual = []
        for chunk in recording_chunks(path, content="/plan/drone"):
            batch = chunk.to_record_batch()
            assert batch["Transform3D:parent_frame"].to_pylist() == [["odom"]] * len(batch)
            actual.extend(zip(batch["sim_time"].cast("int64").to_pylist(),
                              batch["Transform3D:translation"].to_pylist()))
        assert actual == expected


def test_spatial_frames_preserve_raw_poses_and_follow_navigation():
    with archive_session(ROOT):
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        service = (node.service_builder(iox2.ServiceName.new(CAMERA_RIG_TOPIC)).publish_subscribe(CameraRig)
                   .user_header(TraceContext).history_size(1).subscriber_max_buffer_size(1).max_publishers(1)
                   .open_or_create())
        rig_port = service.publisher_builder().create()
        rig = CameraRig()
        for camera in (rig.left, rig.right, rig.down):
            camera.resolution[:] = (320, 240)
            camera.intrinsics[:] = (200., 200., 159.5, 119.5)
            camera.translation[:] = (.1, .05, 0.)
            camera.rotation_xyzw[:] = (0., 0., 0., 1.)
        rig_port.loan_uninit().write_payload(rig).send()
        process, path = recording()
        rig_port.update_connections()
        odom_port = publisher(node, "Firefly/Odometry", OdomMessage)
        prediction_port = publisher(node, VIO_PREDICTION_TOPIC, VioPrediction, VIO_PREDICTION_BUFFER_SIZE, 1)

        def send_pose(stamp, x, z, seq):
            odom_port.loan_uninit().write_payload(OdomMessage(
                timestamp=stamp, position_x=x, position_z=z, quat_w=1., is_initialized=True)).send()
            pred = VioPrediction(timestamp=stamp, sequence=seq)
            pred.position[:], pred.quat_xyzw[:] = (x, 0., z), (0., 0., 0., 1.)
            prediction_port.loan_uninit().write_payload(pred).send()

        truth_port = publisher(node, "Firefly/GroundTruth", OdomMessage)
        navigation_port = publisher(node, "Firefly/Navigation", NavigationMessage)
        geometry = publisher(node, "Firefly/Viz", VizMessage, 256, 8)
        sequence = 0

        def spatial(name, kind, stamp, xyz=(0., 0., 0.)):
            nonlocal sequence
            msg = VizMessage(kind=kind, timestamp=stamp, sequence=sequence)
            encoded = name.encode()
            msg.entity_len, msg.entity[:len(encoded)] = len(encoded), encoded
            msg.xyz[:], msg.quat_xyzw[:] = xyz, (0., 0., 0., 1.)
            sequence += 1
            return msg

        try:
            physics_time = 0.
            for _ in range(1000):
                physics_time += .001
            navigation_time = round(physics_time * 1e9) * 1e-9
            assert physics_time != navigation_time
            truth = OdomMessage(timestamp=physics_time, position_x=-13., position_z=.4, quat_w=1., is_initialized=True)
            navigation = NavigationMessage(odom=OdomMessage(timestamp=navigation_time, quat_w=1., is_initialized=True))
            navigation.rotation[:] = (0., 0., 0., 1.)
            truth_port.loan_uninit().write_payload(truth).send()
            time.sleep(.03)
            navigation_port.loan_uninit().write_payload(navigation).send()
            send_pose(1., 0., 0., 0)
            for name in ("vio/posterior/pose_imu_world", "plan/drone"):
                geometry.loan_uninit().write_payload(spatial(name, 1, 1.)).send()
            time.sleep(.03)
            send_pose(1.02, .25, 0., 1)
            time.sleep(.03)
            # A map correction moves odom, while the startup truth anchor stays fixed.
            navigation.odom.timestamp = 2.
            navigation.translation[:] = (2., 3., 0.)
            navigation.rotation[:] = (0., 0., 2 ** -.5, 2 ** -.5)
            navigation.revision = 1
            navigation_port.loan_uninit().write_payload(navigation).send()
            send_pose(2., 1., .026, 2)
            geometry.loan_uninit().write_payload(spatial("plan", 7, 2.)).send()
            line = spatial("plan/local_traj", 2, 2.)
            line.point_count = 2
            line.points[0][:], line.points[1][:] = (2., 4., .026), (2., 5., .026)
            geometry.loan_uninit().write_payload(line).send()
            time.sleep(.1)
        finally:
            assert process.stop() == 0, list(process.tail)

        _, logs = read(path)
        assert "recording complete" in logs
        components = {}
        for chunk in recording_chunks(path):
            batch = chunk.to_record_batch()
            for name in batch.schema.names:
                if name.startswith(("Transform3D:", "CoordinateFrame:", "Pinhole:")):
                    components.setdefault((chunk.entity_path, name), []).extend(batch.column(name).to_pylist())
        def component(entity, name):
            return components[(entity, name)]
        assert component("/frames/world", "Transform3D:translation") == [[pytest.approx([13., 0., -.4])]]
        assert component("/frames/world", "Transform3D:parent_frame") == [["map"]]
        assert component("/frames/odom", "Transform3D:translation") == [[[0., 0., 0.]], [[2., 3., 0.]]]
        assert component("/frames/odom", "Transform3D:quaternion")[1][0] == pytest.approx([0., 0., 2 ** -.5, 2 ** -.5])
        assert component("/vio/odom", "Transform3D:translation") == [[[0., 0., 0.]], [pytest.approx([1., 0., .026])]]
        assert component("/vio/prediction/pose_body_odom", "Transform3D:translation") == [
            [[0., 0., 0.]], [[.25, 0., 0.]], [pytest.approx([1., 0., .026])],
        ]
        assert component("/gt/pose", "Transform3D:translation") == [[pytest.approx([-13., 0., .4])]]
        assert component("/gt/pose", "Transform3D:parent_frame") == [["world"]]
        assert component("/vio/odom", "Transform3D:parent_frame") == [["odom"], ["odom"]]
        assert component("/vio/posterior/pose_imu_world", "Transform3D:parent_frame") == [["odom"]]
        assert component("/plan/drone", "Transform3D:parent_frame") == [["odom"]]
        assert component("/cameras/left", "Transform3D:parent_frame") == [["tf#/vio/prediction/pose_body_odom"]]
        assert component("/cameras/left", "Pinhole:parent_frame") == component("/cameras/left", "Transform3D:parent_frame")
        assert component("/plan/local_traj", "CoordinateFrame:frame") == [["odom"]]
        print({"rrd": str(path), "statistics": logs})


def test_fc_status_preserves_modes_and_measurement_times_without_viz():
    with archive_session(ROOT):
        process, path = recording()
        try:
            node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
            port = publisher(node, FC_STATUS_TOPIC, FcStatusMessage, FC_STATUS_BUFFER_SIZE, 1)
            modes = [(1., 0), (1.1, 1), (1.2, 2), (1.3, 3), (1.4, 3)]
            for seq, (stamp, mode) in enumerate(modes):
                port.loan_uninit().write_payload(FcStatusMessage(stamp, seq, mode)).send()
        finally:
            assert process.stop() == 0, list(process.tail)
        rows, logs = read(path)
        assert rows["fc/debug/state"] == [(round(t * 1e9), [mode]) for t, mode in modes]
        assert "recording complete" in logs


def test_metric_cards_use_measurement_time_and_preserve_sources():
    with archive_session(ROOT):
        process, path = recording()
        node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
        port = publisher(node, "Firefly/VizScalars", ScalarMessage, SCALAR_BUFFER_SIZE, VIZ_MAX_PUBLISHERS)
        samples = [("fc/debug/tick_rate", 1., [999.5]),
                   ("rootslam/frame_processing_ms", 1.1, [6.5]),
                   ("vio/prediction/posterior_age_s", 1.2, [.012]),
                   ("vio/diagnostics/tracks", 1.3, [90., 80., 70., 60.]),
                   ("fc/debug/landing_contact", 1.4, [2., .05, 1., 1.]),
                   ("fc/debug/altitude", 1.5, [1.]), ("fc/debug/altitude", 4.1, [1.])]
        samples.extend(("render/capture/publish_s", 1. + frame / 60., [0., 0., .008])
                       for frame in range(61))
        samples.sort(key=lambda sample: sample[1])
        try:
            predictions = publisher(node, VIO_PREDICTION_TOPIC, VioPrediction, VIO_PREDICTION_BUFFER_SIZE, 1)
            seq = 0
            for name, stamp, values in samples:
                if name == "vio/prediction/posterior_age_s":
                    time.sleep(.03)
                    pred = VioPrediction(timestamp=stamp, has_attitude=1, posterior_age_s=values[0])
                    pred.quat_xyzw[3] = 1.
                    predictions.loan_uninit().write_payload(pred).send()
                    time.sleep(.03)
                else:
                    port.loan_uninit().write_payload(scalar(name, stamp, seq, values)).send()
                    seq += 1
            time.sleep(.1)
        finally:
            assert process.stop() == 0, list(process.tail)
        actual, logs = read(path)
        expected = {}
        for name, stamp, values in samples:
            expected.setdefault(name, []).append((int(stamp * 1e9 + .5), values))
        for name, rows in expected.items():
            assert actual[name] == rows
        texts = {}
        for chunk in recording_chunks(path, content="/mimir/status/**"):
            batch = chunk.to_record_batch()
            texts.setdefault(chunk.entity_path.removeprefix("/mimir/status/"), []).extend(
                zip(batch["sim_time"].cast("int64").to_pylist(),
                    [row[0] for row in batch["TextDocument:text"].to_pylist()]))
        sample_times = {stamp for source in expected.values() for stamp, _ in source}
        for rows in texts.values():
            stamps = [stamp for stamp, _ in rows]
            assert stamps == sorted(set(stamps))
            assert set(stamps) <= sample_times
            assert stamps[-1] == max(sample_times) and "—" in rows[-1][1]
        for name, (available_from, expected_text) in {
            "fc/tick_rate": (1., "**999.5 Hz**"),
            "vio/processing": (1.1, "**6.5 ms**"),
            "vio/posterior_age": (1.2, "**12.0 ms**"),
            "vio/landmarks": (1.3, "**60 IDs**"),
            "camera/publish_rate": (2., "**60.0 FPS**"),
            "camera/publish_latency": (1., "**8.0 ms**"),
        }.items():
            matching = [stamp for stamp, text in texts[name] if text == expected_text]
            assert matching and min(matching) >= round(available_from * 1e9), name
        assert "recording complete" in logs
        print({"rrd": str(path), "statistics": logs})
