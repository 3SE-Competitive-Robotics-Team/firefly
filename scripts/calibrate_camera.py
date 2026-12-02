"""Calibrate the packed Firefly stereo rig from a single Mimir recording."""

import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from PIL import Image
from rerun import ChannelDatatype, ColorModel

from firefly_workspace.recording import recording_chunks


STEREO_FORMAT = {
    "width": 640, "height": 240, "color_model": ColorModel.L.value,
    "channel_datatype": ChannelDatatype.U8.value, "pixel_format": None,
}


def calibrate(rrd: Path) -> None:
    if rrd.suffix != ".rrd" or not rrd.is_file():
        raise ValueError(f"Expected a single .rrd file: {rrd}")
    output = Path(__file__).resolve().parents[1] / "configs/camera/stereo.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent, prefix=".calibrate-") as directory:
        work = Path(directory)
        frame_count = 0
        for chunk in recording_chunks(rrd, content="/cameras/stereo/image"):
            batch = chunk.to_record_batch()
            if "Image:buffer" not in batch.schema.names:
                continue
            for buffer, formats in zip(batch["Image:buffer"], batch["Image:format"], strict=True):
                if formats.as_py() != [STEREO_FORMAT]:
                    raise ValueError("Expected a packed 640×240 grayscale U8 stereo image")
                pixels = buffer.values[0].values.to_numpy().reshape(240, 640)
                Image.fromarray(pixels).save(work / f"{frame_count:08}.png")
                frame_count += 1
        if frame_count == 0:
            raise ValueError("No frames at /cameras/stereo/image")

        manifest = {
            "version": 1,
            "topology": "rig_extrinsics",
            "cameras": [
                {
                    "id": eye,
                    "images": {"kind": "glob", "pattern": "*.png"},
                    "roi_xywh": [x, 0, 320, 240],
                }
                for eye, x in (("left", 0), ("right", 320))
            ],
            "pose_pairing": {"kind": "by_index"},
            "target": {"kind": "chessboard", "cols": 9, "rows": 6, "square_size_m": 0.025},
        }
        dataset = work / "dataset.json"
        dataset.write_text(json.dumps(manifest))
        subprocess.run([Path(sys.executable).with_name("vcal"), "run", dataset], check=True)
        (work / "calibration.json").replace(output)
    print(output)


if __name__ == "__main__":
    try:
        calibrate(Path(sys.argv[1]))
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
