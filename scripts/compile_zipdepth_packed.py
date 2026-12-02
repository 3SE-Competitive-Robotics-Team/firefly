"""Build packed ZipDepth from the frozen planar ONNX and ACUITY mixed graph."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import pickle
import shutil
import subprocess
import sys

import numpy as np
import onnx
from onnx import numpy_helper
import yaml


def align_right_onnx(graph):
    weights = {value.name: value for value in graph.initializer}

    def replace(name, array):
        weights[name].CopyFrom(numpy_helper.from_array(array, name))

    # For a left-image pixel x, positive disparity d samples the right eye at x - d.
    pad = numpy_helper.to_array(weights["rpad"])
    if pad.tolist() != [0, 0, 0, 0, 0, 0, 0, 64]:
        raise ValueError("Unexpected frozen right-eye padding")
    width = int(pad[-1])
    replace("rpad", np.roll(pad, 4))
    for node in graph.node:
        if node.op_type == "Slice" and node.input[0] == "right_padded":
            _, start, end, _ = node.input
            disparity = numpy_helper.to_array(weights[start])
            replace(start, width - disparity)
            replace(end, width - disparity + 320)
    for name in ("border", "fine_border"):
        replace(name, numpy_helper.to_array(weights[name])[..., ::-1].copy())


def packed_onnx(source, output):
    model = onnx.load(str(source))
    graph = model.graph
    port, = graph.input
    shape = port.type.tensor_type.shape.dim
    if port.name != "pair" or [d.dim_value for d in shape] != [1, 2, 240, 320]:
        raise ValueError("Expected the planar UINT8 ZipDepth source")
    if port.type.tensor_type.elem_type != onnx.TensorProto.UINT8:
        raise ValueError("Expected a UINT8 source")
    shape[1].dim_value, shape[3].dim_value = 1, 640
    consumers = {node.output[0]: node for node in graph.node if port.name in node.input}
    if set(consumers) != {"left", "right_u8"}:
        raise ValueError("Expected the original left and right input slices")
    replaced = set()
    for name, offset in (("left", 0), ("right_u8", 320)):
        node = consumers[name]
        if node.op_type != "Slice":
            raise ValueError(f"Expected a Slice node for {name}")
        replaced.update(node.input[1:4])
        for i, (suffix, value) in enumerate(
            zip(("start", "end", "axis"), (offset, offset + 320, 3)), 1
        ):
            key = f"packed_{name}_{suffix}"
            graph.initializer.append(numpy_helper.from_array(np.array([value], dtype=np.int64), key))
            node.input[i] = key
    unused = replaced - {name for node in graph.node for name in node.input}
    for i in reversed(range(len(graph.initializer))):
        if graph.initializer[i].name in unused:
            del graph.initializer[i]
    align_right_onnx(graph)
    onnx.checker.check_model(model)
    onnx.save(model, str(output))


def packed_acuity(source, output):
    graph = json.loads((source / "graph.quantize.json").read_text())
    layers = graph["Layers"]
    input_id, = (key for key, layer in layers.items() if layer["op"] == "input")
    port = layers[input_id]["parameters"]
    if port["shape"] != [1, 2, 240, 320] or port["type"] != "uint8":
        raise ValueError("Expected the frozen planar ACUITY input")
    port["shape"] = [1, 1, 240, 640]
    permute_id, = (key for key, layer in layers.items() if f"@{input_id}:out0" in layer["inputs"])
    if layers[permute_id]["parameters"]["perm"] != [0, 2, 3, 1]:
        raise ValueError("Expected the ACUITY NCHW to NHWC permute")
    consumers = {
        layer["name"]: layer for layer in layers.values()
        if f"@{permute_id}:out0" in layer["inputs"]
    }
    if set(consumers) != {"left", "right_u8"}:
        raise ValueError("Expected exactly two ACUITY eye slices")
    for eye, name in enumerate(("left", "right_u8")):
        layer = consumers[name]
        params = layer["parameters"]
        if layer["op"] != "slice" or params != {"begin": [0, 0, 0, eye], "size": [1, 240, 320, 1]}:
            raise ValueError(f"Unexpected ACUITY planar slice for {name}")
        params["begin"] = [0, 0, 320 * eye, 0]
    names = {layer["name"]: key for key, layer in layers.items()}
    right_pad = names["right_padded"]
    padding = layers[right_pad]["parameters"]["padding_value"][2]
    if padding != [0, 64]:
        raise ValueError("Unexpected frozen ACUITY right-eye padding")
    padding.reverse()
    for layer in layers.values():
        if layer["inputs"] == [f"@{right_pad}:out0"] and layer["op"] == "slice":
            begin = layer["parameters"]["begin"]
            begin[2] = padding[0] - begin[2]

    # ACUITY stores constants in NHWC order in its pickled NumPy model data.
    with (source / "graph.data").open("rb") as stream:
        data = pickle.load(stream)
    for name in ("border", "fine_border"):
        variable = data.item()[names[name]]
        variable["data"] = variable["data"][:, :, ::-1, :].copy()
    with (output / "graph.data").open("wb") as stream:
        pickle.dump(data, stream, protocol=4)
    (output / "graph.quantize.json").write_text(json.dumps(graph, indent=4) + "\n")
    meta = yaml.safe_load((source / "in.yml").read_text())
    database, = meta["input_meta"]["databases"]
    port, = database["ports"]
    if port["lid"] != input_id or port["shape"] != [1, 2, 240, 320]:
        raise ValueError("Unexpected ACUITY planar metadata")
    port["shape"] = [1, 1, 240, 640]
    port["preprocess"].update(mean=[0.], scale=[1.])
    (output / "in.yml").write_text(yaml.safe_dump(meta))
    for name in ("graph.quantize", "out.yml"):
        shutil.copyfile(source / name, output / name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("planar_onnx", type=Path)
    parser.add_argument("mixed_acuity", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    model = out / "metric-center-fine4-640x240.onnx"
    packed_onnx(args.planar_onnx, model)
    packed_acuity(args.mixed_acuity, out)
    pegasus = Path(os.environ["ACUITY_PATH"]) / "pegasus.py"
    subprocess.run(
        [sys.executable, str(pegasus), "export", "ovxlib",
         "--model", "graph.quantize.json", "--model-data", "graph.data",
         "--model-quantize", "graph.quantize", "--with-input-meta", "in.yml",
         "--postprocess-file", "out.yml", "--dtype", "quantized", "--target-ide-project", "linux64",
         "--pack-nbg-unify", "--viv-sdk", os.environ["VIV_SDK"],
         "--optimize", "VIP9000NANODI_PLUS_PID0X1000003B", "--output-path", "wksp/depth"],
        cwd=out, check=True,
    )
    nbg = out / "metric-center-fine4-640x240.nb"
    data = (out / "wksp_nbg_unify/network_binary.nb").read_bytes()
    if data[:4] != b"VPMN" or int.from_bytes(data[8:12], "little") != 0x1000003B:
        raise ValueError("Expected an A733 NBG binary")
    nbg.write_bytes(data)
    for file in (args.planar_onnx,
                 *(args.mixed_acuity / name for name in
                   ("graph.quantize.json", "graph.data", "graph.quantize", "in.yml", "out.yml")),
                 model, nbg):
        print(f"{hashlib.sha256(file.read_bytes()).hexdigest()}  {file}")


if __name__ == "__main__":
    main()
