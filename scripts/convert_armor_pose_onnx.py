#!/usr/bin/env python3
"""Convert an Ultralytics YOLO26-Pose ONNX model for OpenCV 4.5.4 DNN.

Why this script exists
----------------------
The training project exports `best_opset12.onnx` (opset 12).  OpenCV 4.5.4
cannot import the 3-output `Split` used by YOLO26 attention, and its
elementwise layers fail on a few 3D/4D broadcasts in the box-decoding head.
The C++ detector only needs the class scores and the four keypoints, so this
script rewrites the graph into equivalent, OpenCV-friendly operations:

1. Every `Split` becomes one or more `Slice` nodes with explicit starts/ends.
2. Oversized broadcast constants in `Mul`/`Add`/`Sub`/`Div` are materialized
   to the output shape, so OpenCV sees two equal-shaped inputs.

The box rows of the converted model remain numerically different under
OpenCV 4.5.4.  The C++ code deliberately ignores them and rebuilds a box from
the four keypoints, which match ONNX Runtime to < 0.001 px.

Usage
-----
    python3 scripts/convert_armor_pose_onnx.py \
        <best_opset12.onnx> assets/models/armor_pose_opencv.onnx

Requires: onnx, numpy.  Use the training virtual environment if the system
Python does not have them.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper, shape_inference


def replace_splits(model: onnx.ModelProto) -> int:
    """Replace Split nodes with equivalent Slice nodes.

    OpenCV 4.5.4's ONNX importer handles a 2-output Split only in simple
    cases; YOLO26 attention has a 3-output Split.  Slice is supported and
    gives the same result for a statically known `split` attribute.
    """
    graph = model.graph
    new_nodes = []
    slice_count = 0

    for node in graph.node:
        if node.op_type != "Split":
            new_nodes.append(node)
            continue

        axis = 1
        splits = None
        for attribute in node.attribute:
            value = helper.get_attribute_value(attribute)
            if attribute.name == "axis":
                axis = int(value)
            elif attribute.name == "split":
                splits = [int(v) for v in value]

        if splits is None:
            raise RuntimeError(
                f"Split node without explicit split sizes: {node.name}. "
                "Re-export with static shapes before converting."
            )

        offset = 0
        for output, size in zip(node.output, splits):
            suffix = slice_count
            slice_count += 1
            starts = helper.make_tensor(
                f"{node.name}_starts_{suffix}", TensorProto.INT64, [1], [offset]
            )
            ends = helper.make_tensor(
                f"{node.name}_ends_{suffix}", TensorProto.INT64, [1], [offset + size]
            )
            axes = helper.make_tensor(
                f"{node.name}_axes_{suffix}", TensorProto.INT64, [1], [axis]
            )
            graph.initializer.extend([starts, ends, axes])
            new_nodes.append(
                helper.make_node(
                    "Slice",
                    [node.input[0], starts.name, ends.name, axes.name],
                    [output],
                    name=f"{node.name}_slice_{suffix}",
                )
            )
            offset += size

    graph.ClearField("node")
    graph.node.extend(new_nodes)
    return slice_count


def materialize_broadcast_constants(model: onnx.ModelProto):
    """Give elementwise constants the same shape as the node output.

    OpenCV 4.5.4's Mul/Add/Sub/Div layers are reliable when both inputs have
    the same shape.  We only materialize non-scalar constants whose target
    shape is known and not huge, which keeps the model size reasonable.

    Returns ``(model, changed)`` because ``shape_inference.infer_shapes``
    returns a new model object.
    """
    model = shape_inference.infer_shapes(model)
    graph = model.graph
    value_info = {
        value.name: value
        for value in list(graph.value_info) + list(graph.input) + list(graph.output)
    }
    initializers = {init.name: init for init in graph.initializer}

    def static_shape(name: str):
        value = value_info.get(name)
        if value is None or not value.type.HasField("tensor_type"):
            return None
        tensor_type = value.type.tensor_type
        if not tensor_type.HasField("shape"):
            return None
        dims = []
        for dim in tensor_type.shape.dim:
            if not dim.HasField("dim_value"):
                return None
            dims.append(int(dim.dim_value))
        return tuple(dims)

    changed = 0
    for node in graph.node:
        if node.op_type not in ("Mul", "Add", "Sub", "Div"):
            continue
        output_shape = static_shape(node.output[0])
        if output_shape is None:
            continue
        output_size = int(np.prod(output_shape))
        if output_size <= 0 or output_size > 1_000_000:
            continue

        for index, input_name in enumerate(list(node.input)):
            init = initializers.get(input_name)
            if init is None:
                continue
            array = numpy_helper.to_array(init)
            if array.size <= 1 or tuple(array.shape) == output_shape:
                continue
            try:
                materialized = np.broadcast_to(array, output_shape).copy()
            except ValueError:
                continue

            new_name = f"{node.name}_materialized_{index}"
            new_init = numpy_helper.from_array(materialized, new_name)
            graph.initializer.append(new_init)
            initializers[new_name] = new_init
            node.input[index] = new_name
            changed += 1
            print(
                f"  materialize {node.op_type} {node.name}: "
                f"{tuple(array.shape)} -> {output_shape}"
            )

    return model, changed


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Convert YOLO26-Pose ONNX for OpenCV 4.5.4 DNN."
    )
    parser.add_argument("input", type=Path, help="Ultralytics best_opset12.onnx")
    parser.add_argument("output", type=Path, help="converted ONNX path")
    args = parser.parse_args()

    if not args.input.is_file():
        print(f"input not found: {args.input}", file=sys.stderr)
        return 1

    model = onnx.load(str(args.input))
    print(f"loaded {args.input}")

    slices = replace_splits(model)
    print(f"replaced Split with Slice: {slices} nodes")

    model, materialized = materialize_broadcast_constants(model)
    print(f"materialized broadcast constants: {materialized}")

    onnx.checker.check_model(model)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(args.output))
    print(f"saved {args.output}")
    print(
        "note: box rows are not used by the C++ detector; it rebuilds the "
        "box from the four keypoints."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
