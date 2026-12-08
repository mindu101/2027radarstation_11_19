#!/usr/bin/env python3
"""Convert a T-DT or EGA vehicle ONNX to the camera pipeline's TensorRT ABI."""
import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile

import onnx
from onnx import TensorProto as T, helper as h
import tensorrt as trt

SIZE = 1280
MAX_BOXES = 24


def adapt(source, team):
    model = onnx.load(source)
    graph = model.graph
    if len(graph.input) != 1 or len(graph.output) != 1:
        raise ValueError('Expected one image input and one raw detection output')
    image, predictions = graph.input[0], graph.output[0]
    if team == 'ega':
        image_spec = ('images', [1, 3, SIZE, SIZE], (T.FLOAT, T.FLOAT16))
        output_spec = ('output0', [1, 5, 33600], (T.FLOAT, T.FLOAT16))
        expected_names = "{0: 'item'}"
    else:
        image_spec = ('images', [None, 3, None, None], (T.FLOAT,))
        output_spec = ('output0', [None, None, 5], (T.FLOAT,))
        expected_names = "{0: 'car'}"
    for tensor, (name, dims, types) in ((image, image_spec), (predictions, output_spec)):
        spec = tensor.type.tensor_type
        shape = [d.dim_value if d.HasField('dim_value') else None for d in spec.shape.dim]
        if tensor.name != name or spec.elem_type not in types or shape != dims:
            raise ValueError(f'Unsupported {team} tensor: {tensor.name} {shape}')
    if next((x.value for x in model.metadata_props if x.key == 'names'), '') != expected_names:
        raise ValueError(f'Expected the single-class {team} car model')

    if image.type.tensor_type.elem_type == T.FLOAT16:
        # The existing C++ preprocessor always writes float32. Keep the EGA graph in FP16.
        for node in graph.node:
            for i, name in enumerate(node.input):
                if name == image.name:
                    node.input[i] = 'et3_fp16_images'
        graph.node.insert(0, h.make_node('Cast', [image.name], ['et3_fp16_images'], to=T.FLOAT16))
        image.type.tensor_type.elem_type = T.FLOAT

    detections = predictions.name
    if team == 'ega':
        graph.node.append(h.make_node('Transpose', [detections], ['et3_anchors'], perm=[0, 2, 1]))
        detections = 'et3_anchors'
    if predictions.type.tensor_type.elem_type == T.FLOAT16:
        graph.node.append(h.make_node('Cast', [detections], ['et3_fp32_detections'], to=T.FLOAT))
        detections = 'et3_fp32_detections'
    outputs = [('num_dets', T.INT32, [1, 1]), ('det_boxes', T.FLOAT, [1, MAX_BOXES, 4]),
               ('det_scores', T.FLOAT, [1, MAX_BOXES]), ('det_classes', T.INT32, [1, MAX_BOXES])]
    graph.initializer.extend([h.make_tensor('et3_box_indices', T.INT64, [4], [0, 1, 2, 3]),
                              h.make_tensor('et3_score_index', T.INT64, [1], [4])])
    graph.node.extend([
        h.make_node('Gather', [detections, 'et3_box_indices'], ['et3_xywh'], axis=2),
        h.make_node('Gather', [detections, 'et3_score_index'], ['et3_scores'], axis=2),
        h.make_node('EfficientNMS_TRT', ['et3_xywh', 'et3_scores'], [x[0] for x in outputs],
                    domain='TRT', plugin_version='1', background_class=-1, box_coding=1,
                    class_agnostic=1, iou_threshold=0.45, score_threshold=0.30,
                    score_activation=0, max_output_boxes=MAX_BOXES),
    ])
    del graph.output[:]
    graph.output.extend(h.make_tensor_value_info(*x) for x in outputs)
    model.opset_import.append(h.make_opsetid('TRT', 1))
    return model


def build(model):
    logger = trt.Logger(trt.Logger.WARNING)
    trt.init_libnvinfer_plugins(logger, '')
    builder = trt.Builder(logger)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger)
    if not parser.parse(model.SerializeToString()):
        raise RuntimeError('\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    cfg = builder.create_builder_config()
    cfg.set_flag(trt.BuilderFlag.FP16)
    cfg.builder_optimization_level = 2
    shape = (1, 3, SIZE, SIZE)
    if -1 in network.get_input(0).shape:
        profile = builder.create_optimization_profile()
        profile.set_shape('images', shape, shape, shape)
        cfg.add_optimization_profile(profile)
    engine = builder.build_serialized_network(network, cfg)
    if engine is None:
        raise RuntimeError('TensorRT failed to build the vehicle model')
    data = bytes(engine)
    runtime = trt.Runtime(logger)
    check = runtime.deserialize_cuda_engine(data)
    expected = [('images', trt.float32), ('num_dets', trt.int32), ('det_boxes', trt.float32),
                ('det_scores', trt.float32), ('det_classes', trt.int32)]
    if check is None or [(n, check.get_tensor_dtype(n)) for n in check] != expected:
        raise RuntimeError('Engine does not match the camera pipeline tensor ABI')
    return data


def write_atomic(path, data):
    with NamedTemporaryFile(dir=path.parent, prefix=path.name + '.', delete=False) as temp:
        staging = Path(temp.name)
        try:
            temp.write(data)
            temp.close()
            staging.replace(path)
        finally:
            staging.unlink(missing_ok=True)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('onnx', type=Path, help='Vehicle model (T-DT RM2025.onnx or EGA car/best.onnx)')
    cli.add_argument('--profile', choices=['tdt', 'ega'], default='tdt')
    cli.add_argument('--output-dir', type=Path, default=(Path(__file__).resolve().parents[1]
                     / 'src/camera/pipeline/models'))
    args = cli.parse_args()
    model = adapt(args.onnx, args.profile)
    engine = build(model)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    stem = f'{args.profile}_car'
    write_atomic(args.output_dir / (stem + '.onnx'), model.SerializeToString())
    path = args.output_dir / (stem + '.engine')
    write_atomic(path, engine)
    print(f'Prepared {path}')


if __name__ == '__main__':
    main()
