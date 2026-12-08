#!/usr/bin/env python3
"""Build the EGA armor detector and number classifier for the ET3 camera pipeline."""
import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory

import onnx
from onnx import TensorProto as T, helper as h
import tensorrt as trt
import torch
from torch import nn
from torchvision.models import mobilenet_v2


def detector(source):
    model = onnx.load(source)
    g = model.graph
    names = next((x.value for x in model.metadata_props if x.key == 'names'), '')
    if (len(g.input) != 1 or len(g.output) != 1 or g.input[0].name != 'images'
            or g.output[0].name != 'output0' or names != "{0: 'dead', 1: 'red', 2: 'blue'}"):
        raise ValueError('Expected EGA armor_best.onnx with dead/red/blue detection classes')
    inp, out = (v.type.tensor_type for v in (g.input[0], g.output[0]))
    if (inp.elem_type != T.FLOAT or len(inp.shape.dim) != 4 or inp.shape.dim[1].dim_value != 3
            or inp.shape.dim[0].HasField('dim_value') or out.elem_type != T.FLOAT
            or len(out.shape.dim) != 3):
        raise ValueError('Expected EGA dynamic-batch FP32 I/O export')
    for dim in inp.shape.dim[2:]:
        dim.dim_value = 192
    outputs = [('num_dets', T.INT32, ['batch', 1]), ('det_boxes', T.FLOAT, ['batch', 4, 4]),
               ('det_scores', T.FLOAT, ['batch', 4]), ('det_classes', T.INT32, ['batch', 4])]
    g.initializer.extend([h.make_tensor('et3_armor_box_indices', T.INT64, [4], [0, 1, 2, 3]),
                          h.make_tensor('et3_armor_color_indices', T.INT64, [3], [4, 5, 6])])
    g.node.extend([
        h.make_node('Transpose', ['output0'], ['et3_armor_anchors'], perm=[0, 2, 1]),
        h.make_node('Gather', ['et3_armor_anchors', 'et3_armor_box_indices'], ['et3_armor_xywh'], axis=2),
        h.make_node('Gather', ['et3_armor_anchors', 'et3_armor_color_indices'], ['et3_armor_scores'], axis=2),
        h.make_node('EfficientNMS_TRT', ['et3_armor_xywh', 'et3_armor_scores'], [x[0] for x in outputs],
                    domain='TRT', plugin_version='1', background_class=-1, box_coding=1,
                    class_agnostic=1, iou_threshold=0.40, score_threshold=0.40,
                    score_activation=0, max_output_boxes=4),
    ])
    del g.output[:]
    g.output.extend(h.make_tensor_value_info(*x) for x in outputs)
    model.opset_import.append(h.make_opsetid('TRT', 1))
    return model.SerializeToString()


class DigitClassifier(nn.Module):
    def __init__(self, source):
        super().__init__()
        checkpoint = torch.load(source, map_location='cpu', weights_only=True)
        if list(checkpoint['class_names']) != ['1', '2', '3', '4', 'S', 'Q']:
            raise ValueError('Unexpected EGA number classifier labels')
        self.backbone = mobilenet_v2(weights=None, num_classes=6)
        self.load_state_dict(checkpoint['model_state_dict'], strict=True)

    def forward(self, images):
        score, label = self.backbone(images).softmax(dim=1).max(dim=1, keepdim=True)
        # trtyolo::ClassifyModel expects [batch, topk, (score, class)].
        return torch.stack((score, label.to(score.dtype)), dim=2)


def classifier(source):
    torch.set_num_threads(2)
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / 'digits.onnx'
        torch.onnx.export(DigitClassifier(source).eval(), (torch.zeros(1, 3, 64, 64),), str(path),
                          dynamo=False, opset_version=17, input_names=['images'], output_names=['topk'],
                          dynamic_axes={'images': {0: 'batch'}, 'topk': {0: 'batch'}})
        return path.read_bytes()


def engine(data, size, opt_batch, max_batch, outputs):
    log = trt.Logger(trt.Logger.WARNING)
    trt.init_libnvinfer_plugins(log, '')
    builder = trt.Builder(log)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, log)
    if not parser.parse(data):
        raise RuntimeError('\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    cfg = builder.create_builder_config()
    cfg.set_flag(trt.BuilderFlag.FP16)
    cfg.builder_optimization_level = 2
    profile = builder.create_optimization_profile()
    shapes = [(b, 3, size, size) for b in (1, opt_batch, max_batch)]
    profile.set_shape('images', *shapes)
    if cfg.add_optimization_profile(profile) < 0:
        raise RuntimeError('Could not configure batch profile')
    built = builder.build_serialized_network(network, cfg)
    if built is None:
        raise RuntimeError('Failed to build TensorRT engine')
    blob = bytes(built)
    rt = trt.Runtime(log)
    check = rt.deserialize_cuda_engine(blob)
    expected = [('images', trt.float32, (-1, 3, size, size)), *outputs]
    if check is None or [(n, check.get_tensor_dtype(n), tuple(check.get_tensor_shape(n)))
                         for n in check] != expected:
        raise RuntimeError('Unexpected TensorRT tensor ABI')
    return blob


def write_atomic(path, data):
    with NamedTemporaryFile(dir=path.parent, prefix=path.name + '.', delete=False) as temp:
        staged = Path(temp.name)
        try:
            temp.write(data)
            temp.close()
            staged.replace(path)
        finally:
            staged.unlink(missing_ok=True)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('weights_dir', type=Path, help='EGA Main_ws/weights directory')
    cli.add_argument('--output-dir', type=Path, default=Path(__file__).resolve().parents[1]
                     / 'src/camera/pipeline/models')
    args = cli.parse_args()
    armor = detector(args.weights_dir / 'armor/armor_best.onnx')
    digits = classifier(args.weights_dir / 'MobileNetv2.2.pth')
    armor_engine = engine(armor, 192, 4, 12, [
        ('num_dets', trt.int32, (-1, 1)), ('det_boxes', trt.float32, (-1, 4, 4)),
        ('det_scores', trt.float32, (-1, 4)), ('det_classes', trt.int32, (-1, 4)),
    ])
    digit_engine = engine(digits, 64, 8, 48, [('topk', trt.float32, (-1, 1, 2))])
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for stem, graph, binary in [('ega_armor', armor, armor_engine), ('ega_digit', digits, digit_engine)]:
        write_atomic(args.output_dir / (stem + '.onnx'), graph)
        path = args.output_dir / (stem + '.engine')
        write_atomic(path, binary)
        print(f'Prepared {path}', flush=True)


if __name__ == '__main__':
    main()
