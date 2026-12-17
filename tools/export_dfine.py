#!/usr/bin/env python3
"""
D-FINE (COCO, N or S) to ONNX, and to Core ML on a Mac: for the detector test.

    git clone https://github.com/Peterande/D-FINE /tmp/dfine-src   (Apache-2.0)
    curl -LO https://github.com/Peterande/storage/releases/download/dfinev1.0/dfine_n_coco.pth
    pixi run -e ml python3 tools/export_dfine.py --src /tmp/dfine-src --weights dfine_n_coco.pth
    ... --coreml        the .mlpackage too (Mac only)

Writes models/dfine_<size>_coco.onnx: batch 1, 640 x 640, the official postprocessor
inside (inputs images and orig_target_sizes; outputs labels 0-79, boxes in pixels,
scores), as the official tools/deployment/export_onnx.py makes it but with a fixed batch,
which Core ML and TensorRT want. The .mlpackage is the model alone (boxes centre and size
0-1, logits): Core ML can't convert the postprocessor's gather, so cam_direct.py decodes
it as RF-DETR's. The size (n, s...) comes from the weights' name. docs/detector-test.md.
"""

import argparse
from pathlib import Path
import sys
import types

ROOT = Path(__file__).resolve().parents[1]
# The training code imports these at load time; exporting never calls them.
UNUSED = ['torch.utils.tensorboard', 'tensorboard', 'faster_coco_eval',
          'faster_coco_eval.core', 'faster_coco_eval.core.mask', 'faster_coco_eval.utils',
          'faster_coco_eval.utils.pytorch', 'pycocotools', 'pycocotools.coco',
          'pycocotools.cocoeval', 'pycocotools.mask', 'calflops', 'wandb']


class _Unused(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        return type(name, (), {'__init__': lambda *a, **k: None})


def stub_unused():
    for name in UNUSED:
        sys.modules.setdefault(name, _Unused(name))
        if '.' in name:
            parent, child = name.rsplit('.', 1)
            setattr(sys.modules[parent], child, sys.modules[name])


def load(src, weights, size):
    """Return D-FINE in deploy mode: (model, postprocessor)."""
    import torch
    sys.path.insert(0, str(src))
    stub_unused()
    from src.core import YAMLConfig
    import src.zoo.dfine.dfine_decoder as decoder

    linear = torch.nn.functional.linear

    class Functional:   # Integral's F.linear has a 1-D weight: Core ML takes a sum instead
        def __getattr__(self, name):
            return getattr(torch.nn.functional, name)

        @staticmethod
        def linear(x, w, b=None):
            return (x * w).sum(-1) if w.dim() == 1 else linear(x, w, b)

    decoder.F = Functional()
    cfg = YAMLConfig(str(Path(src) / f'configs/dfine/dfine_hgnetv2_{size}_coco.yml'),
                     resume=str(weights))
    cfg.yaml_cfg['HGNetv2']['pretrained'] = False
    state = torch.load(weights, map_location='cpu')
    cfg.model.load_state_dict(state['ema']['module'] if 'ema' in state else state['model'])
    return cfg.model.deploy(), cfg.postprocessor.deploy()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--src', required=True, help='a clone of github.com/Peterande/D-FINE')
    ap.add_argument('--weights', required=True, help='dfine_<size>_coco.pth')
    ap.add_argument('--coreml', action='store_true', help='the .mlpackage too (a Mac)')
    ap.add_argument('--out', default=str(ROOT / 'models'))
    args = ap.parse_args()
    import torch
    size = Path(args.weights).stem.split('_')[1]
    model, post = load(args.src, args.weights, size)

    class Whole(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.model, self.post = model, post

        def forward(self, images, orig_target_sizes):
            return self.post(self.model(images), orig_target_sizes)

    class Alone(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.model = model

        def forward(self, images):
            out = self.model(images)
            return out['pred_boxes'], out['pred_logits']

    x, sizes = torch.rand(1, 3, 640, 640), torch.tensor([[640, 640]])
    onnx = Path(args.out) / f'dfine_{size}_coco.onnx'
    with torch.no_grad():
        torch.onnx.export(Whole().eval(), (x, sizes), str(onnx), opset_version=17,
                          input_names=['images', 'orig_target_sizes'],
                          output_names=['labels', 'boxes', 'scores'],
                          do_constant_folding=True, dynamo=False)
    print(f'{onnx}: made')
    if args.coreml:
        import coremltools as ct
        program = torch.export.export(Alone().eval(), (x,)).run_decompositions({})
        ml = ct.convert(program, inputs=[ct.TensorType(name='images', shape=x.shape)],
                        minimum_deployment_target=ct.target.macOS15, convert_to='mlprogram')
        package = onnx.with_suffix('.mlpackage')
        ml.save(str(package))
        print(f'{package}: made (FP16, the model alone)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
