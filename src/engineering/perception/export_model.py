"""CPU-only export of fixed YOLOE text classes; no training or runtime text encoder."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np
import openvino as ov
import torch
import ultralytics
from ultralytics import YOLOE
import yaml

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=ROOT/'config.yaml')
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    names = [c['name'] for c in config['classes']]
    prompts = config.get('text_prompts', names)
    if not names or len(names) != len(set(names)):
        raise ValueError('Static classes must be nonempty and unique')
    if len(prompts) != len(names) or any(not isinstance(p, str) or not p.strip() for p in prompts):
        raise ValueError('One nonempty text prompt is required per class ID')
    torch.set_num_threads(2)
    model_dir = ROOT / 'models'
    model_dir.mkdir(exist_ok=True)
    os.chdir(model_dir)
    # Older configs keep their original checkpoint; the selected demo sets 26s explicitly.
    checkpoint_name = config.get('checkpoint', 'yoloe-11s-seg.pt')
    releases = {'yoloe-11s-seg.pt': 'v8.3.0', 'yoloe-26s-seg.pt': 'v8.4.0'}
    checkpoint = model_dir / checkpoint_name
    url = f'https://github.com/ultralytics/assets/releases/download/{releases[checkpoint_name]}/{checkpoint_name}'
    if not checkpoint.exists():
        part = checkpoint.with_suffix('.part')
        subprocess.run(['curl', '--fail', '--location', '--retry', '3', '--output', str(part), url], check=True)
        part.replace(checkpoint)
    model = YOLOE(str(checkpoint))
    model.to('cpu')
    model.set_classes(prompts, model.get_text_pe(prompts))
    model.save(str(model_dir / checkpoint_name.replace('-seg.pt', '-static.pt')))
    # ONNX avoids bringing the PyTorch frontend into the runtime environment.
    onnx = model.export(format='onnx', imgsz=config['input_hw'], device='cpu',
                        dynamic=False, half=False, simplify=False, opset=17, nms=None)
    dest = (ROOT / config['model']).parent
    dest.mkdir(parents=True, exist_ok=True)
    converted = ov.convert_model(onnx)
    ov.save_model(converted, dest / 'model.xml', compress_to_fp16=True)
    manifest = {
        'architecture': checkpoint.stem.replace('yoloe', 'YOLOE'), 'checkpoint_url': url,
        'ultralytics': ultralytics.__version__, 'openvino': ov.__version__,
        'torch': torch.__version__, 'classes': config['classes'], 'text_prompts': prompts,
        'input_hw': config['input_hw'], 'input': 'RGB float32 NCHW / 255, letterbox 114',
        'weights_storage': 'FP16', 'static_prompts': True,
        'mask_decode': 'upsample_then_crop', 'end2end': False,
        'outputs': [{'names': list(o.get_names()), 'shape': list(o.shape)} for o in converted.outputs],
        'source': f'https://github.com/ultralytics/ultralytics/tree/v{ultralytics.__version__}',
        'license': 'AGPL-3.0; see models/LICENSE.ultralytics',
    }
    (dest / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False)+'\n')
    package = Path(ultralytics.__file__).parent
    for p in [package.parent / f'ultralytics-{ultralytics.__version__}.dist-info/licenses/LICENSE', package / 'LICENSE']:
        if p.is_file():
            shutil.copyfile(p, model_dir / 'LICENSE.ultralytics')
            break
    # The fresh export must compile and have expected static tensor dimensions.
    core = ov.Core()
    compiled = core.compile_model(str(dest / 'model.xml'), 'CPU',
                                 {'INFERENCE_NUM_THREADS': 2, 'NUM_STREAMS': 1})
    h, w = config['input_hw']
    result = compiled([np.zeros((1, 3, h, w), np.float32)])
    assert len(result) == 2 and all(np.isfinite(v).all() for v in result.values())
    print(json.dumps(manifest, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
