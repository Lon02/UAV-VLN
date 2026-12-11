"""Fixed YOLOE segmentation with OpenVINO only (no torch/ultralytics at runtime).

The existing export follows Ultralytics v8.3.228. New candidate exports explicitly
declare the v8.4.191 image-resolution mask crop in their manifest.
Source: https://github.com/ultralytics/ultralytics/tree/v8.3.228 (AGPL-3.0).
"""
import json
from pathlib import Path
import time

import cv2
import numpy as np
import openvino as ov

ROOT = Path(__file__).resolve().parent


def letterbox(rgb, hw):
    h, w = rgb.shape[:2]
    th, tw = hw
    scale = min(th / h, tw / w)
    nw, nh = round(w * scale), round(h * scale)
    left, top = round((tw - nw) / 2 - .1), round((th - nh) / 2 - .1)
    resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    padded = cv2.copyMakeBorder(resized, top, th - nh - top, left, tw - nw - left,
                               cv2.BORDER_CONSTANT, value=(114, 114, 114))
    tensor = np.ascontiguousarray(padded.transpose(2, 0, 1)[None], dtype=np.float32)
    tensor *= 1 / 255.
    return tensor, (scale, left, top, nh, nw)


def suppress(boxes, scores, classes, iou, maximum):
    """Class-aware greedy NMS, bounded candidates and detections."""
    order = np.argsort(-scores, kind='stable')[:1000]
    keep = []
    area = np.maximum(0, boxes[:, 2] - boxes[:, 0]) * np.maximum(0, boxes[:, 3] - boxes[:, 1])
    while order.size and len(keep) < maximum:
        i = order[0]
        keep.append(i)
        rest = order[1:]
        lo = np.maximum(boxes[i, :2], boxes[rest, :2])
        hi = np.minimum(boxes[i, 2:], boxes[rest, 2:])
        wh = np.maximum(hi - lo, 0)
        inter = wh[:, 0] * wh[:, 1]
        overlap = inter / np.maximum(area[i] + area[rest] - inter, 1e-8)
        order = rest[(overlap <= iou) | (classes[rest] != classes[i])]
    return np.asarray(keep, dtype=np.int64)


def decode(prediction, prototypes, original_hw, input_hw, transform, config):
    """Return boxes and original-resolution boolean masks, in confidence order."""
    nc = len(config['classes'])
    pred = prediction[0].T
    classes = pred[:, 4:4 + nc].argmax(axis=1)
    scores = pred[np.arange(len(pred)), 4 + classes]
    valid = np.isfinite(pred).all(axis=1) & (scores >= config['confidence'])
    pred, classes, scores = pred[valid], classes[valid], scores[valid]
    if not len(pred):
        return []
    boxes = np.column_stack((pred[:, :2] - pred[:, 2:4] / 2,
                             pred[:, :2] + pred[:, 2:4] / 2))
    indices = suppress(boxes, scores, classes, config['iou'], config['max_detections'])
    proto = prototypes[0]
    _, ph, pw = proto.shape
    coeff = pred[indices, 4 + nc:]
    logits = (coeff @ proto.reshape(proto.shape[0], -1)).reshape(-1, ph, pw)
    scale, left, top, nh, nw = transform
    ih, iw = input_hw
    oh, ow = original_hw
    results = []
    mask_decode = config.get('mask_decode', 'prototype_crop')
    for n, i in enumerate(indices):
        b = boxes[i]
        if mask_decode == 'upsample_then_crop':
            # Ultralytics 8.4.191 crops at image resolution AFTER upsampling.
            # Cropping the prototype first can smear foreground outside the box.
            mask = cv2.resize(logits[n], (iw, ih), interpolation=cv2.INTER_LINEAR) > 0
            cols, rows = np.arange(iw)[None, :], np.arange(ih)[:, None]
            mask &= (cols >= b[0]) & (cols < b[2]) & (rows >= b[1]) & (rows < b[3])
            mask = mask[top:top + nh, left:left + nw].astype(np.uint8)
            mask = cv2.resize(mask, (ow, oh), interpolation=cv2.INTER_NEAREST) != 0
        else:
            # Preserve the v8.3.228 small-batch CPU convention for existing exports.
            bx = np.rint(b * np.array([pw / iw, ph / ih, pw / iw, ph / ih]))
            cols, rows = np.arange(pw)[None, :], np.arange(ph)[:, None]
            crop = (cols >= bx[0]) & (cols < bx[2]) & (rows >= bx[1]) & (rows < bx[3])
            mask = cv2.resize(logits[n] * crop, (iw, ih), interpolation=cv2.INTER_LINEAR)
            mask = mask[top:top + nh, left:left + nw]
            mask = cv2.resize(mask, (ow, oh), interpolation=cv2.INTER_LINEAR) > 0
        xyxy = (b - [left, top, left, top]) / scale
        xyxy = np.clip(xyxy, 0, [ow, oh, ow, oh])
        if xyxy[2] <= xyxy[0] or xyxy[3] <= xyxy[1] or not mask.any():
            continue
        results.append({'class_id': int(classes[i]), 'score': float(scores[i]),
                        'bbox_xyxy': xyxy.tolist(), 'mask': mask})
    return results


class Detector:
    def __init__(self, config, device=None):
        self.config = config
        path = ROOT / config['model']
        manifest = json.loads((path.parent / 'manifest.json').read_text())
        if manifest['classes'] != config['classes'] or manifest['input_hw'] != config['input_hw']:
            raise ValueError('config classes/input differ from static export; run src/engineering/perception/setup.sh')
        prompts = config.get('text_prompts', [c['name'] for c in config['classes']])
        exported_prompts = manifest.get('text_prompts', [c['name'] for c in manifest['classes']])
        if prompts != exported_prompts:
            raise ValueError('config text prompts differ from static export; run src/engineering/perception/setup.sh')
        mask_decode = manifest.get('mask_decode', 'prototype_crop')
        if mask_decode not in ('prototype_crop', 'upsample_then_crop'):
            raise ValueError(f'Unsupported exported mask decoder: {mask_decode}')
        self.decode_config = {**config, 'mask_decode': mask_decode}
        self.core = ov.Core()
        self.device = device or config['device']
        if self.device not in self.core.available_devices:
            raise RuntimeError(f'{self.device} unavailable; detected: {self.core.available_devices}')
        options = {'PERFORMANCE_HINT': ov.properties.hint.PerformanceMode.LATENCY,
                   'NUM_STREAMS': ov.properties.streams.Num(1),
                   'CACHE_DIR': str(ROOT / 'cache' / 'openvino')}
        if self.device == 'CPU':
            options.update(INFERENCE_NUM_THREADS=2, INFERENCE_PRECISION_HINT=ov.Type.f32)
        elif self.device == 'GPU':
            options['INFERENCE_PRECISION_HINT'] = ov.Type.f16
        self.compiled = self.core.compile_model(str(path), self.device, options)
        self.request = self.compiled.create_infer_request()
        self.outputs = list(self.compiled.outputs)
        assert list(self.compiled.input().shape) == [1, 3, *config['input_hw']]
        shapes = [list(o.shape) for o in self.outputs]
        if sorted(len(s) for s in shapes) != [3, 4]:
            raise ValueError(f'Expected raw detection/prototype outputs, got {shapes}')
        self.pred_index = next(i for i, s in enumerate(shapes) if len(s) == 3)
        self.proto_index = next(i for i, s in enumerate(shapes) if len(s) == 4)
        pred, proto = shapes[self.pred_index], shapes[self.proto_index]
        if pred[1] != 4 + len(config['classes']) + proto[1]:
            raise ValueError('Exported detection channels do not match static vocabulary/masks')

    def predict(self, rgb):
        start = time.perf_counter()
        tensor, transform = letterbox(rgb, self.config['input_hw'])
        before_infer = time.perf_counter()
        # Single reusable request: no throughput queue, no hidden CPU fallback.
        self.request.infer({self.compiled.input(): tensor})
        after_infer = time.perf_counter()
        pred = self.request.get_output_tensor(self.pred_index).data
        proto = self.request.get_output_tensor(self.proto_index).data
        detections = decode(pred, proto, rgb.shape[:2], self.config['input_hw'], transform, self.decode_config)
        end = time.perf_counter()
        return detections, {'preprocess_ms': (before_infer - start) * 1000,
                            'inference_ms': (after_infer - before_infer) * 1000,
                            'postprocess_ms': (end - after_infer) * 1000,
                            'total_ms': (end - start) * 1000}


def surface_point(mask, depth_mm, intrinsics, depth_range, minimum=30, distortion=None):
    """Robust visible-surface point in optical frame, not object center or nav goal.

    Use the dominant 10 cm depth cluster inside an eroded object mask; holes and
    background behind chair slats are not filled. No depth means no 3-D point.
    """
    inner = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    v, u = np.nonzero(inner & (depth_mm > 0))
    if len(u) < minimum:
        return None
    z = depth_mm[v, u].astype(np.float32) * .001
    valid = (z >= depth_range[0]) & (z <= depth_range[1])
    u, v, z = u[valid], v[valid], z[valid]
    if len(z) < minimum:
        return None
    hist, edges = np.histogram(z, bins=np.arange(depth_range[0], depth_range[1] + .1, .1))
    peak = np.argmax(hist)
    center = (edges[peak] + edges[peak + 1]) / 2
    keep = np.abs(z - center) <= .15
    u, v, z = u[keep], v[keep], z[keep]
    if len(z) < minimum:
        return None
    fx, fy, cx, cy = intrinsics
    if fx <= 0 or fy <= 0:
        raise ValueError('Invalid camera intrinsics')
    if distortion is not None and any(abs(x) > 1e-8 for x in distortion):
        k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]])
        uv = np.column_stack((u, v)).astype(np.float64).reshape(-1, 1, 2)
        rays = cv2.undistortPoints(uv, k, np.asarray(distortion)).reshape(-1, 2)
        points = np.column_stack((rays * z[:, None], z))
    else:
        points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    return {'point_m': np.median(points, axis=0).tolist(), 'pixels': len(z),
            'depth_mad_m': float(np.median(np.abs(z - np.median(z))))}
