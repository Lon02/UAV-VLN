"""Bounded, timestamped RGB-D evidence for diagnosing a single flight."""
import json

import cv2
import numpy as np


class Evidence:
    def __init__(self, directory, config):
        self.directory = directory / 'evidence'
        self.directory.mkdir()
        self.config = config
        self.count = 0
        self.last_ns = None
        self.previous_signature = None

    def due(self, stamp_ns, visible_signature):
        if self.count >= self.config['max_samples']:
            return False
        elapsed = float('inf') if self.last_ns is None else (stamp_ns - self.last_ns) * 1e-9
        changed = self.previous_signature is not None and visible_signature != self.previous_signature
        self.previous_signature = visible_signature
        return elapsed >= self.config['interval_s'] or (changed and elapsed >= .4)

    def save(self, rgb, depth, detections, data):
        stem = str(data['stamp_ns'])
        labels = np.zeros(rgb.shape[:2], np.uint16)
        for index in reversed(range(len(detections))):
            labels[detections[index]['mask']] = index + 1
        # Replay must receive the same pixels as inference, not a JPEG-altered input.
        paths = {'rgb': stem + '.png', 'instances': stem + '_instances.png'}
        arrays = dict(rgb=cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), instances=labels)
        if depth is not None:
            paths['depth_mm'] = stem + '_depth.png'
            arrays['depth_mm'] = depth
        for name, array in arrays.items():
            options = [cv2.IMWRITE_PNG_COMPRESSION, 1] if name == 'rgb' else []
            if not cv2.imwrite(str(self.directory / paths[name]), array, options):
                raise OSError('Failed to save perception evidence: ' + paths[name])
        with (self.directory / 'index.jsonl').open('a') as handle:
            handle.write(json.dumps(dict(stamp_ns=data['stamp_ns'], files=paths,
                                         target_instance_ids=data['target_instance_ids'],
                                         candidate_instance_ids=data['candidate_instance_ids'])) + '\n')
        self.last_ns = data['stamp_ns']
        self.count += 1
