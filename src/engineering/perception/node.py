"""Latest RGB consumer with LiDAR surfaces and auxiliary aligned depth. No flight IO."""
from collections import deque
from array import array as ByteArray
import copy
import json
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import psutil
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, CompressedImage, PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener

from detector import Detector, surface_point
from target import category_request
from frames import transform_point, camera_view
from tracking import box_appearance, ObjectTracks
from lidar import LidarGeometry
from evidence import Evidence
from scope import box_field_evidence
from images import image_array


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class PerceptionNode(Node):
    def __init__(self, config, output, target=None):
        super().__init__('object_perception')
        cv2.setNumThreads(1)
        self.config = config
        self.output = Path(output)
        self.detector = Detector(config)
        self.started = time.monotonic()
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.wake = threading.Event()
        self.fatal = None
        self.rgb = deque(maxlen=4)
        self.depth = deque(maxlen=4)
        self.latest = None
        self.result = None
        self.last_selected = None
        self.first_rgb_received = None
        self.info = None
        self.receipts = deque(maxlen=600)
        self.durations = deque(maxlen=600)
        self.ages = deque(maxlen=600)
        self.count = 0
        self.status = 'waiting_rgb_info'
        self.observed_classes = set()
        self.peak_rss = 0
        self.summary = {}
        self.target_request = target
        self.target_positive_frames = 0
        self.candidate_positive_frames = 0
        self.target_frames = 0
        self.preview_saved = False
        self.positive_preview_saved = False
        self.raw_saved = False
        self.world_frame = config.get('world_frame', 'odom')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=3.))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.world_status = 'waiting_for_transform'
        self.tracks = ObjectTracks(config['tracking'], config['lidar'],config.get('field_scope'))
        self.lidar = LidarGeometry(config['lidar'], self.tf_buffer, self.world_frame)
        self.lidar_status = dict(status='waiting_cloud')
        self.evidence = Evidence(self.output, config['evidence'])
        self.objects_pub = self.create_publisher(String, '/perception/objects', 1)
        self.tracks_pub = self.create_publisher(String, '/perception/targets', 1)
        self.markers_pub = self.create_publisher(MarkerArray, '/perception/target_markers', 1)
        self.image_pub = self.create_publisher(Image, '/perception/image', 1)
        self.compressed_pub = self.create_publisher(CompressedImage, '/perception/image/compressed', 1)
        self.mask_pub = self.create_publisher(Image, '/perception/instances', 1)
        self.status_pub = self.create_publisher(String, '/perception/status', 1)
        self.create_subscription(String, '/perception/target_class', self.target_callback, 1)
        # Official camera publishes reliable DEFAULT QoS. Match it to avoid
        # fragmented RGB/Depth losses; application buffers remain bounded/latest-only.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, config['rgb_topic'], self.rgb_callback, qos)
        self.create_subscription(Image, config['depth_topic'], self.depth_callback, qos)
        self.create_subscription(CameraInfo, config['camera_info_topic'], self.info_callback, qos)
        self.create_subscription(PointCloud2, config['lidar']['topic'], self.lidar.add,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(.01, self.publish_result)
        self.create_timer(2., self.publish_status)
        self.create_timer(.2, self.publish_tracks)
        self.worker = threading.Thread(target=self.process, name='single_inference')
        self.worker.start()

    def target_callback(self, msg):
        try:
            request = category_request(msg.data, self.config['classes'], source='category_topic')
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        self.target_request = request
        self.tracks.clear()
        self.target_positive_frames = self.target_frames = 0
        self.candidate_positive_frames = 0
        self.preview_saved = self.positive_preview_saved = False
        self.get_logger().info(f'Target category: {request["category"] if request else "all"}')

    def info_callback(self, msg):
        with self.lock:
            self.info = msg
            self.match()

    def rgb_callback(self, msg):
        if self.first_rgb_received is None:
            self.first_rgb_received = time.monotonic()
        self.receipts.append((time.monotonic(), stamp_ns(msg.header.stamp)))
        with self.lock:
            self.rgb.append(msg)
            self.match()

    def depth_callback(self, msg):
        with self.lock:
            self.depth.append(msg)
            self.match()

    def match(self):
        if not self.rgb or self.info is None:
            return
        # Select newest matching image, not oldest queued pair.
        for rgb in reversed(self.rgb):
            ns = stamp_ns(rgb.header.stamp)
            if self.last_selected is not None and ns <= self.last_selected:
                continue
            info = self.info
            if (rgb.width, rgb.height) != (info.width, info.height):
                self.status = 'invalid_camera_info_dimensions'
                return
            if not rgb.header.frame_id or rgb.header.frame_id != info.header.frame_id:
                self.status = 'unaligned_optical_frames'
                return
            if info.distortion_model not in ('plumb_bob', 'rational_polynomial', ''):
                self.status = 'unsupported_camera_distortion'
                return
            if info.k[0] <= 0 or info.k[4] <= 0:
                self.status = 'invalid_camera_intrinsics'
                return
            self.last_selected = ns
            self.latest = (rgb, info)
            self.wake.set()
            return

    def matched_depth(self, rgb):
        """Called under input lock; depth is optional evidence, not a detection gate."""
        if not self.depth:
            return None, 'missing'
        dep = min(self.depth, key=lambda d: abs(stamp_ns(d.header.stamp)-stamp_ns(rgb.header.stamp)))
        if abs(stamp_ns(dep.header.stamp)-stamp_ns(rgb.header.stamp))*1e-9 > self.config['rgb_depth_slop_s']:
            return None, 'not_synchronized'
        if (dep.width, dep.height, dep.header.frame_id, dep.encoding) != \
           (rgb.width, rgb.height, rgb.header.frame_id, '16UC1'):
            return None, 'not_aligned'
        return dep, 'aligned'

    def process(self):
        interval = 1. / self.config['max_inference_hz']
        next_start = 0.
        try:
            while not self.stop.is_set():
                self.wake.wait(.1)
                if self.stop.wait(max(0., next_start - time.monotonic())):
                    break
                with self.lock:
                    item, self.latest = self.latest, None
                    self.wake.clear()
                    dep_msg, depth_status = self.matched_depth(item[0]) if item else (None, 'missing')
                if item is None:
                    continue
                rgb_msg, info = item
                begin = time.monotonic()
                next_start = begin + interval
                if begin - self.first_rgb_received < self.config.get('camera_warmup_s', 5.0):
                    self.status = 'camera_warming_up'
                    continue
                age_s = (self.get_clock().now().nanoseconds - stamp_ns(rgb_msg.header.stamp)) * 1e-9
                if age_s > self.config['max_input_age_s'] or age_s < -.05:
                    self.status = 'stale_or_future_camera_stamp'
                    continue
                rgb = image_array(rgb_msg)
                dep = image_array(dep_msg) if dep_msg is not None else None
                detections, timing = self.detector.predict(rgb)
                intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])
                geometry_started = time.perf_counter()
                for detection in detections:
                    detection['surface'] = surface_point(
                        detection['mask'], dep, intrinsics, self.config['depth_range_m'],
                        self.config['min_depth_pixels'], list(info.d)) if dep is not None else None
                    detection['appearance'] = None
                    if (self.config['box_appearance']['enabled'] and
                            self.config['classes'][detection['class_id']]['name'] == 'box'):
                        detection['appearance'] = box_appearance(
                            rgb, detection['mask'], self.config['box_appearance'])
                target = self.target_request
                masks = {i:det['mask'] for i, det in enumerate(detections, 1)
                         if target and det['class_id'] == target['class_id'] and
                         (det['appearance'] is None or det['appearance']['label'] == 'brown')}
                geometry = self.lidar.measure(rgb_msg.header, info, masks)
                timing['geometry_ms'] = (time.perf_counter() - geometry_started) * 1000
                timing['total_ms'] += timing['geometry_ms']
                output_age = (self.get_clock().now().nanoseconds - stamp_ns(rgb_msg.header.stamp)) * 1e-9
                with self.lock:
                    self.result = (rgb_msg, dep_msg, info, detections, timing, age_s, output_age,
                                   geometry, depth_status)
                self.count += 1
                self.durations.append(timing['total_ms'])
                self.ages.append(output_age * 1000)
                self.status = 'running'
        except Exception as exc:
            self.fatal = exc
            self.status = 'inference_error'
            self.get_logger().error(repr(exc))
            self.stop.set()

    @staticmethod
    def ros_image(array, header, encoding):
        msg = Image()
        msg.header = copy.deepcopy(header)
        msg.height, msg.width = array.shape[:2]
        msg.encoding = encoding
        msg.is_bigendian = False
        msg.step = array.strides[0]
        # ROS's generic sequence setter checks every byte in Python. An array
        # buffer takes its bulk path, important for the annotated 848x480 stream.
        msg.data = ByteArray('B', np.ascontiguousarray(array).tobytes())
        return msg

    def publish_result(self):
        with self.lock:
            result, self.result = self.result, None
        if result is None:
            return
        rgb_msg, dep_msg, info, detections, timing, input_age, output_age, geometry, depth_status = result
        target = self.target_request
        transform = geometry['camera_transform']
        transform_error = geometry['error'] if transform is None else None
        self.world_status = 'ready_at_image_stamp' if transform else 'transform_unavailable_at_image_stamp'
        self.lidar_status = {k:v for k,v in geometry.items()
                             if k not in ('camera_transform', 'project', 'groups')}
        objects = []
        view = camera_view(geometry['camera_transform'], self.world_frame)
        scope_config = self.config.get('field_scope',{})
        groups = dict(geometry['groups'])
        for i, det in enumerate(detections, 1):
            category = self.config['classes'][det['class_id']]
            self.observed_classes.add(category['name'])
            objects.append({'instance_id': i, **category, 'score': det['score'],
                            'bbox_xyxy': det['bbox_xyxy'], 'surface_camera': det['surface'],
                            'surface_odom': {'frame_id': self.world_frame,
                                             'point_m': transform_point(det['surface']['point_m'], transform)}
                                            if transform is not None and det['surface'] else None,
                            'is_target': bool(target and det['class_id'] == target['class_id']),
                            'appearance': det['appearance'], 'world_frame': self.world_frame})
            obj = objects[-1]
            obj['target_candidate'] = bool(obj['is_target'] and
                (obj['appearance'] is None or obj['appearance']['label'] == 'brown'))
            obj['visual_candidate'] = obj['target_candidate']
            obj['field_scope'] = dict(status='unrestricted' if obj['is_target'] else 'not_target')
            if scope_config.get('enabled') and obj['is_target']:
                footprint, selected, state = box_field_evidence(det['bbox_xyxy'],view,info,scope_config,
                    groups.get(i,[]),self.config['tracking']['association_distance_m'])
                obj['field_scope'] = footprint
                obj['target_candidate'] &= obj['field_scope']['status'] == 'inside'
                groups[i] = selected
                obj['range_scope'] = state
            obj['depth_surface_odom'] = obj['surface_odom']
            if obj['depth_surface_odom'] is not None:
                obj['depth_surface_odom']['source'] = 'd435_auxiliary'
        self.tracks.update(stamp_ns(rgb_msg.header.stamp), objects,
                           groups, project=geometry['project'])
        target_ids = [o['instance_id'] for o in objects if o['is_target']]
        candidate_ids = [o['instance_id'] for o in objects if o['target_candidate']]
        wanted_visible = bool(target_ids) if target else bool(detections)
        if target:
            self.target_frames += 1
            self.target_positive_frames += bool(target_ids)
            self.candidate_positive_frames += bool(candidate_ids)
        data = {'stamp_ns': stamp_ns(rgb_msg.header.stamp),
                'view_odom': view,
                'depth_stamp_ns': stamp_ns(dep_msg.header.stamp) if dep_msg is not None else None,
                'aux_depth_status': depth_status, 'lidar': self.lidar_status,
                'frame_id': rgb_msg.header.frame_id, 'device': self.detector.device,
                'width': rgb_msg.width, 'height': rgb_msg.height,
                'input_age_ms': input_age * 1000, 'output_age_ms': output_age * 1000,
                'timing': timing, 'objects': objects,
                'target': target, 'target_instance_ids': target_ids,
                'candidate_instance_ids': candidate_ids,
                'world_transform': {'frame_id': self.world_frame, 'status': self.world_status,
                                    'error': transform_error},
                'geometry': 'target surface_odom uses LiDAR only; D435 is auxiliary; not a flight goal'}
        text = json.dumps(data, ensure_ascii=False, allow_nan=False)
        self.objects_pub.publish(String(data=text))
        with open(self.output / 'detections.jsonl', 'a') as f:
            f.write(text+'\n')
        visible_tracks = tuple(sorted(o['track_id'] for o in objects
                                      if o['target_candidate'] and o['track_id'] is not None))
        if self.evidence.due(data['stamp_ns'], visible_tracks):
            self.evidence.save(image_array(rgb_msg), image_array(dep_msg) if dep_msg is not None else None,
                               detections, data)
        if not self.raw_saved:
            rgb = image_array(rgb_msg)
            cv2.imwrite(str(self.output / 'rgb.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            if dep_msg is not None:
                cv2.imwrite(str(self.output / 'depth_mm.png'), image_array(dep_msg))
            (self.output / 'camera_info.json').write_text(json.dumps({
                'k': list(info.k), 'd': list(info.d),
                'frame_id': info.header.frame_id, 'rgb_stamp_ns': data['stamp_ns'],
                'depth_stamp_ns': data['depth_stamp_ns']} , indent=2))
            self.raw_saved = True
        if self.image_pub.get_subscription_count() or self.compressed_pub.get_subscription_count() or not self.preview_saved or \
           (wanted_visible and not self.positive_preview_saved):
            canvas = image_array(rgb_msg).copy()
            for i, det in enumerate(detections):
                obj = objects[i]
                if target and not obj['is_target']:
                    continue
                if scope_config.get('enabled') and obj['field_scope']['status'] == 'outside':
                    continue  # keep full detections in logs, not as a navigation/display target
                color = np.array([(47 + i * 71) % 255, (210 + i * 43) % 255, (100 + i * 61) % 255], np.uint8)
                state = ''
                if target:
                    confirmed = obj.get('position_usable', False)
                    state = 'located' if confirmed else 'seen / awaiting range'
                    color = np.array(([40, 255, 110] if confirmed else [255, 190, 55])
                                     if obj['target_candidate'] else [170, 170, 170], np.uint8)
                if not target or obj['target_candidate']:
                    canvas[det['mask']] = (.82 * canvas[det['mask']] + .18 * color).astype(np.uint8)
                x1, y1, x2, y2 = [round(v) for v in det['bbox_xyxy']]
                cv2.rectangle(canvas, (x1, y1), (x2, y2), color.tolist(), 2)
                category = self.config['classes'][det['class_id']]['name']
                detail = state if obj['target_candidate'] else (
                    obj['appearance']['label'] if obj['appearance'] else '')
                if scope_config.get('enabled') and obj['field_scope']['status'] != 'inside':
                    detail = 'field scope uncertain'
                label = f'{category} {detail} {det["score"]:.2f}'
                (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .45, 1)
                tx = max(0, min(x1, canvas.shape[1] - tw - 8))
                ty = max(th + 7, y1 - 4)
                cv2.rectangle(canvas, (tx, ty - th - 5), (tx + tw + 7, ty + baseline), (20, 24, 28), -1)
                cv2.putText(canvas, label, (tx + 3, ty - 2),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, color.tolist(), 1, cv2.LINE_AA)
            if self.image_pub.get_subscription_count():
                self.image_pub.publish(self.ros_image(canvas, rgb_msg.header, 'rgb8'))
            if self.compressed_pub.get_subscription_count():
                encoded, jpeg = cv2.imencode('.jpg', cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR),
                                             [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not encoded:
                    raise RuntimeError('Unable to encode annotated RGB')
                compressed = CompressedImage()
                compressed.header = copy.deepcopy(rgb_msg.header)
                compressed.format = 'rgb8; jpeg compressed bgr8'
                compressed.data = ByteArray('B', jpeg.tobytes())
                self.compressed_pub.publish(compressed)
            if not self.preview_saved or (wanted_visible and not self.positive_preview_saved):
                cv2.imwrite(str(self.output / 'preview.png'), cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))
                self.preview_saved = True
                self.positive_preview_saved = wanted_visible
        if self.mask_pub.get_subscription_count():
            labels = np.zeros((rgb_msg.height, rgb_msg.width), np.uint16)
            for i in reversed(range(len(detections))):
                labels[detections[i]['mask']] = i + 1
            self.mask_pub.publish(self.ros_image(labels, rgb_msg.header, '16UC1'))

    def publish_tracks(self):
        now = self.get_clock().now()
        snapshot = self.tracks.snapshot(now.nanoseconds, self.world_frame)
        text = json.dumps(snapshot, ensure_ascii=False, allow_nan=False)
        self.tracks_pub.publish(String(data=text))
        with (self.output / 'targets.jsonl').open('a') as handle:
            handle.write(text + '\n')
        clear = Marker(action=Marker.DELETEALL)
        markers = [clear]
        for record in snapshot['tracks']:
            if record['state'] != 'confirmed' or record['point_m'] is None:
                continue
            marker = Marker()
            marker.header.frame_id = self.world_frame
            marker.header.stamp = now.to_msg()
            marker.ns, marker.id = 'target_surfaces', record['track_id'] * 2
            marker.type, marker.action = Marker.SPHERE, Marker.ADD
            marker.pose.orientation.w = 1.
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = record['point_m']
            marker.scale.x = marker.scale.y = marker.scale.z = .10
            marker.color.r = .15 if record['fresh'] else .55
            marker.color.g = .95 if record['fresh'] else .55
            marker.color.b, marker.color.a = .45 if record['fresh'] else .55, 1.
            marker.lifetime.sec = 1
            markers.append(marker)
            label = copy.deepcopy(marker)
            label.id += 1
            label.type = Marker.TEXT_VIEW_FACING
            label.pose.position.z += .15
            label.scale.z = .12
            label.text = f'{record["category"]} #{record["track_id"]}' + ('' if record['fresh'] else ' (stale range)')
            markers.append(label)
        self.markers_pub.publish(MarkerArray(markers=markers))

    def publish_status(self):
        now = time.monotonic()
        self.peak_rss = max(self.peak_rss, psutil.Process().memory_info().rss)
        recent = list(self.receipts)
        hz = (len(recent) - 1) / (recent[-1][0] - recent[0][0]) if len(recent) > 1 else 0.
        status = self.status
        if recent and now - recent[-1][0] > self.config['max_input_age_s']:
            status = 'camera_stale'
        scan_ns = self.lidar.last_ns
        scan_age = (self.get_clock().now().nanoseconds-scan_ns)*1e-9 if scan_ns is not None else None
        lidar_status = dict(self.lidar_status, input_age_s=scan_age,
                            input_fresh=scan_age is not None and 0 <= scan_age <= self.config['lidar']['history_s'])
        self.summary = {'status': status, 'device': self.detector.device,
                        'world_transform_status': self.world_status,
                        'field_scope_enabled': bool(self.config.get('field_scope',{}).get('enabled')),
                        'lidar': lidar_status,
                        'target': self.target_request, 'target_frames': self.target_frames,
                        'target_positive_frames': self.target_positive_frames,
                        'candidate_positive_frames': self.candidate_positive_frames,
                        'tracking': self.tracks.snapshot(self.get_clock().now().nanoseconds, self.world_frame),
                        'evidence_samples': self.evidence.count,
                        'evidence_limit_reached': self.evidence.count >= self.config['evidence']['max_samples'],
                        'inferences': self.count, 'elapsed_s': now - self.started,
                        'camera_hz': hz, 'observed_classes': sorted(self.observed_classes),
                        'rss_mib': psutil.Process().memory_info().rss / 2**20,
                        'peak_sampled_rss_mib': self.peak_rss / 2**20,
                        'available_memory_mib': psutil.virtual_memory().available / 2**20,
                        'latency_window_samples': len(self.durations),
                        'processing_ms_p50': float(np.median(self.durations)) if self.durations else None,
                        'processing_ms_p95': float(np.percentile(self.durations, 95)) if self.durations else None,
                        'output_age_ms_p95': float(np.percentile(self.ages, 95)) if self.ages else None,
                        'fatal': repr(self.fatal) if self.fatal else None}
        self.status_pub.publish(String(data=json.dumps(self.summary)))
        self.get_logger().info(f'{status}: camera {hz:.1f} Hz, samples {self.count}, '
                               f'RSS {self.summary["rss_mib"]:.0f} MiB, world {self.world_status}')

    def close(self):
        self.stop.set()
        self.wake.set()
        self.worker.join(timeout=10.)
        if self.worker.is_alive():
            raise RuntimeError('Inference worker did not finish')
        self.publish_result()
        self.publish_status()
        self.summary['runtime_imports_torch'] = 'torch' in __import__('sys').modules
        (self.output / 'summary.json').write_text(json.dumps(self.summary, indent=2)+'\n')
