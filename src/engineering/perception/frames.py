"""Measurement-time TF projection, independent of detection and goal selection."""
import numpy as np
from rclpy.time import Time
from rclpy.duration import Duration


def image_transform(buffer, header, target_frame, timeout_s=0.):
    """Never substitute the latest transform for the image's measurement time."""
    if header.stamp.sec == 0 and header.stamp.nanosec == 0:
        raise ValueError('Image measurement stamp must be nonzero')
    return buffer.lookup_transform(target_frame, header.frame_id, Time.from_msg(header.stamp),
                                   timeout=Duration(seconds=timeout_s))


def transform_point(point, transform):
    r, t = rigid_transform(transform)
    return (r @ np.asarray(point) + t).tolist()


def camera_view(transform, world_frame):
    """The actual processed image's optical pose, not predicted view coverage."""
    if transform is None:
        return None
    rotation, translation = rigid_transform(transform)
    return dict(frame_id=world_frame, position_m=translation.tolist(), rotation=rotation.tolist())


def rigid_transform(transform):
    """Return parent-from-child rotation/translation for points or whole scans."""
    q = transform.transform.rotation
    x, y, z, w = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm([x, y, z, w])
    if not np.isfinite(norm) or norm < 1e-10:
        raise ValueError('Invalid TF quaternion')
    x, y, z, w = np.array([x, y, z, w]) / norm
    r = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    t = transform.transform.translation
    translation = np.array([t.x, t.y, t.z], dtype=float)
    if not np.isfinite(translation).all():
        raise ValueError('Invalid TF translation')
    return r, translation
