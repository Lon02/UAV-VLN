"""ROS image views with explicit row stride, byte order and depth units."""
import numpy as np


def image_array(message):
    """Read pixels without treating row padding as image data."""
    formats = {'rgb8': ('u1', 3), 'bgr8': ('u1', 3),
               '16UC1': ('u2', 1), '32FC1': ('f4', 1)}
    if message.encoding not in formats:
        raise ValueError(f'Unsupported image encoding: {message.encoding}')
    kind, channels = formats[message.encoding]
    dtype = np.dtype(('>' if message.is_bigendian else '<')+kind)
    pixel_step = dtype.itemsize*channels
    if (message.width <= 0 or message.height <= 0 or message.step < message.width*pixel_step
            or len(message.data) < message.step*message.height):
        raise ValueError('Image dimensions, row stride and payload length disagree')
    shape = (message.height, message.width)
    strides = (message.step, pixel_step)
    if channels > 1:
        shape += (channels,)
        strides += (dtype.itemsize,)
    return np.ndarray(shape, dtype, message.data, strides=strides)
