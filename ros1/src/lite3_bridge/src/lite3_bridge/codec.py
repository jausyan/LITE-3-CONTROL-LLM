"""Pure helpers: occupancy grid -> compact JSON, quaternion, point thinning."""
import base64
import gzip
import math


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def encode_grid(width, height, resolution, ox, oy, oyaw, data, stamp):
    """data: iterable of int8 (-1 unknown, 0 free, 100 occupied), row-major from the origin.
    Sent as one byte per cell: 0 free .. 100 occupied, 255 unknown; gzip + base64."""
    try:
        import numpy as np
        arr = np.asarray(data, dtype=np.int16)
        raw = np.where(arr < 0, 255, np.minimum(arr, 100)).astype(np.uint8).tobytes()
    except ImportError:
        raw = bytes((255 if v < 0 else min(int(v), 100)) for v in data)
    if len(raw) != width * height:
        raise ValueError('grid size mismatch: %d != %dx%d' % (len(raw), width, height))
    return {
        'stamp': stamp,
        'width': width,
        'height': height,
        'resolution': resolution,
        'origin': {'x': ox, 'y': oy, 'yaw': oyaw},
        'encoding': 'u8-gzip-base64',
        'data': base64.b64encode(gzip.compress(raw, 3)).decode('ascii'),
    }


def decode_grid(payload):
    return gzip.decompress(base64.b64decode(payload['data']))


def thin(points, max_n):
    """keep at most max_n points, evenly spread"""
    if max_n <= 0 or len(points) <= max_n:
        return list(points)
    step = len(points) / float(max_n)
    return [points[int(i * step)] for i in range(max_n)]
