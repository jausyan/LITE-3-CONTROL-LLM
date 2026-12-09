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


def encode_cloud(xyz, stamp, voxel=0.1, max_points=60000):
    """xyz: Nx3 float array (map frame, metres) -> voxel-thinned int16 centimetres, gzip + base64."""
    import numpy as np
    pts = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts):
        key = np.floor(pts / voxel).astype(np.int64)
        _, idx = np.unique(key, axis=0, return_index=True)
        pts = pts[np.sort(idx)]
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(np.int64)]
    q = np.clip(np.round(pts * 100.0), -32767, 32767).astype('<i2')
    return {'count': int(len(q)), 'unit': 0.01, 'stamp': stamp,
            'data': base64.b64encode(gzip.compress(q.tobytes(), 3)).decode('ascii')}


def decode_cloud(p):
    import numpy as np
    raw = gzip.decompress(base64.b64decode(p['data']))
    return np.frombuffer(raw, dtype='<i2').reshape(-1, 3).astype(np.float64) * p['unit']
