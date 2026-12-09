"""Clean a 2D occupancy .pgm made from a 3D map: drop isolated speckles, fill tiny holes. numpy only."""
import re
import sys
from collections import deque

import numpy as np

OCC, FREE, UNK = 0, 254, 205


def read_pgm(path):
    raw = open(path, 'rb').read()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', raw)
    if not m:
        raise ValueError('not a P5 pgm: ' + path)
    w, h = int(m.group(1)), int(m.group(2))
    img = np.frombuffer(raw[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w).copy()
    return img, raw[:m.end()]


def write_pgm(path, img):
    h, w = img.shape
    with open(path, 'wb') as f:
        f.write(b'P5\n# cleaned by lite3_bridge.gridclean\n%d %d\n255\n' % (w, h))
        f.write(img.astype(np.uint8).tobytes())


def components(mask, conn8=True):
    """list of (pixel list, touches_border) for each connected region of mask."""
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    nb = [(-1, 0), (1, 0), (0, -1), (0, 1)] + ([(-1, -1), (-1, 1), (1, -1), (1, 1)] if conn8 else [])
    out = []
    for y, x in zip(*np.nonzero(mask)):
        if seen[y, x]:
            continue
        seen[y, x] = True
        q, px, border = deque([(y, x)]), [], False
        while q:
            cy, cx = q.popleft()
            px.append((cy, cx))
            if cy in (0, h - 1) or cx in (0, w - 1):
                border = True
            for dy, dx in nb:
                ny, nx = cy + dy, cx + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    q.append((ny, nx))
        out.append((px, border))
    return out


def clean(img, min_wall=12, max_hole=40, radius=2):
    """min_wall: occupied blobs smaller than this many cells are noise. max_hole: unknown holes inside free space."""
    img = img.copy()
    stats = {'removed_blobs': 0, 'removed_cells': 0, 'filled_cells': 0}
    h, w = img.shape
    free_near = (img == FREE)

    def pad_any(m, r):
        p = np.pad(m, r)
        out = np.zeros_like(m)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                out |= p[r + dy:r + dy + h, r + dx:r + dx + w]
        return out

    for px, _ in components(img < 100):
        if len(px) < min_wall:
            ys, xs = zip(*px)
            for y, x in px:
                near = free_near[max(0, y - radius):y + radius + 1, max(0, x - radius):x + radius + 1]
                img[y, x] = FREE if near.any() else UNK
            stats['removed_blobs'] += 1
            stats['removed_cells'] += len(px)
    for px, border in components(img == UNK, conn8=False):
        if len(px) <= max_hole and not border:
            ring = []
            for y, x in px:
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < h and 0 <= nx < w and img[ny, nx] != UNK:
                        ring.append(img[ny, nx])
            if ring and np.mean(np.array(ring) == FREE) > 0.8:
                for y, x in px:
                    img[y, x] = FREE
                stats['filled_cells'] += len(px)
    return img, stats


def clean_file(pgm, backup=True, **kw):
    img, _ = read_pgm(pgm)
    if backup:
        import os, shutil
        raw = pgm[:-4] + '.raw.pgm'
        if not os.path.exists(raw):                       # keep the first, untouched version
            shutil.copy(pgm, raw)
    out, stats = clean(img, **kw)
    write_pgm(pgm, out)
    stats['occupied_before'] = int((img < 100).sum())
    stats['occupied_after'] = int((out < 100).sum())
    return stats


if __name__ == '__main__':
    print(clean_file(sys.argv[1]))
