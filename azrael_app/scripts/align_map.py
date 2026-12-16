#!/usr/bin/env python3
# Copyright 2026 CARI-JRL
# SPDX-License-Identifier: Apache-2.0
"""Bring a map saved by slam_toolbox into the frame of a reference map.

The new map is moved rigidly, p_ref = R(yaw) p_new + (x, y), and resampled (nearest
cell) so that the origin yaw stays 0: AMCL ignores the yaw of the map origin.

The transform is either given (the static TF map -> slam_map that makes the maps
overlap in RViz) or estimated by matching the occupied cells of the two maps:

  align_map.py new.yaml --tf X Y YAW                 # YAW in rad
  align_map.py new.yaml --ref old.yaml               # estimated on the whole overlap
  align_map.py new.yaml --ref old.yaml --region 0 16 0 6   # only walls inside this box
                                                             # of the reference (x0 x1 y0 y1)

Use --region when part of the new map is distorted (SLAM drift through a door): the
estimate then follows the part you trust. Writes <new>_aligned.pgm/.yaml (or -o).
"""
import argparse
import os
import re

import numpy as np

OCCUPIED = 50       # pgm value below which a cell is occupied (map_saver: 0 occupied, 254 free)
UNKNOWN = 205


def read_pgm(path):
    """Read an 8-bit binary PGM into a uint8 array (rows from the top)."""
    data = open(path, 'rb').read()
    tok, pos = [], 0
    pattern = re.compile(rb'\s*(#[^\n]*\n\s*)*([^\s#]+)')
    while len(tok) < 4:
        m = pattern.match(data, pos)
        tok.append(m.group(2))
        pos = m.end()
    if tok[0] != b'P5' or int(tok[3]) > 255:
        raise SystemExit(f'{path}: an 8-bit binary PGM (P5) is needed')
    w, h = int(tok[1]), int(tok[2])
    pos += 1
    return np.frombuffer(data[pos:pos + w * h], np.uint8).reshape(h, w)


def read_map(yaml_path):
    """Read a map_server yaml and its image."""
    meta = {}
    for line in open(yaml_path):
        line = line.split('#')[0].strip()
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    meta['origin'] = [float(v) for v in meta['origin'].strip('[]').split(',')]
    meta['resolution'] = float(meta['resolution'])
    img = meta['image']
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img)
    return read_pgm(img), meta


def occupied_points(img, meta):
    """Centres of the occupied cells, in the map frame (origin yaw included)."""
    h = img.shape[0]
    r = meta['resolution']
    ox, oy, oyaw = meta['origin']
    i, j = np.nonzero(img < OCCUPIED)
    p = np.c_[(j + 0.5) * r, (h - 1 - i + 0.5) * r]
    return transform(p, (ox, oy, oyaw))


def transform(p, x):
    """Apply p -> R(x[2]) p + x[:2] to the rows of p."""
    c, s = np.cos(x[2]), np.sin(x[2])
    return p @ np.array([[c, s], [-s, c]]) + np.asarray(x[:2])


def estimate(new_pts, ref_img, ref_meta, region=None):
    """Rigid transform new -> ref minimising the capped distance to the reference walls."""
    from scipy.ndimage import distance_transform_edt
    from scipy.optimize import minimize

    r = ref_meta['resolution']
    ox, oy, oyaw = ref_meta['origin']
    if abs(oyaw) > 1e-6:
        raise SystemExit('reference map with a rotated origin: not supported')
    H, W = ref_img.shape
    dist = distance_transform_edt(ref_img >= OCCUPIED) * r
    ref_pts = occupied_points(ref_img, ref_meta)
    if region is not None:
        x0, x1, y0, y1 = region
        inside = ((ref_pts[:, 0] >= x0) & (ref_pts[:, 0] <= x1)
                  & (ref_pts[:, 1] >= y0) & (ref_pts[:, 1] <= y1))
        ref_pts = ref_pts[inside]
        if len(ref_pts) < 20:
            raise SystemExit('--region contains no walls of the reference map')

    def cost(x, cap, pts):
        q = transform(pts, x)
        j = np.floor((q[:, 0] - ox) / r).astype(int)
        i = H - 1 - np.floor((q[:, 1] - oy) / r).astype(int)
        d = np.full(len(q), cap)
        ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
        if region is not None:
            ok &= (q[:, 0] >= x0) & (q[:, 0] <= x1) & (q[:, 1] >= y0) & (q[:, 1] <= y1)
        d[ok] = np.minimum(dist[i[ok], j[ok]], cap)
        return d.mean()

    rng = np.random.default_rng(0)
    coarse = new_pts[rng.choice(len(new_pts), min(len(new_pts), 1500), replace=False)]
    c_new, c_ref = new_pts.mean(0), ref_pts.mean(0)
    best = (np.inf, None)
    for yaw in np.deg2rad(np.arange(-180.0, 180.0, 2.0)):
        c, s = np.cos(yaw), np.sin(yaw)
        base = c_ref - np.array([[c, -s], [s, c]]) @ c_new
        for dx in np.arange(-6.0, 6.01, 0.5):
            for dy in np.arange(-6.0, 6.01, 0.5):
                x = np.r_[base + (dx, dy), yaw]
                v = cost(x, 1.0, coarse)
                if v < best[0]:
                    best = (v, x)
    x = best[1]
    for cap in (0.5, 0.25, 0.12):
        x = minimize(lambda z: cost(z, cap, new_pts), x, method='Nelder-Mead',
                     options={'xatol': 1e-4, 'fatol': 1e-7, 'maxiter': 4000}).x
    q = transform(new_pts, x)
    j = np.floor((q[:, 0] - ox) / r).astype(int)
    i = H - 1 - np.floor((q[:, 1] - oy) / r).astype(int)
    ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
    if region is not None:
        ok &= (q[:, 0] >= x0) & (q[:, 0] <= x1) & (q[:, 1] >= y0) & (q[:, 1] <= y1)
    d = dist[i[ok], j[ok]]
    print(f'walls of the new map compared: {ok.sum()}, within 10 cm of the reference: '
          f'{np.mean(d < 0.10):.0%}, within 25 cm: {np.mean(d < 0.25):.0%}')
    return x


def resample(img, meta, x):
    """Resample on a grid aligned with the reference frame (nearest cell)."""
    h, w = img.shape
    res = meta['resolution']
    ox, oy, oyaw = meta['origin']
    yaw = x[2] + oyaw
    c, s = np.cos(yaw), np.sin(yaw)
    tx, ty = transform(np.array([[ox, oy]]), x)[0]       # old grid origin in the reference frame
    gx = np.array([0, w, 0, w]) * res
    gy = np.array([0, 0, h, h]) * res
    mx, my = tx + c * gx - s * gy, ty + s * gx + c * gy
    x0, y0 = mx.min(), my.min()
    W, H = int(np.ceil((mx.max() - x0) / res)), int(np.ceil((my.max() - y0) / res))
    jj, ii = np.meshgrid(np.arange(W), np.arange(H))
    px = x0 + (jj + 0.5) * res - tx
    py = y0 + (H - 1 - ii + 0.5) * res - ty
    j_old = np.floor((c * px + s * py) / res).astype(int)
    i_old = h - 1 - np.floor((-s * px + c * py) / res).astype(int)
    ok = (j_old >= 0) & (j_old < w) & (i_old >= 0) & (i_old < h)
    out = np.full((H, W), UNKNOWN, np.uint8)
    out[ok] = img[i_old[ok], j_old[ok]]
    return out, (x0, y0)


def main():
    """Command line entry point."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', help='yaml of the map to move (e.g. saved from /slam_map)')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--tf', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                   help='transform new -> reference [m, m, rad]')
    g.add_argument('--ref', help='yaml of the reference map: estimate the transform')
    ap.add_argument('--region', nargs=4, type=float, metavar=('X0', 'X1', 'Y0', 'Y1'),
                    help='with --ref: use only the walls inside this box of the reference frame')
    ap.add_argument('-o', '--out', help='output name without extension (default <map>_aligned)')
    a = ap.parse_args()

    img, meta = read_map(a.map)
    if a.tf:
        x = np.array(a.tf)
    else:
        ref_img, ref_meta = read_map(a.ref)
        if abs(ref_meta['resolution'] - meta['resolution']) > 1e-9:
            raise SystemExit('the two maps have different resolutions')
        x = estimate(occupied_points(img, meta), ref_img, ref_meta, a.region)
    print(f'transform new -> reference: x {x[0]:.3f} y {x[1]:.3f} yaw {x[2]:.4f} rad '
          f'({np.rad2deg(x[2]):.2f} deg)')
    out, (x0, y0) = resample(img, meta, x)
    base = a.out or os.path.splitext(a.map)[0] + '_aligned'
    with open(base + '.pgm', 'wb') as f:
        f.write(b'P5\n# CREATOR: align_map.py\n%d %d\n255\n' % (out.shape[1], out.shape[0]))
        f.write(out.tobytes())
    with open(base + '.yaml', 'w') as f:
        f.write(f"image: {os.path.basename(base)}.pgm\nmode: {meta.get('mode', 'trinary')}\n"
                f"resolution: {meta['resolution']}\norigin: [{x0:.4f}, {y0:.4f}, 0]\n"
                f"negate: {meta.get('negate', 0)}\noccupied_thresh: {meta.get('occupied_thresh', 0.65)}\n"
                f"free_thresh: {meta.get('free_thresh', 0.25)}\n")
    print(f'written {base}.pgm ({out.shape[1]}x{out.shape[0]}) and {base}.yaml')


if __name__ == '__main__':
    main()
