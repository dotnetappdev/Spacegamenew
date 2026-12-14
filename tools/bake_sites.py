#!/usr/bin/env python3
"""Bake photoreal imagery + terrain patches for every launch / landing site.

Downloads Web-Mercator tiles, stitches them into one texture per patch and writes a
matching 16-bit height grid. The engine drapes each patch over the globe as a nested
level-of-detail chain (550 km -> 70 km -> 25 km -> 6 km around each site).

Sources (see assets/sites/CREDITS.md):
  * USGS The National Map orthoimagery (public domain) - US sites, zoom 14-16
  * Sentinel-2 cloudless 2016 by EOX (CC BY 4.0) - regional context + overseas sites
  * AWS Terrain Tiles (Terrarium encoding) - elevation

Usage:  python3 tools/bake_sites.py [patch-id-prefix ...]
"""
import concurrent.futures as cf
import io
import json
import math
import os
import sys
import time
import urllib.request

import numpy as np
from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
OUT = os.path.join(ROOT, 'assets', 'sites')
CACHE = os.environ.get('TILE_CACHE', os.path.join(ROOT, 'build', 'tilecache'))
UA = 'OrbitalOps-asset-baker/1.0'

SOURCES = {
    'usgs': 'https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/{z}/{y}/{x}',
    'eox': 'https://tiles.maps.eox.at/wmts/1.0.0/s2cloudless_3857/default/g/{z}/{y}/{x}.jpg',
    'terrain': 'https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png',
}

# (id, lat, lon, zoom, tiles across, imagery source)
def region(prefix, lat, lon, near_src='usgs'):
    return [
        (f'{prefix}_z9', lat, lon, 9, 8, 'eox'),
        (f'{prefix}_z12', lat, lon, 12, 8, 'eox'),
        (f'{prefix}_z14', lat, lon, 14, 12 if near_src == 'usgs' else 8, near_src),
    ]

PATCHES = (
    region('cape', 28.55, -80.62)
    + [('cape_39a_z16', 28.6082, -80.6041, 16, 12, 'usgs'),
       ('cape_slc40_z16', 28.5618, -80.5772, 16, 12, 'usgs'),
       ('cape_lz_z16', 28.4867, -80.5439, 16, 12, 'usgs'),
       ('cape_slf_z16', 28.6150, -80.6945, 16, 12, 'usgs')]
    + region('vsfb', 34.632, -120.612)
    + [('vsfb_pads_z16', 34.6325, -120.6130, 16, 12, 'usgs')]
    + region('edw', 34.9055, -117.8837)
    + [('edw_rwy_z16', 34.9055, -117.8837, 16, 12, 'usgs')]
    + region('wssh', 32.9431, -106.4197)
    + [('wssh_rwy_z15', 32.9431, -106.4197, 15, 12, 'usgs')]
    + region('tal_zza', 41.6662, -1.0415, 'eox')
    + region('tal_mrn', 37.1749, -5.6159, 'eox')
    + region('tal_ist', 43.5227, 4.9241, 'eox')
    + region('tal_bgr', 32.1210, -7.8828, 'eox')
)


def lonlat_to_tile(lon, lat, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    la = math.radians(lat)
    y = (1.0 - math.log(math.tan(la) + 1.0 / math.cos(la)) / math.pi) / 2.0 * n
    return x, y


def tile_to_lonlat(x, y, z):
    n = 2 ** z
    lon = x / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / n))))
    return lon, lat


def fetch(src, z, x, y):
    path = os.path.join(CACHE, src, str(z), str(x), f'{y}.img')
    if os.path.exists(path) and os.path.getsize(path) > 0:
        with open(path, 'rb') as f:
            return f.read()
    url = SOURCES[src].format(z=z, x=x, y=y)
    for attempt in range(5):
        try:
            req = urllib.request.Request(url, headers={'User-Agent': UA})
            with urllib.request.urlopen(req, timeout=60) as r:
                data = r.read()
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'wb') as f:
                f.write(data)
            return data
        except Exception as e:  # noqa: BLE001
            if attempt == 4:
                print(f'  ! {url}: {e}')
                return None
            time.sleep(1.5 * (attempt + 1))


def stitch(src, z, x0, y0, nx, ny, pool):
    jobs = {(i, j): pool.submit(fetch, src, z, x0 + i, y0 + j) for j in range(ny) for i in range(nx)}
    img = Image.new('RGB', (256 * nx, 256 * ny), (20, 40, 70))
    for (i, j), fut in jobs.items():
        data = fut.result()
        if not data:
            continue
        try:
            t = Image.open(io.BytesIO(data)).convert('RGB')
            img.paste(t, (256 * i, 256 * j))
        except Exception:  # noqa: BLE001
            pass
    return img


def bake_dem(z, x0, y0, n, pool, grid=193):
    """Height grid (m) over the imagery patch, from Terrarium tiles."""
    zd = min(max(z - 3, 5), 15)
    s = 2 ** (z - zd)
    fx0, fy0 = x0 / s, y0 / s
    fx1, fy1 = (x0 + n) / s, (y0 + n) / s
    tx0, ty0 = int(math.floor(fx0)), int(math.floor(fy0))
    tx1, ty1 = int(math.ceil(fx1)), int(math.ceil(fy1))
    w, h = tx1 - tx0, ty1 - ty0
    mosaic = np.zeros((256 * h, 256 * w), dtype=np.float32)
    jobs = {(i, j): pool.submit(fetch, 'terrain', zd, tx0 + i, ty0 + j) for j in range(h) for i in range(w)}
    for (i, j), fut in jobs.items():
        data = fut.result()
        if not data:
            continue
        a = np.asarray(Image.open(io.BytesIO(data)).convert('RGB'), dtype=np.float32)
        mosaic[256 * j:256 * (j + 1), 256 * i:256 * (i + 1)] = a[..., 0] * 256 + a[..., 1] + a[..., 2] / 256 - 32768
    # sample grid points (in tile units of zd)
    us = np.linspace(fx0, fx1, grid)
    vs = np.linspace(fy0, fy1, grid)
    px = (us - tx0) * 256 - 0.5
    py = (vs - ty0) * 256 - 0.5
    X, Y = np.meshgrid(px, py)
    X = np.clip(X, 0, mosaic.shape[1] - 1.001)
    Y = np.clip(Y, 0, mosaic.shape[0] - 1.001)
    xi, yi = X.astype(int), Y.astype(int)
    fx, fy = X - xi, Y - yi
    v = (mosaic[yi, xi] * (1 - fx) * (1 - fy) + mosaic[yi, xi + 1] * fx * (1 - fy)
         + mosaic[yi + 1, xi] * (1 - fx) * fy + mosaic[yi + 1, xi + 1] * fx * fy)
    return np.clip(v, -50, 6000)


def bake(patch, pool):
    pid, lat, lon, z, n, src = patch
    cx, cy = lonlat_to_tile(lon, lat, z)
    x0, y0 = int(round(cx - n / 2)), int(round(cy - n / 2))
    img_path = os.path.join(OUT, f'{pid}.jpg')
    dem_path = os.path.join(OUT, f'{pid}_dem.png')
    print(f'{pid}: z{z} {n}x{n} tiles from {src}')
    img = stitch(src, z, x0, y0, n, n, pool)
    img.save(img_path, quality=84, optimize=True, progressive=False)
    dem = bake_dem(z, x0, y0, n, pool)
    q = np.clip((dem + 500.0) * 10.0, 0, 65535).astype(np.uint16)
    Image.fromarray(q).save(dem_path)
    lonW, latN = tile_to_lonlat(x0, y0, z)
    lonE, latS = tile_to_lonlat(x0 + n, y0 + n, z)
    return {
        'id': pid, 'zoom': z, 'x0': x0, 'y0': y0, 'tiles': n, 'source': src,
        'image': f'{pid}.jpg', 'dem': f'{pid}_dem.png', 'demScale': 0.1, 'demOffset': -500.0,
        'lonW': lonW, 'lonE': lonE, 'latN': latN, 'latS': latS,
    }


def main():
    os.makedirs(OUT, exist_ok=True)
    only = sys.argv[1:]
    index_path = os.path.join(OUT, 'sites.json')
    index = {}
    if os.path.exists(index_path):
        with open(index_path) as f:
            index = {p['id']: p for p in json.load(f)['patches']}
    with cf.ThreadPoolExecutor(max_workers=12) as pool:
        for p in PATCHES:
            if only and not any(p[0].startswith(o) for o in only):
                continue
            index[p[0]] = bake(p, pool)
    ordered = [index[p[0]] for p in PATCHES if p[0] in index]
    with open(index_path, 'w') as f:
        json.dump({'patches': ordered}, f, indent=1)
    print(f'wrote {len(ordered)} patches -> {index_path}')


if __name__ == '__main__':
    main()
