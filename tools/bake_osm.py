#!/usr/bin/env python3
"""Bake OpenStreetMap buildings, roads, runways, taxiways and aprons around each high-detail site.

Writes assets/sites/<patch>_osm.txt for every zoom-16/15 patch listed in assets/sites/sites.json.
The engine drapes the features on the terrain at load time (src/game/Surface.cpp).

Data (c) OpenStreetMap contributors, ODbL 1.0 - https://www.openstreetmap.org/copyright
Fetched with the OSM editing API's map call in small boxes (cached in build/osm_cache);
keep the number of runs low, or point OSM_API at an Overpass-compatible mirror.

Line format (lat/lon in degrees):
  B <height m> <min_height m> <n> lat lon ...      building footprint (closed, first point not repeated)
  R <width m> <kind> <n> lat lon ...               line feature, kind 0 minor road, 1 major road, 2 runway, 3 taxiway
  A <kind> <n> lat lon ...                         area, kind 0 concrete (apron, pad), 1 asphalt (parking)
"""
import json, math, os, sys, time, urllib.request
import xml.etree.ElementTree as ET

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SITES = os.path.join(ROOT, 'assets', 'sites')
CACHE = os.path.join(ROOT, 'build', 'osm_cache')
API = os.environ.get('OSM_API', 'https://api.openstreetmap.org/api/0.6/map')
UA = 'OrbitalOps-asset-baker/1.0'

ROAD_W = {'motorway': (14, 1), 'trunk': (12, 1), 'primary': (10, 1), 'secondary': (9, 1), 'tertiary': (7.5, 1),
          'motorway_link': (6, 1), 'trunk_link': (6, 1), 'primary_link': (6, 1), 'secondary_link': (6, 0),
          'unclassified': (6, 0), 'residential': (6, 0), 'service': (4.5, 0), 'road': (5, 0)}


def fetch(w, s, e, n, depth=0):
    os.makedirs(CACHE, exist_ok=True)
    key = os.path.join(CACHE, f'{w:.5f}_{s:.5f}_{e:.5f}_{n:.5f}.xml')
    if os.path.exists(key):
        return [key]
    url = f'{API}?bbox={w:.6f},{s:.6f},{e:.6f},{n:.6f}'
    for attempt in range(4):
        try:
            req = urllib.request.Request(url, headers={'User-Agent': UA})
            with urllib.request.urlopen(req, timeout=120) as r:
                data = r.read()
            with open(key, 'wb') as f:
                f.write(data)
            time.sleep(1.0)
            return [key]
        except urllib.error.HTTPError as ex:
            if ex.code == 400 and depth < 4:   # too many nodes: split
                mx, my = (w + e) / 2, (s + n) / 2
                out = []
                for a in ((w, s, mx, my), (mx, s, e, my), (w, my, mx, n), (mx, my, e, n)):
                    out += fetch(*a, depth=depth + 1)
                return out
            print('  http', ex.code, url)
            time.sleep(3 * (attempt + 1))
        except Exception as ex:
            print('  retry', ex)
            time.sleep(3 * (attempt + 1))
    return []


def num(v, default=None):
    try:
        return float(str(v).split()[0].replace('m', '').replace(',', '.'))
    except Exception:
        return default


def bake(patch):
    w, e, s, n = patch['lonW'], patch['lonE'], patch['latS'], patch['latN']
    files = []
    step = 0.022
    nx, ny = math.ceil((e - w) / step), math.ceil((n - s) / step)
    for i in range(nx):
        for j in range(ny):
            files += fetch(w + i * (e - w) / nx, s + j * (n - s) / ny, w + (i + 1) * (e - w) / nx, s + (j + 1) * (n - s) / ny)
    nodes, ways, rels = {}, {}, []
    for f in files:
        root = ET.parse(f).getroot()
        for el in root:
            if el.tag == 'node':
                nodes[el.get('id')] = (float(el.get('lat')), float(el.get('lon')))
            elif el.tag == 'way':
                ways[el.get('id')] = ([nd.get('ref') for nd in el.findall('nd')], {t.get('k'): t.get('v') for t in el.findall('tag')})
            elif el.tag == 'relation':
                rels.append(([(m.get('type'), m.get('ref'), m.get('role')) for m in el.findall('member')], {t.get('k'): t.get('v') for t in el.findall('tag')}))
    out = []

    def pts(refs):
        p = [nodes[r] for r in refs if r in nodes]
        return p if len(p) == len(refs) else None

    def fmt(p):
        return ' '.join(f'{la:.7f} {lo:.7f}' for la, lo in p)

    def building_height(tags, p):
        h = num(tags.get('height'))
        if h is None and tags.get('building:levels'):
            lv = num(tags.get('building:levels'))
            h = lv * 3.4 + 1.0 if lv else None
        if h is None:
            # rough guess from footprint size (industrial halls are big and tall)
            lat0 = p[0][0]
            xs = [lo * 111320 * math.cos(math.radians(lat0)) for la, lo in p]
            ys = [la * 110540 for la, lo in p]
            area = abs(sum(xs[i] * ys[i - 1] - xs[i - 1] * ys[i] for i in range(len(p)))) / 2
            h = 4.5 if area < 150 else (7.0 if area < 1500 else (11.0 if area < 6000 else 16.0))
        mh = num(tags.get('min_height'), 0.0)
        return max(2.5, min(h, 200.0)), mh

    nb = nr = na = 0
    used = set()
    for wid, (refs, tags) in ways.items():
        if len(refs) < 2:
            continue
        p = pts(refs)
        if not p:
            continue
        closed = refs[0] == refs[-1] and len(refs) >= 4
        if 'building' in tags and closed and tags.get('building') != 'no':
            h, mh = building_height(tags, p)
            out.append(f'B {h:.1f} {mh:.1f} {len(p) - 1} {fmt(p[:-1])}')
            nb += 1
        elif tags.get('aeroway') in ('runway', 'taxiway') and not closed:
            kind = 2 if tags['aeroway'] == 'runway' else 3
            wd = num(tags.get('width'), 91.0 if kind == 2 else 23.0)
            out.append(f'R {wd:.1f} {kind} {len(p)} {fmt(p)}')
            nr += 1
        elif tags.get('highway') in ROAD_W and not closed and tags.get('area') != 'yes':
            wd, kind = ROAD_W[tags['highway']]
            wd = num(tags.get('width'), wd)
            out.append(f'R {wd:.1f} {kind} {len(p)} {fmt(p)}')
            nr += 1
        elif closed and (tags.get('aeroway') in ('apron', 'helipad', 'runway', 'taxiway') or tags.get('landuse') == 'concrete'
                         or tags.get('surface') == 'concrete' and (tags.get('area') == 'yes' or 'man_made' in tags)):
            out.append(f'A 0 {len(p) - 1} {fmt(p[:-1])}')
            na += 1
        elif closed and tags.get('amenity') == 'parking' and tags.get('parking', 'surface') == 'surface':
            out.append(f'A 1 {len(p) - 1} {fmt(p[:-1])}')
            na += 1
    # multipolygon buildings (outer rings that are single closed ways)
    for members, tags in rels:
        if tags.get('type') == 'multipolygon' and 'building' in tags:
            for typ, ref, role in members:
                if typ == 'way' and role == 'outer' and ref in ways:
                    refs = ways[ref][0]
                    p = pts(refs)
                    if p and refs[0] == refs[-1] and len(refs) >= 4:
                        h, mh = building_height({**tags, **ways[ref][1]}, p)
                        out.append(f'B {h:.1f} {mh:.1f} {len(p) - 1} {fmt(p[:-1])}')
                        nb += 1
    path = os.path.join(SITES, patch['id'] + '_osm.txt')
    with open(path, 'w') as f:
        f.write('# Data (c) OpenStreetMap contributors, ODbL 1.0. Baked by tools/bake_osm.py\n')
        f.write('\n'.join(out) + '\n')
    print(f"{patch['id']}: {nb} buildings, {nr} roads/runways, {na} areas, {os.path.getsize(path) // 1024} KB")


# extra areas between the site patches (draped on whatever terrain level covers them)
EXTRA = [
    {'id': 'ksc_vab', 'latS': 28.565, 'latN': 28.612, 'lonW': -80.668, 'lonE': -80.6396},   # VAB, LCC, OPF, turn basin
    {'id': 'ccsfs_industrial', 'latS': 28.40, 'latN': 28.44, 'lonW': -80.61, 'lonE': -80.565},  # Hangar AE area, skid strip
]


def main():
    patches = json.load(open(os.path.join(SITES, 'sites.json')))['patches']
    if len(sys.argv) > 1 and sys.argv[1] == '--extra':
        for p in EXTRA:
            bake(p)
        with open(os.path.join(SITES, 'osm_extra.txt'), 'w') as f:
            for p in EXTRA:
                f.write(f"{p['id']} {p['latS']} {p['latN']} {p['lonW']} {p['lonE']}\n")
        return
    want = sys.argv[1:]
    for p in patches:
        if p['zoom'] >= 15 and (not want or any(p['id'].startswith(x) for x in want)):
            bake(p)


if __name__ == '__main__':
    main()
