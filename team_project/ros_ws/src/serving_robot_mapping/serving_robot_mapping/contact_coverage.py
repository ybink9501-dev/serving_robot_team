"""Static, read-only classification of raw-map unknown/free contacts.

A visibility candidate is only a 2-D geometric possibility, never sensor evidence.
No map pixels are changed by analysis or by the separate outline-copy helper.
"""
from collections import deque
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

CLASSIFIER_VERSION = 'contact-coverage-1'
FOOTPRINT_INACCESSIBLE = 'FOOTPRINT_INACCESSIBLE'
VISIBILITY_CANDIDATE = 'VISIBILITY_CANDIDATE'
UNDETERMINED = 'UNDETERMINED'
OUTSIDE_DOMAIN_CONTACT = 'OUTSIDE_DOMAIN_CONTACT'
MAP_EDGE_FREE_CELL = 'MAP_EDGE_FREE_CELL'
_FREE_MAX = 25


def _yaml(path):
    raw = Path(path).read_bytes()
    value = yaml.safe_load(raw)
    if not isinstance(value, dict):
        raise ValueError('Expected YAML mapping')
    return value, raw


def _read_map(path):
    meta, ybytes = _yaml(path)
    if meta.get('mode') != 'raw' or int(meta.get('negate', 0)) != 0:
        raise ValueError('Expected non-negated raw map')
    res, origin = float(meta['resolution']), tuple(map(float, meta['origin']))
    if res <= 0 or len(origin) != 3 or not all(map(math.isfinite, origin)):
        raise ValueError('Invalid map geometry')
    image_path = Path(path).parent / str(meta['image'])
    ibytes = image_path.read_bytes()
    with Image.open(image_path) as image:
        if image.mode != 'L':
            raise ValueError('Expected 8-bit grayscale occupancy image')
        pixels = np.asarray(image, dtype=np.uint8)[::-1, :]
    # Project encoding: 0..25 free, 26..100 occupied, 101..255 unknown.
    grid = np.where(pixels > 100, -1, pixels).astype(np.int16)
    return (grid, res, origin, hashlib.sha256(ibytes).hexdigest(),
            hashlib.sha256(ybytes).hexdigest(), image_path.name)


def _inside(poly, x, y):
    result = False
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cross = (b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0])
        if (abs(cross) < 1e-10 and min(a[0], b[0])-1e-10 <= x <= max(a[0], b[0])+1e-10
                and min(a[1], b[1])-1e-10 <= y <= max(a[1], b[1])+1e-10):
            return True
        if (a[1] > y) != (b[1] > y):
            if x < a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1]):
                result = not result
    return result


def _world(x, y, res, origin):
    ox, oy, yaw = origin
    gx, gy = (x+.5)*res, (y+.5)*res
    return ox+math.cos(yaw)*gx-math.sin(yaw)*gy, oy+math.sin(yaw)*gx+math.cos(yaw)*gy


def _region_mask(shape, domain, res, origin):
    h, w = shape
    poly = domain['interior_polygon']
    return np.asarray([[_inside(poly, *_world(x, y, res, origin)) for x in range(w)]
                       for y in range(h)], dtype=bool)


def _components(mask):
    h, w = mask.shape
    labels = np.full((h, w), -1, dtype=np.int32)
    groups = []
    for y in range(h):
        for x in range(w):
            if not mask[y, x] or labels[y, x] >= 0:
                continue
            label, q, cells = len(groups), deque([(x, y)]), []
            labels[y, x] = label
            while q:
                cx, cy = q.popleft()
                cells.append((cx, cy))
                for nx, ny in ((cx-1, cy), (cx+1, cy), (cx, cy-1), (cx, cy+1)):
                    if 0 <= nx < w and 0 <= ny < h and mask[ny, nx] and labels[ny, nx] < 0:
                        labels[ny, nx] = label
                        q.append((nx, ny))
            groups.append(cells)
    return labels, groups


def _footprint(path):
    data, raw = _yaml(path)

    def find(value):
        if isinstance(value, dict):
            if 'footprint' in value:
                item = value['footprint']
                return yaml.safe_load(item) if isinstance(item, str) else item
            for child in value.values():
                found = find(child)
                if found is not None:
                    return found
        return None

    points = find(data)
    try:
        poly = [tuple(map(float, point)) for point in points]
    except (TypeError, ValueError) as exc:
        raise ValueError('Footprint must be a polygon') from exc
    if len(poly) < 3 or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in poly):
        raise ValueError('Invalid footprint polygon')
    if not _inside(poly, 0, 0):
        raise ValueError('Footprint must contain robot center')
    inradius = float('inf')
    circumradius = 0.0
    for a, b in zip(poly, poly[1:] + poly[:1]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx+dy*dy
        t = max(0.0, min(1.0, -(a[0]*dx+a[1]*dy)/length2)) if length2 else 0
        inradius = min(inradius, math.hypot(a[0]+t*dx, a[1]+t*dy))
    circumradius = max(math.hypot(x, y) for x, y in poly)
    return poly, inradius, circumradius, hashlib.sha256(raw).hexdigest()


def _disk_offsets(radius, res):
    r, reach = radius/res, math.ceil(radius/res+.5)
    return tuple((x, y) for y in range(-reach, reach+1) for x in range(-reach, reach+1)
                 if max(abs(x)-.5, 0)**2+max(abs(y)-.5, 0)**2 <= r*r+1e-9)


def _disk_structure(radius, resolution):
    offsets = _disk_offsets(radius, resolution)
    reach = max(max(abs(x), abs(y)) for x, y in offsets)
    structure = np.zeros((2*reach+1, 2*reach+1), dtype=bool)
    for x, y in offsets:
        structure[reach+y, reach+x] = True
    return structure


def _fits(grid, region, x, y, offsets):
    h, w = grid.shape
    return all(0 <= x+dx < w and 0 <= y+dy < h and region[y+dy, x+dx]
               and 0 <= int(grid[y+dy, x+dx]) <= _FREE_MAX for dx, dy in offsets)


def _clear_ray(grid, region, start, end):
    x, y = start
    ex, ey = end
    dx, dy = abs(ex-x), abs(ey-y)
    sx, sy = (1 if x < ex else -1), (1 if y < ey else -1)
    error = dx-dy
    h, w = grid.shape
    while (x, y) != (ex, ey):
        if (x, y) != start and (not (0 <= x < w and 0 <= y < h)
                or not region[y, x] or not 0 <= int(grid[y, x]) <= _FREE_MAX):
            return False
        twice = 2*error
        if twice > -dy:
            error -= dy
            x += sx
        if twice < dx:
            error += dx
            y += sy
    return True


def analyze_saved_map(map_yaml_path, operating_region_path, footprint_path):
    '''Return coverage_report data using only raw map, approved polygon and footprint.'''
    from .mapping_domain import load_domain
    grid, res, origin, map_hash, yaml_hash, image_name = _read_map(map_yaml_path)
    domain = load_domain(operating_region_path)
    if domain.get('operator_approved') is not True:
        raise ValueError('Operating region is not explicitly approved')
    footprint, inner_r, outer_r, footprint_hash = _footprint(footprint_path)
    region = _region_mask(grid.shape, domain, res, origin)
    unknown_labels, unknown_groups = _components((grid == -1) & region)
    free_labels, free_groups = _components((grid >= 0) & (grid <= _FREE_MAX) & region)
    from scipy.ndimage import binary_erosion
    free_mask = (grid >= 0) & (grid <= _FREE_MAX) & region
    inner_mask = binary_erosion(
        free_mask, structure=_disk_structure(inner_r, res), border_value=0)
    outer_mask = binary_erosion(
        free_mask, structure=_disk_structure(outer_r, res), border_value=0)
    contacts, outside_contacts = [], []
    h, w = grid.shape
    for y in range(h):
        for x in range(w):
            if grid[y, x] != -1:
                continue
            free = [[nx, ny] for nx, ny in
                    ((x-1, y), (x+1, y), (x, y-1), (x, y+1))
                    if 0 <= nx < w and 0 <= ny < h and 0 <= int(grid[ny, nx]) <= _FREE_MAX]
            if not free:
                continue
            wx, wy = _world(x, y, res, origin)
            item = {'unknown_cell': [x, y], 'unknown_world': {'x': wx, 'y': wy},
                    'free_cells': free,
                    'free_world': [{'x': _world(fx, fy, res, origin)[0],
                                    'y': _world(fx, fy, res, origin)[1]} for fx, fy in free]}
            if region[y, x]:
                free = [[fx, fy] for fx, fy in free if region[fy, fx]]
                if free:
                    item['free_cells'] = free
                    item['free_world'] = [{'x': _world(fx, fy, res, origin)[0],
                                           'y': _world(fx, fy, res, origin)[1]} for fx, fy in free]
                    contacts.append(item)
            else:
                outside_contacts.append({**item, 'classification': OUTSIDE_DOMAIN_CONTACT,
                                         'category': OUTSIDE_DOMAIN_CONTACT})

    safe_by_group, inner_by_group = {}, {}
    for gid, cells in enumerate(free_groups):
        safe_by_group[gid] = [(x, y) for x, y in cells if outer_mask[y, x]]
        inner_by_group[gid] = [(x, y) for x, y in cells if inner_mask[y, x]]

    for item in contacts:
        x, y = item['unknown_cell']
        adjacent = sorted({int(free_labels[fy, fx]) for fx, fy in item['free_cells']
                           if region[fy, fx] and free_labels[fy, fx] >= 0})
        candidate = None
        for gid in adjacent:
            poses = sorted(safe_by_group[gid], key=lambda p: (p[0]-x)**2+(p[1]-y)**2)
            for px, py in poses:
                if not _clear_ray(grid, region, (px, py), (x, y)):
                    continue
                ray = math.atan2(y-py, x-px)
                wx, wy = _world(px, py, res, origin)
                candidate = {'robot_pose': {'x': wx, 'y': wy, 'yaw_rad': ray},
                             'target_ray_angle_rad': ray,
                             'evidence': '2d_map_geometric_candidate_only'}
                break
            if candidate:
                break
        if candidate:
            item['classification'] = VISIBILITY_CANDIDATE
            item['reason'] = 'Clear 2-D map ray from a circumscribed-footprint-safe center; sensor result unproven.'
            item['visibility_candidate'] = candidate
        elif not any(inner_by_group.get(gid) for gid in adjacent):
            item['classification'] = FOOTPRINT_INACCESSIBLE
            item['reason'] = "No sampled center contains the footprint inscribed disk."
            item['visibility_candidate'] = None
        else:
            item['classification'] = UNDETERMINED
            item['reason'] = 'Map does not establish a footprint-safe 2-D observation pose.'
            item['visibility_candidate'] = None
        item['region_id'] = int(unknown_labels[y, x])

    by_region = {}
    for item in contacts:
        by_region.setdefault(item['region_id'], []).append(item)
    regions = []
    for rid, cells in enumerate(unknown_groups):
        items = by_region.get(rid, [])
        counts = {}
        for item in items:
            label = item['classification']
            counts[label] = counts.get(label, 0)+1
        xs, ys = [p[0] for p in cells], [p[1] for p in cells]
        regions.append({'region_id': rid, 'cell_count': len(cells),
                        'area_m2': len(cells)*res*res, 'contact_count': len(items),
                        'classification_counts': counts,
                        'cell_bounds': {'min_x': min(xs), 'max_x': max(xs),
                                        'min_y': min(ys), 'max_y': max(ys)}})

    edge_cells = []
    for y in range(h):
        for x in range(w):
            if ((x == 0 or y == 0 or x == w-1 or y == h-1)
                    and 0 <= int(grid[y, x]) <= _FREE_MAX):
                wx, wy = _world(x, y, res, origin)
                edge_cells.append({'cell': [x, y], 'world': {'x': wx, 'y': wy},
                                   'classification': MAP_EDGE_FREE_CELL,
                                   'outside_operating_area': not bool(region[y, x])})
    return {
        'schema_version': 1, 'classifier_version': CLASSIFIER_VERSION,
        'source': {'raw_map_sha256': map_hash, 'map_yaml_sha256': yaml_hash,
                   'operating_region_sha256': domain['sha256'],
                   'footprint_sha256': footprint_hash,
                   'map_yaml_file': Path(map_yaml_path).name, 'image_file': image_name},
        'geometry': {'width': w, 'height': h, 'resolution_m': res, 'origin': list(origin),
                     'operating_region_site_id': domain.get('site_id'),
                     'footprint_vertices_m': [list(p) for p in footprint],
                     'component_connectivity': 4, 'contact_connectivity': 4,
                     'visibility_model': '2-D occupancy geometry only; no sensor or SDF evidence'},
        'summary': {'operating_region_unknown_component_count': len(regions),
                    'operating_region_contact_count': len(contacts),
                    'outside_domain_contact_count': len(outside_contacts),
                    'map_edge_free_cell_count': len(edge_cells),
                    'outside_domain_map_edge_free_cell_count': sum(
                        bool(v['outside_operating_area']) for v in edge_cells)},
        'regions': regions, 'contacts': contacts,
        'outside_domain': {'contacts': outside_contacts, 'map_edge_free_cells': edge_cells},
    }


def write_coverage_report(map_yaml_path, operating_region_path, footprint_path, output_path):
    '''Generate coverage_report.json without modifying input files.'''
    report = analyze_saved_map(map_yaml_path, operating_region_path, footprint_path)
    Path(output_path).write_text(json.dumps(report, indent=2, sort_keys=True)+'\n',
                                 encoding='utf-8')
    return report


def convert_contact_outline(grid, report, region_ids):
    '''Copy occupancy grid; change only selected in-domain unknown-side contact cells to 100.'''
    source = np.asarray(grid)
    if source.ndim != 2:
        raise ValueError('Expected 2-D occupancy grid')
    result = source.copy()
    selected = {int(value) for value in region_ids}
    for item in report.get('contacts', []):
        if int(item['region_id']) not in selected:
            continue
        x, y = map(int, item['unknown_cell'])
        if 0 <= y < result.shape[0] and 0 <= x < result.shape[1] and result[y, x] == -1:
            result[y, x] = 100
    return result
