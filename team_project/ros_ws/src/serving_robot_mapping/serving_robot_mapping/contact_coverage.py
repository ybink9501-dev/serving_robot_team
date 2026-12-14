"""Static classification of raw map contacts within an approved region.

Visibility is a 2-D geometric possibility, not proof of sensor observation.
The source map is never modified by this analyzer or its conversion helper.
"""
import hashlib
import json
import math
from collections import deque
from pathlib import Path

from PIL import Image

import numpy as np

from scipy.ndimage import binary_erosion

import yaml

from .mapping_domain import load_domain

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
    meta, yaml_bytes = _yaml(path)
    if meta.get('mode') != 'raw' or int(meta.get('negate', 0)) != 0:
        raise ValueError('Expected non-negated raw map')
    resolution = float(meta['resolution'])
    origin = tuple(map(float, meta['origin']))
    if (resolution <= 0 or len(origin) != 3
            or not all(map(math.isfinite, origin))):
        raise ValueError('Invalid map geometry')
    image_path = Path(path).parent / str(meta['image'])
    image_bytes = image_path.read_bytes()
    with Image.open(image_path) as image:
        if image.mode != 'L':
            raise ValueError('Expected 8-bit grayscale occupancy image')
        pixels = np.asarray(image, dtype=np.uint8)[::-1, :]
    # Project encoding: 0..25 free, 26..100 occupied, 101..255 unknown.
    grid = np.where(pixels > 100, -1, pixels).astype(np.int16)
    return (
        grid,
        resolution,
        origin,
        hashlib.sha256(image_bytes).hexdigest(),
        hashlib.sha256(yaml_bytes).hexdigest(),
        image_path.name,
    )


def _inside(polygon, x, y):
    result = False
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        cross = ((b[0] - a[0]) * (y - a[1])
                 - (b[1] - a[1]) * (x - a[0]))
        if (abs(cross) < 1e-10
                and min(a[0], b[0]) - 1e-10 <= x <= max(a[0], b[0]) + 1e-10
                and min(a[1], b[1]) - 1e-10 <= y <= max(a[1], b[1]) + 1e-10):
            return True
        if (a[1] > y) != (b[1] > y):
            crossing_x = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < crossing_x:
                result = not result
    return result


def _world(x, y, resolution, origin):
    ox, oy, yaw = origin
    gx, gy = (x + 0.5) * resolution, (y + 0.5) * resolution
    world_x = ox + math.cos(yaw) * gx - math.sin(yaw) * gy
    world_y = oy + math.sin(yaw) * gx + math.cos(yaw) * gy
    return world_x, world_y


def _world_record(x, y, resolution, origin):
    world_x, world_y = _world(x, y, resolution, origin)
    return {'x': world_x, 'y': world_y}


def _region_mask(shape, domain, resolution, origin):
    height, width = shape
    polygon = domain['interior_polygon']
    return np.asarray([
        [_inside(polygon, *_world(x, y, resolution, origin))
         for x in range(width)]
        for y in range(height)
    ], dtype=bool)


def _components(mask):
    height, width = mask.shape
    labels = np.full((height, width), -1, dtype=np.int32)
    groups = []
    for y in range(height):
        for x in range(width):
            if not mask[y, x] or labels[y, x] >= 0:
                continue
            label = len(groups)
            queue = deque([(x, y)])
            labels[y, x] = label
            cells = []
            while queue:
                cx, cy = queue.popleft()
                cells.append((cx, cy))
                for nx, ny in ((cx - 1, cy), (cx + 1, cy),
                               (cx, cy - 1), (cx, cy + 1)):
                    in_bounds = 0 <= nx < width and 0 <= ny < height
                    if (in_bounds and mask[ny, nx] and labels[ny, nx] < 0):
                        labels[ny, nx] = label
                        queue.append((nx, ny))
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
        polygon = [tuple(map(float, point)) for point in points]
    except (TypeError, ValueError) as exc:
        raise ValueError('Footprint must be a polygon') from exc
    invalid = (
        len(polygon) < 3
        or any(
            len(point) != 2 or not all(map(math.isfinite, point))
            for point in polygon
        )
    )
    if invalid:
        raise ValueError('Invalid footprint polygon')
    if not _inside(polygon, 0, 0):
        raise ValueError('Footprint must contain robot center')

    inradius = float('inf')
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length_squared = dx * dx + dy * dy
        if length_squared:
            t = -(a[0] * dx + a[1] * dy) / length_squared
            t = max(0.0, min(1.0, t))
        else:
            t = 0.0
        nearest_x, nearest_y = a[0] + t * dx, a[1] + t * dy
        inradius = min(inradius, math.hypot(nearest_x, nearest_y))
    circumradius = max(math.hypot(x, y) for x, y in polygon)
    return polygon, inradius, circumradius, hashlib.sha256(raw).hexdigest()


def _disk_offsets(radius, resolution):
    radius_cells = radius / resolution
    reach = math.ceil(radius_cells + 0.5)
    return tuple(
        (x, y)
        for y in range(-reach, reach + 1)
        for x in range(-reach, reach + 1)
        if (max(abs(x) - 0.5, 0) ** 2
            + max(abs(y) - 0.5, 0) ** 2 <= radius_cells ** 2 + 1e-9)
    )


def _disk_structure(radius, resolution):
    offsets = _disk_offsets(radius, resolution)
    reach = max(max(abs(x), abs(y)) for x, y in offsets)
    structure = np.zeros((2 * reach + 1, 2 * reach + 1), dtype=bool)
    for x, y in offsets:
        structure[reach + y, reach + x] = True
    return structure


def _clear_ray(grid, region, start, end):
    x, y = start
    end_x, end_y = end
    delta_x, delta_y = abs(end_x - x), abs(end_y - y)
    step_x = 1 if x < end_x else -1
    step_y = 1 if y < end_y else -1
    error = delta_x - delta_y
    height, width = grid.shape
    while (x, y) != (end_x, end_y):
        valid = (
            0 <= x < width and 0 <= y < height
            and region[y, x] and 0 <= int(grid[y, x]) <= _FREE_MAX
        )
        if (x, y) != start and not valid:
            return False
        twice_error = 2 * error
        if twice_error > -delta_y:
            error -= delta_y
            x += step_x
        if twice_error < delta_x:
            error += delta_x
            y += step_y
    return True


def analyze_saved_map(map_yaml_path, operating_region_path, footprint_path):
    """Analyze a raw map using only the map, approved region, and footprint."""
    grid, resolution, origin, map_hash, yaml_hash, image_name = _read_map(
        map_yaml_path)
    domain = load_domain(operating_region_path)
    if domain.get('operator_approved') is not True:
        raise ValueError('Operating region is not explicitly approved')
    footprint, inner_radius, outer_radius, footprint_hash = _footprint(
        footprint_path)
    region = _region_mask(grid.shape, domain, resolution, origin)
    unknown_mask = (grid == -1) & region
    free_mask = (grid >= 0) & (grid <= _FREE_MAX) & region
    unknown_labels, unknown_groups = _components(unknown_mask)
    free_labels, free_groups = _components(free_mask)

    inner_safe = binary_erosion(
        free_mask,
        structure=_disk_structure(inner_radius, resolution),
        border_value=0,
    )
    outer_safe = binary_erosion(
        free_mask,
        structure=_disk_structure(outer_radius, resolution),
        border_value=0,
    )
    contacts, outside_contacts = [], []
    height, width = grid.shape
    for y in range(height):
        for x in range(width):
            if grid[y, x] != -1:
                continue
            free_cells = [
                [nx, ny]
                for nx, ny in ((x - 1, y), (x + 1, y),
                               (x, y - 1), (x, y + 1))
                if (0 <= nx < width and 0 <= ny < height
                    and 0 <= int(grid[ny, nx]) <= _FREE_MAX)
            ]
            if not free_cells:
                continue
            unknown_world = _world_record(x, y, resolution, origin)
            item = {
                'unknown_cell': [x, y],
                'unknown_world': unknown_world,
                'free_cells': free_cells,
                'free_world': [
                    _world_record(fx, fy, resolution, origin)
                    for fx, fy in free_cells
                ],
            }
            if region[y, x]:
                free_cells = [
                    [fx, fy] for fx, fy in free_cells if region[fy, fx]
                ]
                if free_cells:
                    item['free_cells'] = free_cells
                    item['free_world'] = [
                        _world_record(fx, fy, resolution, origin)
                        for fx, fy in free_cells
                    ]
                    contacts.append(item)
            else:
                item['classification'] = OUTSIDE_DOMAIN_CONTACT
                item['category'] = OUTSIDE_DOMAIN_CONTACT
                outside_contacts.append(item)

    safe_by_group, inner_by_group = {}, {}
    for group_id, cells in enumerate(free_groups):
        safe_by_group[group_id] = [
            (x, y) for x, y in cells if outer_safe[y, x]
        ]
        inner_by_group[group_id] = [
            (x, y) for x, y in cells if inner_safe[y, x]
        ]

    for item in contacts:
        x, y = item['unknown_cell']
        adjacent = sorted({
            int(free_labels[fy, fx])
            for fx, fy in item['free_cells']
            if region[fy, fx] and free_labels[fy, fx] >= 0
        })
        candidate = None
        for group_id in adjacent:
            poses = sorted(
                safe_by_group[group_id],
                key=lambda pose: (pose[0] - x) ** 2 + (pose[1] - y) ** 2,
            )
            for px, py in poses:
                if not _clear_ray(grid, region, (px, py), (x, y)):
                    continue
                ray = math.atan2(y - py, x - px)
                pose_world = _world_record(px, py, resolution, origin)
                candidate = {
                    'robot_pose': {
                        'x': pose_world['x'],
                        'y': pose_world['y'],
                        'yaw_rad': ray,
                    },
                    'target_ray_angle_rad': ray,
                    'evidence': '2d_map_geometric_candidate_only',
                }
                break
            if candidate:
                break
        if candidate:
            item['classification'] = VISIBILITY_CANDIDATE
            item['reason'] = (
                'Clear 2-D map ray from a '
                'circumscribed-footprint-safe center; '
                'sensor result unproven.'
            )
            item['visibility_candidate'] = candidate
        elif not any(inner_by_group.get(group_id) for group_id in adjacent):
            item['classification'] = FOOTPRINT_INACCESSIBLE
            item['reason'] = (
                'No sampled center contains the footprint inscribed disk.'
            )
            item['visibility_candidate'] = None
        else:
            item['classification'] = UNDETERMINED
            item['reason'] = (
                'Map does not establish a footprint-safe 2-D observation pose.'
            )
            item['visibility_candidate'] = None
        item['region_id'] = int(unknown_labels[y, x])

    by_region = {}
    for item in contacts:
        by_region.setdefault(item['region_id'], []).append(item)
    regions = []
    for region_id, cells in enumerate(unknown_groups):
        items = by_region.get(region_id, [])
        class_counts = {}
        for item in items:
            label = item['classification']
            class_counts[label] = class_counts.get(label, 0) + 1
        xs, ys = [point[0] for point in cells], [point[1] for point in cells]
        regions.append({
            'region_id': region_id,
            'cell_count': len(cells),
            'area_m2': len(cells) * resolution * resolution,
            'contact_count': len(items),
            'classification_counts': class_counts,
            'cell_bounds': {
                'min_x': min(xs),
                'max_x': max(xs),
                'min_y': min(ys),
                'max_y': max(ys),
            },
        })

    edge_cells = []
    for y in range(height):
        for x in range(width):
            is_edge = x == 0 or y == 0 or x == width - 1 or y == height - 1
            if is_edge and 0 <= int(grid[y, x]) <= _FREE_MAX:
                edge_cells.append({
                    'cell': [x, y],
                    'world': _world_record(x, y, resolution, origin),
                    'classification': MAP_EDGE_FREE_CELL,
                    'outside_operating_area': not bool(region[y, x]),
                })

    return {
        'schema_version': 1,
        'classifier_version': CLASSIFIER_VERSION,
        'source': {
            'raw_map_sha256': map_hash,
            'map_yaml_sha256': yaml_hash,
            'operating_region_sha256': domain['sha256'],
            'footprint_sha256': footprint_hash,
            'map_yaml_file': Path(map_yaml_path).name,
            'image_file': image_name,
        },
        'geometry': {
            'width': width,
            'height': height,
            'resolution_m': resolution,
            'origin': list(origin),
            'operating_region_site_id': domain.get('site_id'),
            'footprint_vertices_m': [list(point) for point in footprint],
            'component_connectivity': 4,
            'contact_connectivity': 4,
            'visibility_model': (
                '2-D occupancy geometry only; no sensor or SDF evidence'
            ),
        },
        'summary': {
            'operating_region_unknown_component_count': len(regions),
            'operating_region_contact_count': len(contacts),
            'outside_domain_contact_count': len(outside_contacts),
            'map_edge_free_cell_count': len(edge_cells),
            'outside_domain_map_edge_free_cell_count': sum(
                bool(item['outside_operating_area']) for item in edge_cells
            ),
        },
        'regions': regions,
        'contacts': contacts,
        'outside_domain': {
            'contacts': outside_contacts,
            'map_edge_free_cells': edge_cells,
        },
    }


def write_coverage_report(
        map_yaml_path, operating_region_path, footprint_path, output_path):
    """Write coverage_report.json without modifying input files."""
    report = analyze_saved_map(
        map_yaml_path, operating_region_path, footprint_path)
    contents = json.dumps(report, indent=2, sort_keys=True) + '\n'
    Path(output_path).write_text(contents, encoding='utf-8')
    return report


def convert_contact_outline(grid, report, region_ids):
    """Copy a grid and change selected unknown-side contact cells.

    Changes only unknown-side cells to occupancy value 100.
    """
    source = np.asarray(grid)
    if source.ndim != 2:
        raise ValueError('Expected 2-D occupancy grid')
    result = source.copy()
    selected = {int(value) for value in region_ids}
    for item in report.get('contacts', []):
        if int(item['region_id']) not in selected:
            continue
        x, y = map(int, item['unknown_cell'])
        in_bounds = 0 <= y < result.shape[0] and 0 <= x < result.shape[1]
        if in_bounds and result[y, x] == -1:
            result[y, x] = 100
    return result
