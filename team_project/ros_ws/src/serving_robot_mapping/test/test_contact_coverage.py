"""Unit tests for map-only contact coverage analysis."""
import hashlib
import json
from pathlib import Path

from PIL import Image

import numpy as np

from serving_robot_mapping.contact_coverage import (
    FOOTPRINT_INACCESSIBLE,
    UNDETERMINED,
    VISIBILITY_CANDIDATE,
    analyze_saved_map,
    convert_contact_outline,
    write_coverage_report,
)

DATA = Path(__file__).parent / 'data' / '131847'
EXPECTED_RAW_SHA256 = (
    '4d1a52e450793869aa8757bfcde82ef3'
    'd4e51991bd02e6cabe7ff4cca9f16385'
)


def inputs():
    """Return test fixture paths."""
    return (
        DATA / 'R16-147_official_raw_map.yaml',
        DATA / 'operating_region.yaml',
        DATA / 'robot_01_footprint.yaml',
    )


def test_131847_contacts_and_region_ids_match_reference():
    """Verify reference contact and component counts."""
    map_yaml, domain, footprint = inputs()
    image = map_yaml.parent / 'R16-147_official_raw_map.pgm'
    digest = hashlib.sha256(image.read_bytes()).hexdigest()
    assert digest == EXPECTED_RAW_SHA256
    report = analyze_saved_map(map_yaml, domain, footprint)

    assert report['source']['raw_map_sha256'] == EXPECTED_RAW_SHA256
    assert report['summary']['operating_region_contact_count'] == 55
    assert report['summary']['outside_domain_contact_count'] == 1
    assert report['summary']['map_edge_free_cell_count'] == 2
    assert report['summary']['outside_domain_map_edge_free_cell_count'] == 2
    outside_contacts = report['outside_domain']['contacts']
    assert {tuple(item['unknown_cell']) for item in outside_contacts} == {
        (0, 61),
    }
    edge_cells = report['outside_domain']['map_edge_free_cells']
    assert {tuple(item['cell']) for item in edge_cells} == {
        (145, 0), (0, 62),
    }
    contact_counts = {
        item['region_id']: item['contact_count']
        for item in report['regions'] if item['contact_count']
    }
    assert contact_counts == {0: 9, 2: 2, 12: 1, 13: 8, 14: 35}
    assert report['geometry']['contact_connectivity'] == 4
    assert report['geometry']['component_connectivity'] == 4
    classes = {FOOTPRINT_INACCESSIBLE, VISIBILITY_CANDIDATE, UNDETERMINED}
    assert all(
        item['classification'] in classes for item in report['contacts']
    )


def test_report_writer_records_hashes_and_both_contact_sides(tmp_path):
    """Verify report hashes and paired contact coordinates."""
    map_yaml, domain, footprint = inputs()
    target = tmp_path / 'coverage_report.json'
    report = write_coverage_report(map_yaml, domain, footprint, target)
    saved = json.loads(target.read_text(encoding='utf-8'))

    assert saved == report
    assert saved['source']['raw_map_sha256'] == EXPECTED_RAW_SHA256
    assert len(saved['source']['operating_region_sha256']) == 64
    assert len(saved['source']['footprint_sha256']) == 64
    assert saved['classifier_version']
    item = saved['contacts'][0]
    assert len(item['unknown_cell']) == 2
    assert len(item['free_cells']) >= 1
    assert {'x', 'y'} <= set(item['unknown_world'])
    assert {'x', 'y'} <= set(item['free_world'][0])


def test_outline_changes_only_unknown_contacts_and_is_idempotent():
    """Verify conversion scope and idempotency."""
    map_yaml, domain, footprint = inputs()
    report = analyze_saved_map(map_yaml, domain, footprint)
    image_path = map_yaml.parent / 'R16-147_official_raw_map.pgm'
    image = np.asarray(Image.open(image_path), dtype=np.uint8)[::-1, :]
    original = np.where(image > 100, -1, image).astype(np.int16)
    before = original.copy()

    first = convert_contact_outline(original, report, {14})
    second = convert_contact_outline(first, report, {14})
    changed = {
        (int(x), int(y))
        for y, x in np.argwhere((original == -1) & (first == 100))
    }
    expected = {
        tuple(item['unknown_cell'])
        for item in report['contacts'] if item['region_id'] == 14
    }

    assert np.array_equal(original, before)
    assert np.array_equal(first, second)
    assert changed == expected
    assert len(changed) == 35
    assert np.array_equal(first[original != -1], original[original != -1])
    outside_items = (
        report['outside_domain']['contacts']
        + report['outside_domain']['map_edge_free_cells']
    )
    for item in outside_items:
        cell = item['unknown_cell'] if 'unknown_cell' in item else item['cell']
        x, y = cell
        assert first[y, x] == original[y, x]
