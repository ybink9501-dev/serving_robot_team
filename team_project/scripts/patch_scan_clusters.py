from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
path = root / 'ros_ws/src/cafe_autonomy/cafe_autonomy/dynamic_obstacles.py'
text = path.read_text(encoding='utf-8')
anchor = 'class DynamicObstacles(Node):\n'
helper = '''def foreground_clusters(points, beam_indices, max_gap, minimum_points):
    """Do not join returns across invalid or removed static LiDAR beams."""
    groups = []
    current = []
    previous_index = None
    for point, index in zip(points, beam_indices):
        separated = (previous_index is not None and index != previous_index + 1)
        if current and (separated or np.linalg.norm(point-current[-1]) > max_gap):
            if len(current) >= minimum_points:
                groups.append(np.array(current))
            current = []
        current.append(point)
        previous_index = index
    if len(current) >= minimum_points:
        groups.append(np.array(current))
    return groups


'''
assert anchor in text
text = text.replace(anchor, helper + anchor)
old = '''        groups=[];current=[]
        for point in points:
            if current and np.linalg.norm(point-current[-1])>self.cfg['cluster_gap_m']:
                if len(current)>=self.cfg['cluster_min_points']:groups.append(np.array(current))
                current=[]
            current.append(point)
        if len(current)>=self.cfg['cluster_min_points']:groups.append(np.array(current))
'''
new = '''        groups=foreground_clusters(points,indices[foreground],
                                   self.cfg['cluster_gap_m'],self.cfg['cluster_min_points'])
'''
assert old in text
path.write_text(text.replace(old, new), encoding='utf-8', newline='\n')
(root / 'tests/integration/test_scan_cluster_continuity.py').write_text('''"""Removed static beams must not create a synthetic merged foreground body."""
import numpy as np
from cafe_autonomy.dynamic_obstacles import foreground_clusters


def test_static_gap_separates_spatially_close_foreground_returns():
    points = np.array([[0.,0.], [.01,0.], [.02,0.], [.03,0.], [.04,0.], [.05,0.]])
    groups = foreground_clusters(points, [1,2,3,8,9,10], .25, 3)
    assert [len(group) for group in groups] == [3,3]


def test_contiguous_visible_arc_remains_one_object():
    points = np.array([[0.,0.], [.01,0.], [.02,0.], [.03,0.]])
    assert len(foreground_clusters(points, [1,2,3,4], .25, 3)) == 1


def test_real_distance_gap_and_minimum_support_are_preserved():
    points = np.array([[0.,0.], [.01,0.], [1.,0.], [1.01,0.], [1.02,0.]])
    groups = foreground_clusters(points, [1,2,3,4,5], .25, 3)
    assert len(groups) == 1
    assert np.allclose(groups[0], points[2:])
''', encoding='utf-8', newline='\n')
print('Preserved original LiDAR beam continuity during foreground clustering.')
