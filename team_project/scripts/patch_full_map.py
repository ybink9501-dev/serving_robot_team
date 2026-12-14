from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
folder = root/'maps/stores/demo_store'
(folder/'team_full_aligned.yaml').write_text('''# Existing TEAM synthetic map, aligned to the personal navigation frame.
# Source image and geometry are unchanged; this is NOT a new LiDAR/SLAM map.
# Original TEAM origin [-4.5,-3.5] + world_to_map [3.2,2.25].
image: map.pgm
mode: trinary
resolution: 0.05
origin: [-1.3, -1.25, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
''', encoding='utf-8',newline='\n')
system=root/'config/integration/system.yaml'
text=system.read_text(encoding='utf-8')
assert 'map_yaml: maps/stores/demo_store/team_lidar_initial.yaml' in text
system.write_text(text.replace('map_yaml: maps/stores/demo_store/team_lidar_initial.yaml',
    'map_yaml: maps/stores/demo_store/team_full_aligned.yaml'),encoding='utf-8',newline='\n')
(root/'tests/integration/test_operational_map_coverage.py').write_text('''"""The active map must allow localization updates at every operational goal."""
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
from nav_msgs.msg import OccupancyGrid
from cafe_autonomy.map_odom_guard import known_fraction


def test_active_map_covers_all_operational_destinations():
    root = Path(__file__).resolve().parents[2]
    system = yaml.safe_load((root/'config/integration/system.yaml').read_text())
    path = root/system['map_yaml']
    config = yaml.safe_load(path.read_text())
    pixels = np.flipud(np.array(Image.open(path.parent/config['image']).convert('L')))
    grid = OccupancyGrid()
    grid.info.width = pixels.shape[1]
    grid.info.height = pixels.shape[0]
    grid.info.resolution = config['resolution']
    grid.info.origin.position.x, grid.info.origin.position.y = config['origin'][:2]
    grid.info.origin.orientation.w = 1.
    values = np.full(pixels.shape,-1,dtype=np.int8)
    values[pixels > 255*(1-config['free_thresh'])] = 0
    values[pixels < 255*(1-config['occupied_thresh'])] = 100
    grid.data = values.ravel().tolist()
    destinations = yaml.safe_load((root/system['waypoints_file']).read_text())['destinations']
    guard = system['localization_guard']
    for name, goal in destinations.items():
        poses = goal.get('approaches',{}).values() if 'approaches' in goal else [goal]
        for pose in poses:
            assert known_fraction(grid,pose['x'],pose['y'],guard['known_radius_m']) >= guard['min_known_fraction'], name
''',encoding='utf-8',newline='\n')
print('Selected the existing full TEAM map with explicit personal-frame alignment.')
