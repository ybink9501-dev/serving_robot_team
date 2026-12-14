from pathlib import Path
import json
import numpy as np
from PIL import Image
import yaml
from nav_msgs.msg import OccupancyGrid
from cafe_autonomy.map_odom_guard import known_fraction

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
folder = root/'maps/stores/demo_store'
report = {}
for name in ('team_lidar_initial.yaml','map.yaml'):
    config = yaml.safe_load((folder/name).read_text())
    pixels = np.flipud(np.asarray(Image.open(folder/config['image']).convert('L')))
    grid = OccupancyGrid()
    grid.info.width=pixels.shape[1];grid.info.height=pixels.shape[0]
    grid.info.resolution=config['resolution']
    offset=(3.2,2.25) if name=='map.yaml' else (0.,0.)
    grid.info.origin.position.x=config['origin'][0]+offset[0]
    grid.info.origin.position.y=config['origin'][1]+offset[1]
    grid.info.origin.orientation.w=1.
    data=np.full(pixels.shape,-1,dtype=np.int8)
    data[pixels>255*(1-config['free_thresh'])]=0
    data[pixels<255*(1-config['occupied_thresh'])]=100
    grid.data=data.ravel().tolist()
    report[name]={str(point):known_fraction(grid,*point,.75) for point in
                  [(0.,0.),(5.6,0.),(1.6,1.75),(4.75,1.75),(.9,3.7)]}
(root/'_local_only/map_coverage_comparison.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
