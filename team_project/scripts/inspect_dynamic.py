from pathlib import Path
import json
import numpy as np
from cafe_autonomy.dynamic_obstacles import DynamicObstacles
from cafe_autonomy.static_reference import closest

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
record = json.loads((root/'_local_only/dynamic/robot_02_20261029_213011.jsonl').read_text().splitlines()[-1])
dummy = type('StaticWorld', (), {'static_shapes': []})()
DynamicObstacles.load_static_world(dummy, root/'ros_ws/src/serving_robot_gazebo/worlds/cafe.world.sdf')
registration = record['static_registration']
for track in record['tracks']:
    if not track['blocks_path']:
        continue
    world = np.array([track['x']-3.2, track['y']-2.25])
    aligned = np.array(registration['rotation']) @ world + np.array(registration['translation'])
    nearest = sorted([(float(closest(aligned.reshape(1,2),[shape])[0][0]), shape)
                      for shape in dummy.static_shapes])[:4]
    print(json.dumps({'track': track, 'world_center': world.tolist(),
                      'aligned_center': aligned.tolist(), 'nearest_static_surfaces': nearest}))
