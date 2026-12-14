import json, math, time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener
from cafe_autonomy.dynamic_obstacles import DynamicObstacles, foreground_clusters, yaw
import yaml

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
rclpy.init(); node = Node('home_scan_replay'); received = {}
buffer = Buffer(); listener = TransformListener(buffer, node)
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
subs = [node.create_subscription(LaserScan, '/robot_02/scan', lambda m: received.update(scan=m), qos_profile_sensor_data),
        node.create_subscription(OccupancyGrid, '/robot_02/map', lambda m: received.update(map=m), qos)]
end = time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
scan = received['scan']; grid = received['map']
transform = buffer.lookup_transform('map',scan.header.frame_id,Time.from_msg(scan.header.stamp))
p = transform.transform.translation; a = yaw(transform.transform.rotation)
dummy = type('Snapshot', (), {})()
dummy.cfg = yaml.safe_load((root/'config/integration/runtime_limits.yaml').read_text())['dynamic_obstacles']
dummy.alignment = [3.2,2.25,0.]; dummy.static_shapes = []
DynamicObstacles.load_static_world(dummy,root/'ros_ws/src/serving_robot_gazebo/worlds/cafe.world.sdf')
DynamicObstacles.on_map(dummy,grid)
ranges = np.array(scan.ranges); angles = scan.angle_min+np.arange(len(ranges))*scan.angle_increment
valid = np.isfinite(ranges)&(ranges>=scan.range_min)&(ranges<=5.)
indices = np.where(valid)[0]; rr = ranges[valid]; aa = angles[valid]+a
x=p.x+rr*np.cos(aa); y=p.y+rr*np.sin(aa)
foreground = ~DynamicObstacles.static_points(dummy,x,y)
points = np.stack((x[foreground],y[foreground]),axis=1)
new = foreground_clusters(points,indices[foreground],.25,3)
old=[]; current=[]
for point in points:
    if current and np.linalg.norm(point-current[-1])>.25:
        if len(current)>=3:old.append(np.array(current))
        current=[]
    current.append(point)
if len(current)>=3:old.append(np.array(current))
def describe(groups):
    result=[]
    for group in groups:
        centre=group.mean(axis=0); radius=np.linalg.norm(group-centre,axis=1).max()
        if len(group)>=5:
            relative=group-centre; matrix=np.column_stack((2*relative[:,0],2*relative[:,1],np.ones(len(group))))
            fit,_,rank,_=np.linalg.lstsq(matrix,np.sum(relative**2,axis=1),rcond=None)
            square=fit[2]+fit[0]**2+fit[1]**2
            if rank==3 and square>0:
                fitted=math.sqrt(square); candidate=centre+fit[:2]
                residual=np.max(np.abs(np.linalg.norm(group-candidate,axis=1)-fitted))
                if .08<=fitted<=1. and residual<.03:centre=candidate;radius=fitted
        if radius<=1.:result.append({'x':float(centre[0]),'y':float(centre[1]),'radius':float(radius),'points':len(group)})
    return result
report={'old':describe(old),'new':describe(new),'registration':dummy.static_alignment}
(root/'_local_only/scan_cluster_replay.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
node.destroy_node();rclpy.shutdown()
