import rclpy,cv2,time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cafe_autonomy.rgbd_people import Detector
from pathlib import Path
rclpy.init();n=Node('inspect_corridor_camera');root=Path('/mnt/f/ROS2/serving_robot_team/team_project/_local_only');seen=set()
def cb(m,v):
    if v in seen:return
    cv2.imwrite(str(root/('corridor_'+v+'.png')),Detector.image(m));seen.add(v)
subs=[n.create_subscription(Image,'/robot_02/camera/'+v+'/image',lambda m,v=v:cb(m,v),qos_profile_sensor_data) for v in ('front','rear_left','rear_right')]
end=time.monotonic()+10
while len(seen)<3 and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
print(seen);n.destroy_node();rclpy.shutdown()
