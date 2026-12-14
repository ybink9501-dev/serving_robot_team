import rclpy,time,cv2,json
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cafe_autonomy.rgbd_people import Detector
from pathlib import Path
rclpy.init();n=Node('inspect_manager_person_camera');pub=n.create_publisher(String,'/person_simulator/command',10);frames={}
status={}
n.create_subscription(String,'/person_simulator/status',lambda m:status.update(json.loads(m.data)),10)
subs=[n.create_subscription(Image,'/robot_01/camera/'+v+'/image',lambda m,v=v:frames.update({v:m}),qos_profile_sensor_data) for v in ('front','rear_left','rear_right')]
def spin(t):
    end=time.monotonic()+t
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
end=time.monotonic()+20
while time.monotonic()<end and (pub.get_subscription_count()==0 or not status.get('robot_pose_valid')):spin(.2)
assert pub.get_subscription_count()>0 and status.get('robot_pose_valid'),status
assert not status.get('people'),status
pub.publish(String(data=json.dumps({'action':'spawn','count':2,'mode':'legacy'})))
end=time.monotonic()+20
while time.monotonic()<end and len(status.get('people',[]))!=2:spin(.2)
print(status,flush=True);assert len(status.get('people',[]))==2
spin(3)
for v,m in frames.items():cv2.imwrite('/mnt/f/ROS2/serving_robot_team/team_project/_local_only/manager_'+v+'.png',Detector.image(m))
print(list(frames));n.destroy_node();rclpy.shutdown()
