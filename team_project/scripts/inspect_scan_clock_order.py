import rclpy,time,json
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
rclpy.init();n=Node('inspect_scan_clock_order');samples=[];latest={}
def safety(m):latest.update(json.loads(m.data))
def scan(m):
    samples.append({'scan':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'observer_clock':n.get_clock().now().nanoseconds*1e-9,'safety_clock':latest.get('command_time_s'),'fresh':latest.get('sensor_fresh'),'frame':m.header.frame_id})
subs=[n.create_subscription(String,'/robot_02/safety_status',safety,10),n.create_subscription(LaserScan,'/robot_02/scan',scan,qos_profile_sensor_data)]
n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
end=time.monotonic()+7
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
print(json.dumps(samples[-12:],indent=2));n.destroy_node();rclpy.shutdown()
