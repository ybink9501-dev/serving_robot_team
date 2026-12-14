import rclpy,time,json,math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init();n=Node('compare_scan_delivery');counts={'reliable':0,'sensor':0};stats={}
def cb(m,key):
    counts[key]+=1
    stats[key]={'frame':m.header.frame_id,'ranges':len(m.ranges),'valid':sum(math.isfinite(v) and m.range_min<=v<=m.range_max for v in m.ranges),'min':m.range_min,'max':m.range_max}
subs=[n.create_subscription(LaserScan,'/robot_02/scan',lambda m:cb(m,'reliable'),10),n.create_subscription(LaserScan,'/robot_02/scan',lambda m:cb(m,'sensor'),qos_profile_sensor_data)]
end=time.monotonic()+7
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
print(counts,stats);n.destroy_node();rclpy.shutdown()
