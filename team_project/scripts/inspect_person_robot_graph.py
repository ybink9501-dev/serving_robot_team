import json,time
from pathlib import Path
import rclpy
from rclpy.node import Node
rclpy.init();n=Node('personal_graph_evidence')
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
topics=[f'/{r}/{t}' for r in ('robot_01','robot_02') for t in ('people_detected','people_candidates','dynamic_safety','cmd_vel_semantic','cmd_vel')]
topics+=['/model/test_person_01/cmd_vel','/person_simulator/status','/person_simulator/heartbeat']
data={t:[{'node':p.node_name,'namespace':p.node_namespace,'type':p.topic_type} for p in n.get_publishers_info_by_topic(t)] for t in topics}
data['nodes']=[ns.rstrip('/')+'/'+name for name,ns in n.get_node_names_and_namespaces()]
p=Path('/mnt/f/ROS2/serving_robot_team/team_project/_local_only')/('manager_graph_'+time.strftime('%Y%m%d_%H%M%S')+'.json');p.write_text(json.dumps(data,indent=2))
print(json.dumps(data,indent=2));n.destroy_node();rclpy.shutdown()
