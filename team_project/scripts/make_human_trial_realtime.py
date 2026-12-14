from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/scripts/trial_human_flow.py')
s=p.read_text(encoding='utf-8')
s=s.replace('from serving_robot_person_simulator.pose_cli import PoseStream','from serving_robot_person_simulator.pose_cli import PoseStream\nfrom gz.transport13 import Node as GzNode\nfrom gz.msgs10.pose_pb2 import Pose as GzPose\nfrom gz.msgs10.boolean_pb2 import Boolean\ngz_node=GzNode()')
s=s.replace("            truth.update(x=t.transform.translation.x,y=t.transform.translation.y)","            q=t.transform.rotation\n            truth.update(x=t.transform.translation.x,y=t.transform.translation.y,h=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))")
s=s.replace('    x,y,h=actual_pose();fixture=',"    x,y,h=truth['x'],truth['y'],truth['h'];fixture=")
a=s.index('    else:\n        observed=pose_stream.snapshot()',s.index('def place('));b=s.index('    return x,y,h',a)
s=s[:a]+'''    else:
        observed=pose_stream.snapshot().get('test_person')
        previous=observed[0] if observed else previous
        started=time.monotonic();duration=2.
        while True:
            fraction=min(1.,(time.monotonic()-started)/duration)
            pose=GzPose();pose.name='test_person'
            pose.position.x=previous[0]+fraction*(fixture[0]-previous[0])
            pose.position.y=previous[1]+fraction*(fixture[1]-previous[1])
            pose.orientation.z=math.sin((h+math.pi)/2);pose.orientation.w=math.cos((h+math.pi)/2)
            ok,response=gz_node.request('/world/cafe/set_pose',pose,GzPose,Boolean,1000)
            if not ok or not response.data:raise RuntimeError('Person motion rejected')
            rclpy.spin_once(n,timeout_sec=.05)
            if fraction==1.:break
        return x,y,h
    child=subprocess.Popen(command)
    while child.poll() is None:rclpy.spin_once(n,timeout_sec=.05)
    if child.returncode:raise RuntimeError('Physical fixture operation failed')
'''+s[b:]
s=s.replace('place(1.5,-.9,True)','place(1.8,-.9,True)')
p.write_text(s,encoding='utf-8',newline='\n')
