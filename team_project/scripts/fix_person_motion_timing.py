from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/scripts/person_scenario.py')
s=p.read_text(encoding='utf-8')
s=s.replace("def service(name,typ,request):", """try:
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from google.protobuf.text_format import Parse
    transport=Node()
except ImportError:
    transport=None

def service(name,typ,request):
    if name=='set_pose' and transport is not None:
        ok,response=transport.request('/world/cafe/'+name,Parse(request,Pose()),Pose,Boolean,5000)
        if not ok or not response.data:raise RuntimeError('Gazebo set_pose rejected or timed out')
        return 'data: true'
""")
s=s.replace("    for i in range(steps+1):", "    started=time.monotonic()\n    for i in range(steps+1):")
s=s.replace("        if steps>1:time.sleep(args.duration/steps)","        if steps>1:time.sleep(max(0.,started+(i+1)*args.duration/steps-time.monotonic()))")
p.write_text(s,encoding='utf-8',newline='\n')
p=Path('F:/ROS2/serving_robot_team/team_project/scripts/trial_human_flow.py')
s=p.read_text(encoding='utf-8').replace("'--duration','8.0'","'--duration','2.0'").replace('place(.9,0.)','place(1.0,0.)')
p.write_text(s,encoding='utf-8',newline='\n')
