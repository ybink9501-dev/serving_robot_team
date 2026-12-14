from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project');p=root/'scripts/trial_human_flow.py';s=p.read_text(encoding='utf-8')
s=s.replace('from tf2_msgs.msg import TFMessage','from tf2_msgs.msg import TFMessage\nfrom serving_robot_person_simulator.pose_cli import PoseStream')
s=s.replace("latest={};samples=[];events=[];truth={};contacts=False;fixture=None;minimum=math.inf", "latest={};samples=[];events=[];truth={};contacts=False;fixture=None;minimum=math.inf\npose_stream=PoseStream('cafe','test_person',a.robot)")
s=s.replace("            if fixture:minimum=min(minimum,math.hypot(truth['x']-fixture[0],truth['y']-fixture[1]))", "            observed=pose_stream.snapshot().get('test_person')\n            if fixture and observed and time.monotonic()-observed[1]<.5:\n                minimum=min(minimum,math.hypot(truth['x']-observed[0][0],truth['y']-observed[0][1]))")
a=s.index('def place(');b=s.index('def slow(',a)
s=s[:a]+'''def place(forward,left,spawn=False):
    global fixture
    previous=fixture
    x,y,h=actual_pose();fixture=(x+forward*math.cos(h)-left*math.sin(h),y+forward*math.sin(h)+left*math.cos(h))
    command=[sys.executable,str(root/'scripts/person_scenario.py'),'spawn' if spawn else 'move',
        '--yaw',str(h+math.pi)]
    if spawn:command+=['--x',str(fixture[0]),'--y',str(fixture[1])]
    else:
        observed=pose_stream.snapshot().get('test_person')
        previous=observed[0] if observed else previous
        command+=['--x',str(previous[0]),'--y',str(previous[1]),
                  '--to-x',str(fixture[0]),'--to-y',str(fixture[1]),'--duration','4.5']
    child=subprocess.Popen(command)
    while child.poll() is None:rclpy.spin_once(n,timeout_sec=.05)
    if child.returncode:raise RuntimeError('Physical fixture operation failed')
    return x,y,h
def clear():
    global fixture
    if fixture is None:return
    result=subprocess.run([sys.executable,str(root/'scripts/person_scenario.py'),'clear'],capture_output=True)
    if result.returncode:raise RuntimeError('Physical fixture cleanup failed')
    fixture=None
'''+s[b:]
s=s.replace("place(.9,.9,True)","place(2.1,1.1,True)").replace(",15,'person SLOW observed'",",25,'person SLOW observed'")
s=s.replace('    place(.65,0.);','    place(.9,0.);')
s=s.replace("finally:\n    clear()", "finally:\n    try:clear()\n    except Exception as exc:report['cleanup_error']=str(exc);success=False")
s=s.replace('    n.destroy_node();rclpy.shutdown()', '    pose_stream.close();n.destroy_node();rclpy.shutdown()')
p.write_text(s,encoding='utf-8',newline='\n')
print('Person fixture starts farther away, walks continuously, and is measured from actual named Gazebo poses')
