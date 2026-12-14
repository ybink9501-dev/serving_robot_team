from pathlib import Path

root=Path('F:/ROS2/serving_robot_team/team_project')
path=root/'scripts/human_acceptance.py'
text=path.read_text(encoding='utf-8')
text=text.replace('import json,time,uuid,urllib.request','import json,time,uuid,urllib.request,subprocess,sys')
old="""start=time.monotonic()
while time.monotonic()-start<35:rclpy.spin_once(n,timeout_sec=.05)
"""
new="""start=time.monotonic();moved_close=False
while time.monotonic()-start<35:
    rclpy.spin_once(n,timeout_sec=.05)
    if not moved_close and time.monotonic()-start>=12:
        # Reposition the actual Gazebo fixture; never publish detector results.
        subprocess.run([sys.executable,str(root/'scripts/person_scenario.py'),'move',
                        '--relative-to','robot_02','--distance','0.7','--duration','0'],check=True)
        moved_close=True
"""
assert old in text
text=text.replace(old,new)
old="""report={'request_id':rid,'actual_detector_only':True,'slow_samples':len(slow),'person_stop_samples':len(stop),'stationary_replan_events':[e for e in events if 'REPLAN' in e.get('event','')],'samples':samples,'events':events}
"""
new="""# This fixture blocks the requested route: dynamic OBSERVE/WAIT_BLOCKED is
# intentionally allowed to stop before the lower-priority semantic SLOW band.
early_stop=[s for s in samples if s['safety_status'].get('detector_fresh') is True
            and s['safety_status'].get('person_distance_m') is not None
            and .8<s['safety_status']['person_distance_m']<=1.5
            and s['safety_status'].get('state')=='STOP'
            and s.get('cmd_vel_nav_smooth',{}).get('v',0)>.01
            and abs(s.get('cmd_vel',{}).get('v',1))<.001
            and abs(s.get('cmd_vel',{}).get('w',1))<.001]
report={'request_id':rid,'actual_detector_only':True,'scenario':'stationary person blocking requested route',
        'slow_samples':len(slow),'slow_verified':bool(slow),'early_blocked_stop_samples':len(early_stop),
        'fixture_moved_close':moved_close,'person_stop_samples':len(stop),
        'stationary_replan_events':[e for e in events if 'REPLAN' in e.get('event','')],'samples':samples,'events':events}
"""
assert old in text
text=text.replace(old,new)
text=text.replace("raise SystemExit(0 if slow and stop else 1)","raise SystemExit(0 if moved_close and (slow or early_stop) and stop else 1)")
path.write_text(text,encoding='utf-8',newline='\n')
print('Blocked-person acceptance now distinguishes conservative early stop from SLOW.')
