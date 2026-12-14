from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\scripts\mapping_session.py')
s=p.read_text(encoding='utf-8').replace("'odom':None,'first_odom'", "'odom':None,'odom_wall':0.,'first_odom'")
s=s.replace("state['odom']=p", "state['odom']=p;state['odom_wall']=time.monotonic()")
s=s.replace("{'/cafe_fleet','/amcl','/person_simulator_manager','/exploration_manager'}", "{'/cafe_fleet','/amcl','/person_simulator_manager','/person_detector','/person_state','/person_speed_limiter','/exploration_manager'}")
s=s.replace("and state['odom'] and not forbidden:", "and state['odom'] is not None and time.monotonic()-state['odom_wall']<1. and not forbidden:")
s=s.replace("        stop_at=None", "        stop_at=None;session_deadline=time.monotonic()+args.max_seconds+180.")
s=s.replace("            if (stopping or not owner_alive()) and stop_at is None:", "            if time.monotonic()>session_deadline and stop_at is None:\n                error='TEAM mapping session exceeded exploration and finalization deadline'\n                stopping=True\n            if (stopping or not owner_alive()) and stop_at is None:")
p.write_text(s,encoding='utf-8',newline='\n')
