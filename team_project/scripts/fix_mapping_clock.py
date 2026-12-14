from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\ros_ws\src\cafe_autonomy\launch\mapping_robot.launch.py')
s=p.read_text(encoding='utf-8').replace('DeclareLaunchArgument,OpaqueFunction,','DeclareLaunchArgument,GroupAction,OpaqueFunction,')
s=s.replace('from launch.substitutions import LaunchConfiguration','from launch.substitutions import LaunchConfiguration\nfrom launch_ros.actions import Node,SetRemap')
s=s.replace("if event.returncode==0:return [LogInfo(msg='Personal mapping role: reuse TEAM SLAM + Nav2 + frontier stack'),team]", "if event.returncode==0:return [LogInfo(msg='Personal mapping role: reuse TEAM SLAM + Nav2 + frontier stack'),GroupAction([SetRemap(src='serving_robot_bridge:/clock',dst='/mapping/raw_clock'),team])]")
s=s.replace('return [gazebo,RegisterEventHandler(', "return [gazebo,Node(package='cafe_autonomy_gazebo',executable='team_sim_clock',name='team_sim_clock'),RegisterEventHandler(")
p.write_text(s,encoding='utf-8',newline='\n')
