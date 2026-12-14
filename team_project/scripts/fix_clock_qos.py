from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\ros_ws\src\cafe_autonomy_gazebo\src\clock_relay.cpp')
s=p.read_text().replace('rclcpp::ClockQoS());','rclcpp::ClockQoS().reliable());')
p.write_text(s,encoding='utf-8',newline='\n')
