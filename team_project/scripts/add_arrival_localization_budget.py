from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'config/integration/runtime_limits.yaml';s=p.read_text(encoding='utf-8')
s=s.replace('  control_xy_target_m: 0.1\n','  localization_margin_m: 0.03\n')
s=s.replace('  control_yaw_target_rad: 0.18','  control_yaw_target_rad: 0.08726646259971647')
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py';s=p.read_text(encoding='utf-8')
s=s.replace("        self.fine_control_xy_target=self.limits['arrival'].get('control_xy_target_m',self.xy_tolerance)","        self.localization_margin=self.limits['arrival'].get('localization_margin_m',0.)")
s=s.replace("        # Position is accepted within 10 cm; then align to the table-facing yaw.\n        if d<=self.xy_tolerance:self.fine_aligning=True", "        # Preserve the 10 cm contract while reserving the configured budget\n        # for localization error; no Gazebo truth enters this controller.\n        acceptance=self.xy_tolerance-getattr(self,'localization_margin',0.)\n        if d<=acceptance:self.fine_aligning=True")
s=s.replace("        settled_allowed = not self.hold or (", "        if self.fine_aligning and d>acceptance and abs(eyaw)<=self.limits['arrival']['control_yaw_target_rad']:\n            self.fine_aligning=False\n        settled_allowed = not self.hold or (")
s=s.replace("self.fine_aligning and d<=self.xy_tolerance and abs(eyaw)","self.fine_aligning and d<=acceptance and abs(eyaw)")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/runtime_config.py';s=p.read_text(encoding='utf-8')
mark="    control_target=config['arrival'].get('control_xy_target_m',config['arrival']['xy_tolerance_m'])"
s=s.replace(mark,"""    margin=config['arrival'].get('localization_margin_m',0.)
    if isinstance(margin,bool) or not isinstance(margin,(int,float)) or not math.isfinite(margin) or not 0<=margin<config['arrival']['xy_tolerance_m']:
        raise ValueError('Invalid localization margin')
"""+mark)
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_settled_safety_hold.py';s=p.read_text(encoding='utf-8')
s=s.replace("inactive=True):","inactive=True, margin=0.):")
s=s.replace("hold=True, fine_since=0.","hold=True, localization_margin=margin, fine_since=0.")
s+='''

def test_localization_budget_does_not_mistake_estimated_nine_cm_for_physical_acceptance():
    assert not run(pose=(.09,0.,0.),margin=.03)
    assert run(pose=(.06,0.,0.),margin=.03)
'''
p.write_text(s,encoding='utf-8',newline='\n')
print('10 cm acceptance retained with 3 cm measured-localization budget and 5 degree final yaw target')
