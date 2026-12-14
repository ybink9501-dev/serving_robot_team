from pathlib import Path
import csv,json,math

root=Path('F:/ROS2/serving_robot_team/team_project')
summary=json.loads((root/'_local_only/serving_trial_20261029_215758.summary.json').read_text())
metric=sorted((root/'_local_only/metrics').glob('*.csv'))[-1]
rows=list(csv.DictReader(metric.open()))
report={'trial_log':summary['log'],'mission_completed':summary['success'],
        'elapsed_wall_s':summary['elapsed_s'],'metric_file':str(metric),'robots':{}}
for robot,mission in summary['results'].items():
    valid=[r for r in rows if r['robot']==robot and r['mission_state']=='COMPLETED' and r['gt_x'] and r['tf_x']]
    row=valid[-1];target=mission['target_pose']
    position=math.hypot(float(row['gt_x'])-target[0],float(row['gt_y'])-target[1])
    angle=math.atan2(math.sin(float(row['gt_yaw'])-target[2]),math.cos(float(row['gt_yaw'])-target[2]))
    speeds=[float(r['cmd_safe_v']) for r in rows if r['robot']==robot and r['cmd_safe_v']]
    report['robots'][robot]={'final_state':mission['state'],'target':mission['target'],
        'map_position_error_m':mission['pose_error'][0],
        'actual_gazebo_position_error_m':position,'actual_gazebo_yaw_error_rad':angle,
        'actual_position_within_10cm':position<=.1,'actual_yaw_within_025rad':abs(angle)<=.25,
        'minimum_safe_speed_mps':min(speeds),'maximum_safe_speed_mps':max(speeds),
        'safe_speed_bounds_pass':min(speeds)>=-1e-6 and max(speeds)<=.25001}
(root/'_local_only/home_runtime_acceptance.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
