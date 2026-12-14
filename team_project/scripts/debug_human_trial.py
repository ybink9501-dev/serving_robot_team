from pathlib import Path
p=Path('F:/ROS2/serving_robot_team/team_project/scripts/trial_human_flow.py')
s=p.read_text(encoding='utf-8').replace('def actual_pose():','def actual_pose(model=None):').replace("['gz','model','-m',a.robot,'-p']","['gz','model','-m',model or a.robot,'-p']")
s=s.replace("    if child.returncode:raise RuntimeError('Physical fixture operation failed')\n    return x,y,h", "    if child.returncode:raise RuntimeError('Physical fixture operation failed')\n    observed_pose=actual_pose('test_person')\n    report.setdefault('placements',[]).append({'target':fixture,'actual':observed_pose,'robot_before':[x,y,h],'robot_after':actual_pose()})\n    print('placement '+json.dumps(report['placements'][-1]),flush=True)\n    return x,y,h")
p.write_text(s,encoding='utf-8',newline='\n')
