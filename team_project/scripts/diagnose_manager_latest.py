import json
from pathlib import Path
r=Path('/mnt/f/ROS2/serving_robot_team/team_project');p=sorted((r/'_local_only').glob('manager_chain_20261101*.json'))[-1];d=json.loads(p.read_text());print('file',p)
for robot in ('robot_01','robot_02'):
 samples=[s['latest'] for s in d['samples'] if 'perception_'+robot in s['latest']]
 best=max(samples,key=lambda s:s['perception_'+robot].get('count',0)+s['perception_'+robot].get('candidate_count',0))
 print(robot,'max detections',max(s['perception_'+robot].get('count',0) for s in samples),'max candidates',max(s['perception_'+robot].get('candidate_count',0) for s in samples))
 print(json.dumps({k:best.get(k) for k in ('perception_'+robot,'dynamic_'+robot)},indent=2)[:12000])
