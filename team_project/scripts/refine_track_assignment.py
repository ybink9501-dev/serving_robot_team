from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/dynamic_policy.py'
s=p.read_text(encoding='utf-8')
s=s.replace('import math\n','import math\nimport numpy as np\nfrom scipy.optimize import linear_sum_assignment\n',1)
start=s.index('        # Match a whole sensor batch')
end=s.index('        candidates={}',start)
s=s[:start]+'''        # Match the full sensor batch with minimum total displacement.
        # Dummy columns allow genuinely new objects; their penalty ensures
        # valid existing matches win before a new identity is allocated.
'''+s[end:]
start=s.index('        assigned={}\n',start)
end=s.index('        for observation_index,observation in enumerate(observations):',start)
s=s[:start]+'''        matches={}
        observation_ids=list(candidates);track_ids=list(self.items)
        if observation_ids and track_ids:
            penalty=(len(observation_ids)+1)*(self.cfg['association_m']+1.)
            costs=np.full((len(observation_ids),len(track_ids)+len(observation_ids)),penalty)
            for row,index in enumerate(observation_ids):
                for col,key in enumerate(track_ids):
                    costs[row,col]=(distance(observations[index],(self.items[key].x,self.items[key].y))
                                    if key in candidates[index] else penalty*2)
            rows,cols=linear_sum_assignment(costs)
            for row,col in zip(rows,cols):
                if col<len(track_ids) and costs[row,col]<penalty:
                    matches[observation_ids[row]]=track_ids[col]
'''+s[end:]
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_uncertainty_regressions.py'
with p.open('a',encoding='utf-8') as f:
    f.write('''

def test_batch_matching_minimizes_identity_jumps_when_all_pairs_are_possible():
    tracks=Tracks(cfg())
    tracks.observe([(0.,0.,.2,'person'),(.6,0.,.2,'person')],0.,'RGBD_YOLO')
    tracks.observe([(.1,0.,.2,'person'),(.2,0.,.2,'person')],.2,'RGBD_YOLO')
    assert len(tracks.items)==2
    assert tracks.items['object_1'].x==.1
    assert tracks.items['object_2'].x==.2
''')
print('Track batch assignment now minimizes total displacement')
