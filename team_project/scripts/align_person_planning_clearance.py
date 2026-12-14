from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project');pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
p=pkg/'dynamic_policy.py';s=p.read_text(encoding='utf-8')
insert='''

def navigation_envelope_radius(track,cfg):
    radius=track.radius+cfg['costmap_padding_m']
    if track.label=='person':
        radius=max(radius,track.radius+cfg['person_stop_m']-cfg['robot_radius_m']+cfg['prediction_margin_m'])
    return radius


def mutual_peer_block(statuses,reports,held):
    moving={'GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME'}
    if not all(statuses.get(r,{}).get('state') in moving for r in ('robot_01','robot_02')):return False
    blocked={r for r,d in reports.items() if d.get('sensor_fresh') is True and
             any(t.get('class')=='robot' and t.get('blocks_path') for t in d.get('tracks',[]))}
    return len(blocked)==2 or any(next(p for p in ('robot_01','robot_02') if p!=r) in held for r in blocked)
'''
s=s.replace('\n\nclass DynamicPolicy:',insert+'\n\nclass DynamicPolicy:')
s=s.replace("'radius':tr.radius+(cfg['prediction_margin_m'] if tr.uncertain else 0.)}","'radius':tr.radius+(cfg['prediction_margin_m'] if tr.uncertain else 0.),'label':tr.label}")
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'dynamic_obstacles.py';s=p.read_text(encoding='utf-8')
s=s.replace('path_blocks, obstacle_samples','path_blocks, obstacle_samples, navigation_envelope_radius')
s=s.replace("padding=0. if surface else self.cfg['costmap_padding_m']", "padding=0. if surface else navigation_envelope_radius(tr,self.cfg)-radius")
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'dynamic_mission.py';s=p.read_text(encoding='utf-8')
s=s.replace("'policy_required_m':cfg['robot_radius_m']+obstacle['radius']+cfg['path_margin_m']", "'policy_required_m':max(cfg['robot_radius_m']+obstacle['radius']+cfg['path_margin_m'],\n                           cfg['person_stop_m']+obstacle['radius']+cfg['detour_path_margin_m'] if obstacle.get('label')=='person' else 0.)")
p.write_text(s,encoding='utf-8',newline='\n')
p=pkg/'fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('from .yield_policy import candidate_poses','from .dynamic_policy import mutual_peer_block\nfrom .yield_policy import candidate_poses')
s=s.replace("        if mutual_goal_occupancy:traffic_conflict.update(ROBOT_IDS)", "        if mutual_goal_occupancy or mutual_peer_block(self.status,self.dynamic,traffic_conflict):traffic_conflict.update(ROBOT_IDS)")
s=s.replace("if probe['pending']==0 and not probe['dispatching']:self._finish_yield_probe()", "if self.yield_probe is probe and probe['pending']==0 and not probe['dispatching']:self._finish_yield_probe()")
p.write_text(s,encoding='utf-8',newline='\n')
(root/'tests/integration/test_planning_safety_clearance.py').write_text('''from types import SimpleNamespace
from pathlib import Path
import yaml
from cafe_autonomy.dynamic_policy import navigation_envelope_radius,mutual_peer_block
from cafe_autonomy.dynamic_mission import candidate_evidence

def cfg():return yaml.safe_load((Path(__file__).resolve().parents[2]/'config/integration/runtime_limits.yaml').read_text())['dynamic_obstacles']

def test_person_planning_envelope_respects_semantic_surface_stop_distance():
    c=cfg();p=SimpleNamespace(radius=.25,label='person')
    r=navigation_envelope_radius(p,c)
    assert r+c['robot_radius_m']-p.radius>=c['person_stop_m']+c['prediction_margin_m']-1e-9
    ev=candidate_evidence([(0.,0.),(3.,0.)],[{'x':1.,'y':1.,'radius':.25,'label':'person'}],c,'GridBased')
    assert ev['obstacle_clearances'][0]['policy_required_m']>=1.05

def test_fleet_recognizes_mutual_dynamic_peer_hold_before_minimum_separation():
    status={r:{'state':'GOING_DIRECT'} for r in ('robot_01','robot_02')}
    report={'sensor_fresh':True,'tracks':[{'class':'robot','blocks_path':True}]}
    assert mutual_peer_block(status,{r:report for r in status},set())
    assert mutual_peer_block(status,{'robot_01':report},{'robot_02'})
    assert not mutual_peer_block(status,{'robot_01':report},set())
    assert not mutual_peer_block(status,{'robot_01':{'sensor_fresh':False,'tracks':report['tracks']}},{'robot_02'})
''',encoding='utf-8')
print('Person route clearance aligned to semantic STOP; active peer blocks delegated to Fleet')
