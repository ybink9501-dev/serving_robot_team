from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
def edit(p,a,b):
    s=p.read_text(encoding='utf-8');assert a in s,(p,a[:60]);p.write_text(s.replace(a,b),encoding='utf-8',newline='\n')
p=pkg/'dynamic_policy.py'
edit(p,'    entity_id:str|None=None','    entity_id:str|None=None\n    surface_points:list=field(default_factory=list)')
edit(p,"'entity_id':self.entity_id}","'entity_id':self.entity_id,'surface_point_count':len(self.surface_points)}")
edit(p,"            if entity_id is not None:tr.entity_id=entity_id", "            if entity_id is not None:tr.entity_id=entity_id\n            tr.surface_points=list(observation[5]) if len(observation)>5 else []")
edit(p,"\n\nclass DynamicPolicy:","""

def obstacle_samples(track,cfg):
    if track.label=='unclassified_object' and track.stopped_since is not None and not track.moving and track.surface_points:
        return [(float(p[0]),float(p[1]),cfg['minimum_object_radius_m']) for p in track.surface_points]
    return [(track.x,track.y,track.radius)]


class DynamicPolicy:""")
edit(p,"            centre=distance(robot,(tr.x,tr.y));d=max(0.,centre-tr.radius)","            samples=obstacle_samples(tr,cfg)\n            d=max(0.,min(distance(robot,p)-p[2] for p in samples))\n            centre=distance(robot,(tr.x,tr.y))")
edit(p,"            blocked=active and path_blocks((tr.x,tr.y),tr.radius,robot,corridor,cfg) and d<=cfg['response_m']", "            blocked=active and any(path_blocks(p,p[2],robot,corridor,cfg) for p in samples) and d<=cfg['response_m']")
edit(p,"""            ttc,cpa=closest_approach((tr.x,tr.y),(tr.vx,tr.vy),robot,speed,cfg['prediction_horizon_s'])
            collision=(cpa<cfg['robot_radius_m']+tr.radius+cfg['prediction_margin_m'] and ttc<=cfg['ttc_stop_s'] and (ttc>0. or centre<cfg['robot_radius_m']+tr.radius+cfg['hard_stop_clearance_m']))""", """            predictions=[(p,*closest_approach(p,(tr.vx,tr.vy),robot,speed,cfg['prediction_horizon_s'])) for p in samples]
            _,ttc,cpa=min(predictions,key=lambda v:v[2]-v[0][2])
            collision=any(pcpa<cfg['robot_radius_m']+p[2]+cfg['prediction_margin_m'] and pt<=cfg['ttc_stop_s']
                          and (pt>0. or distance(robot,p)<cfg['robot_radius_m']+p[2]+cfg['hard_stop_clearance_m']) for p,pt,pcpa in predictions)""")
edit(p,"            rotation_risk=abs(angular_speed)>.02 and (centre<cfg['robot_radius_m']+tr.radius+cfg['prediction_margin_m'] or cpa<cfg['robot_radius_m']+tr.radius+cfg['prediction_margin_m'] and ttc<=cfg['rotation_prediction_s'])", "            rotation_risk=abs(angular_speed)>.02 and any(distance(robot,p)<cfg['robot_radius_m']+p[2]+cfg['prediction_margin_m'] or pcpa<cfg['robot_radius_m']+p[2]+cfg['prediction_margin_m'] and pt<=cfg['rotation_prediction_s'] for p,pt,pcpa in predictions)")
p=pkg/'dynamic_obstacles.py'
s=p.read_text(encoding='utf-8')
needle='from .dynamic_policy import '
line=next(line for line in s.splitlines() if line.startswith(needle))
s=s.replace(line,line+', obstacle_samples')
s=s.replace("else:objects.append((float(centre[0]),float(centre[1]),max(self.cfg['minimum_object_radius_m'],radius),'unclassified_object'))", "else:objects.append((float(centre[0]),float(centre[1]),max(self.cfg['minimum_object_radius_m'],radius),'unclassified_object',None,group[np.linspace(0,len(group)-1,min(32,len(group)),dtype=int)].tolist()))")
a="""                for a in np.linspace(0.,2*math.pi,24,endpoint=False):points.append([tr.x+(tr.radius+self.cfg['costmap_padding_m'])*math.cos(a),tr.y+(tr.radius+self.cfg['costmap_padding_m'])*math.sin(a),.3])
                points.append([tr.x,tr.y,.3])"""
b="""                samples=obstacle_samples(tr,self.cfg)
                surface=len(samples)>1
                for px,py,radius in samples:
                    padding=0. if surface else self.cfg['costmap_padding_m']
                    for a in np.linspace(0.,2*math.pi,8 if surface else 24,endpoint=False):
                        points.append([px+(radius+padding)*math.cos(a),py+(radius+padding)*math.sin(a),.3])
                    points.append([px,py,.3])"""
assert a in s;s=s.replace(a,b);p.write_text(s,encoding='utf-8',newline='\n')
(root/'tests/integration/test_stationary_surfaces.py').write_text('''from pathlib import Path
import yaml
from cafe_autonomy.dynamic_policy import DynamicPolicy,obstacle_samples

def cfg():return yaml.safe_load((Path(__file__).resolve().parents[2]/'config/integration/runtime_limits.yaml').read_text())['dynamic_obstacles']

def engine(points,label='unclassified_object',moving=False):
    p=DynamicPolicy(cfg())
    p.tracks.observe([(.8,.575,.24,label,None,points)],0.,'LiDAR_FOREGROUND')
    tr=next(iter(p.tracks.items.values()));tr.stopped_since=0. if not moving else None;tr.moving=moving
    return p,tr

def test_observed_chair_face_does_not_expand_into_clear_parallel_lane():
    p,tr=engine([(.6,.575),(.8,.575),(1.,.575)])
    r=p.update(2.,(0.,0.,0.),.25,[(0.,0.),(2.,0.)],3.,True)
    assert not r['stop'] and not r['blocker_ids']
    assert len(obstacle_samples(tr,cfg()))==3

def test_observed_surface_on_the_route_still_stops_robot():
    p,_=engine([(.6,.1),(.8,.1),(1.,.1)])
    r=p.update(2.,(0.,0.,0.),.25,[(0.,0.),(2.,0.)],.5,True)
    assert r['stop'] and r['hold_navigation']

def test_people_and_moving_objects_keep_full_body_envelope():
    for label,moving in [('person',False),('unclassified_object',True),('robot',False)]:
        p,tr=engine([(.6,.575),(1.,.575)],label,moving)
        assert obstacle_samples(tr,cfg())==[(tr.x,tr.y,tr.radius)]
''',encoding='utf-8')
print('Stationary observed-surface geometry and three safety regressions added')
