from pathlib import Path

root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
def edit(p,a,b):
    text=p.read_text(encoding='utf-8')
    if a not in text:raise RuntimeError('Expected block missing '+str(p)+': '+a[:55])
    p.write_text(text.replace(a,b),encoding='utf-8',newline='\n')

p=pkg/'dynamic_policy.py'
edit(p,"    stationary_anchor:tuple|None=None", """    stationary_anchor:tuple|None=None
    uncertainty_reason:str|None=None
    motion_reference:str|None=None

    def reset_motion(self):
        self.history.clear();self.vx=0.;self.vy=0.;self.moving=False
        self.stopped_since=None;self.low_motion_since=None;self.stationary_anchor=None""")
edit(p,"'sources':sorted(self.sources),'uncertain':self.uncertain}","'sources':sorted(self.sources),'uncertain':self.uncertain,'uncertainty_reason':self.uncertainty_reason,'motion_reference':self.motion_reference}")
edit(p,"    def observe(self,observations,now,source,motion_frame=None,motion_positions=None,motion_yaw_override=None,motion_valid=True):", "    def observe(self,observations,now,source,motion_frame=None,motion_positions=None,motion_yaw_override=None,motion_valid=True,motion_reference=None,uncertainty_reason=None):")
edit(p,"""        unused=set(self.items)
        for observation_index,(x,y,radius,label) in enumerate(observations):
            if not all(math.isfinite(v) for v in (x,y,radius)) or radius<0:continue
            choices=[key for key in unused if (label=='robot')==(self.items[key].label=='robot') and distance((x,y),(self.items[key].x,self.items[key].y))<self.cfg['association_m']]
            key=min(choices,key=lambda k:distance((x,y),(self.items[k].x,self.items[k].y))) if choices else None""", """        # Match a whole sensor batch before changing any track position.
        # Augmenting paths preserve both identities where greedy nearest-first
        # matching would orphan a track and create a persistent ghost.
        candidates={}
        for index,(x,y,radius,label) in enumerate(observations):
            if not all(math.isfinite(v) for v in (x,y,radius)) or radius<0:continue
            choices=[key for key,tr in self.items.items()
                     if (label=='robot')==(tr.label=='robot')
                     and distance((x,y),(tr.x,tr.y))<self.cfg['association_m']]
            candidates[index]=sorted(choices,key=lambda key:(distance((x,y),
                                  (self.items[key].x,self.items[key].y)),key))
        assigned={}
        def match(index,visited):
            for key in candidates[index]:
                if key in visited:continue
                visited.add(key)
                if key not in assigned or match(assigned[key],visited):
                    assigned[key]=index;return True
            return False
        for index in sorted(candidates,key=lambda i:(len(candidates[i]),i)):match(index,set())
        matches={index:key for key,index in assigned.items()}
        for observation_index,(x,y,radius,label) in enumerate(observations):
            if observation_index not in candidates:continue
            key=matches.get(observation_index)""")
edit(p,"            else:tr=self.items[key];unused.remove(key)","            else:tr=self.items[key]")
edit(p,"            tr.sources.add(source);tr.uncertain=False", "            tr.sources.add(source);tr.uncertain=False;tr.uncertainty_reason=None")
edit(p,"                tr.history.clear();tr.moving=False;tr.stopped_since=None;tr.blocked_since=None;tr.emitted.clear()", "                tr.reset_motion();tr.blocked_since=None;tr.blocked_path=[];tr.emitted.clear()")
edit(p,"            if not motion_valid:tr.uncertain=True;continue", """            reference=motion_reference or ('registered' if motion_positions is not None else 'odom' if motion_frame is not None else 'map')
            if tr.motion_reference is not None and reference!=tr.motion_reference:tr.reset_motion()
            tr.motion_reference=reference
            if not motion_valid:
                tr.reset_motion();tr.uncertain=True
                tr.uncertainty_reason=uncertainty_reason or 'MOTION_REFERENCE_UNAVAILABLE'
                continue""")
edit(p,"                else:tr.uncertain=True", "                else:tr.uncertain=True;tr.uncertainty_reason='OBSERVATION_LOST_UNCONFIRMED'")

p=pkg/'dynamic_obstacles.py'
edit(p,"ix=((dx*math.cos(a)+dy*math.sin(a))/info.resolution).astype(int)","ix=np.floor((dx*math.cos(a)+dy*math.sin(a))/info.resolution).astype(int)")
edit(p,"iy=((-dx*math.sin(a)+dy*math.cos(a))/info.resolution).astype(int)","iy=np.floor((-dx*math.sin(a)+dy*math.cos(a))/info.resolution).astype(int)")
edit(p,"        if self.scan is None or self.scan_pose is None:return False", """        if self.scan is None or self.scan_pose is None:return False
        if time.monotonic()-self.scan_wall>self.cfg['source_timeout_s']:return False
        header=getattr(self.scan,'header',None)
        if header is not None:
            stamp=header.stamp.sec+header.stamp.nanosec*1e-9
            age=self.get_clock().now().nanoseconds*1e-9-stamp
            if age<0. or age>self.cfg['source_timeout_s']:return False""")
edit(p,"""        if (math.isfinite(observed) or math.isinf(observed)) and observed>center_distance+tr.radius+self.cfg['clear_ray_margin_m']:
            return True""", """        # A gap through the centre is insufficient: the observed fan must
        # cover the old footprint and every sampled ray must see beyond it.
        required=center_distance+tr.radius+self.cfg['clear_ray_margin_m']
        if center_distance>tr.radius and self.scan.range_max>=required:
            width=math.asin(min(1.,tr.radius/center_distance))
            angles=self.scan.angle_min+np.arange(len(self.scan.ranges))*self.scan.angle_increment
            difference=np.arctan2(np.sin(angles-angle),np.cos(angles-angle))
            selected=np.abs(difference)<=width+1e-9
            distances=np.asarray(self.scan.ranges,dtype=float)[selected]
            expected=max(3,int(math.floor(2*width/abs(self.scan.angle_increment))))
            if len(distances)>=expected and np.all(distances>required):return True""")
edit(p,"motion_yaw,getattr(self,'static_alignment',{}).get('accepted',False))", "motion_yaw,getattr(self,'static_alignment',{}).get('accepted',False),motion_reference='registered_'+getattr(self,'static_alignment',{}).get('frame','world'))")

p=root/'tests/integration/test_uncertainty_regressions.py'
with p.open('a',encoding='utf-8') as f:
    f.write('''

def test_motion_reference_change_does_not_turn_coordinate_offset_into_velocity():
    tracks=Tracks(cfg())
    tracks.observe([(0.,0.,.2,'person')],0.,'RGBD_YOLO',motion_reference='registered_world')
    tracks.observe([(.1,0.,.2,'person')],.5,'RGBD_YOLO',motion_positions=[(10.,10.)],
                   motion_reference='registered_map')
    tr=next(iter(tracks.items.values()))
    assert tr.vx==0. and tr.vy==0. and not tr.moving
    assert len(tr.history)==1


def test_lost_observation_has_explicit_reason_and_is_not_deleted_without_evidence():
    tracks=Tracks(cfg())
    tracks.observe([(0.,0.,.2,'person')],0.,'RGBD_YOLO')
    tracks.age(2.,lambda _:False)
    tr=next(iter(tracks.items.values()))
    assert tr.snapshot(2.)['uncertainty_reason']=='OBSERVATION_LOST_UNCONFIRMED'
    tracks.age(3.,lambda _:True)
    assert not tracks.items


def test_clear_ray_cannot_verify_space_beyond_lidar_range():
    m=adapter_scan([math.inf]*5)
    m.scan.range_max=1.
    assert not DynamicObstacles.verified_clear(m,person())
''')
print('Six reproduced bugs fixed; motion-reference and stale-evidence guards added')
