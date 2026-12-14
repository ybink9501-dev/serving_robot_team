from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
def edit(p,a,b):
    s=p.read_text(encoding='utf-8')
    assert a in s,(p,a[:60])
    p.write_text(s.replace(a,b),encoding='utf-8',newline='\n')

p=pkg/'dynamic_policy.py'
edit(p,'    motion_reference:str|None=None','    motion_reference:str|None=None\n    entity_id:str|None=None')
edit(p,"'motion_reference':self.motion_reference}","'motion_reference':self.motion_reference,'entity_id':self.entity_id}")
edit(p,"        for index,(x,y,radius,label) in enumerate(observations):", "        for index,observation in enumerate(observations):\n            x,y,radius,label=observation[:4]\n            entity_id=observation[4] if len(observation)>4 else None")
edit(p,"""                     if (label=='robot')==(tr.label=='robot')
                     and distance((x,y),(tr.x,tr.y))<self.cfg['association_m']]""", """                     if (label=='robot')==(tr.label=='robot')
                     and (entity_id is None or tr.entity_id in (None,entity_id))
                     and ((entity_id is not None and tr.entity_id==entity_id)
                          or distance((x,y),(tr.x,tr.y))<self.cfg['association_m'])]""")
edit(p,"        for observation_index,(x,y,radius,label) in enumerate(observations):", "        for observation_index,observation in enumerate(observations):\n            x,y,radius,label=observation[:4]\n            entity_id=observation[4] if len(observation)>4 else None")
edit(p,"            else:tr=self.items[key]\n            if motion_frame", "            else:tr=self.items[key]\n            if entity_id is not None:tr.entity_id=entity_id\n            if motion_frame")

p=pkg/'dynamic_obstacles.py'
edit(p,"        t=self.tf.lookup_transform('map',frame,stamp or Time())\n        return t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)", """        t=self.tf.lookup_transform('map',frame,stamp or Time())
        if stamp is None:
            age=self.get_clock().now().nanoseconds*1e-9-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
            if abs(age)>self.cfg['source_timeout_s']:raise ValueError('Stale transform '+frame)
        result=(t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation))
        if not all(math.isfinite(v) for v in result):raise ValueError('Non-finite transform '+frame)
        return result""")
edit(p,"peer.append((p[0],p[1],self.cfg['robot_radius_m'],'robot'))", "peer.append((p[0],p[1],self.cfg['robot_radius_m'],'robot',r))")
edit(p,"""    def verified_clear(self,tr):
        if self.scan is None""", """    def verified_clear(self,tr):
        # A peer's fresh namespaced TF identifies that same robot outside its
        # old footprint, including when it left LiDAR's recognition radius.
        # Missing/stale TF never clears the track.
        entity_id=getattr(tr,'entity_id',None)
        if tr.label=='robot' and entity_id in ('robot_01','robot_02') and entity_id!=self.robot:
            try:
                current=self.pose(entity_id+'/base_footprint')
                if distance(current,(tr.x,tr.y))>2*tr.radius+self.cfg['clear_ray_margin_m']:
                    return True
            except Exception:pass
        if self.scan is None""")
edit(p,"            if len(distances)>=expected and np.all(distances>required):return True", """            fan=difference[selected]
            covered=(len(fan)>0 and np.min(fan)<=-width+abs(self.scan.angle_increment)*.5
                     and np.max(fan)>=width-abs(self.scan.angle_increment)*.5)
            if covered and len(distances)>=expected and np.all(distances>required):return True""")

p=root/'tests/integration/test_uncertainty_regressions.py'
with p.open('a',encoding='utf-8') as f:
    f.write('''

def test_peer_identity_survives_pose_correction_without_duplicate_ghost():
    tracks=Tracks(cfg())
    tracks.observe([(0.,0.,.33,'robot','robot_02')],0.,'PEER_MAP_TF')
    tracks.observe([(2.,0.,.33,'robot','robot_02')],2.,'PEER_MAP_TF')
    assert len(tracks.items)==1
    tr=next(iter(tracks.items.values()))
    assert tr.x==2. and tr.snapshot(2.)['entity_id']=='robot_02'


def test_known_peer_can_be_cleared_only_with_fresh_identity_evidence():
    tr=SimpleNamespace(x=0.,y=0.,radius=.33,label='robot',entity_id='robot_02')
    m=SimpleNamespace(robot='robot_01',cfg=cfg(),scan=None,scan_pose=None,
                      pose=lambda _: (2.,0.,0.))
    assert DynamicObstacles.verified_clear(m,tr)
    def missing(_):raise ValueError('Stale transform')
    m.pose=missing
    assert not DynamicObstacles.verified_clear(m,tr)


def test_partial_fov_cannot_prove_the_whole_old_footprint_is_clear():
    m=adapter_scan([math.inf]*5)
    m.scan.angle_min=0.
    assert not DynamicObstacles.verified_clear(m,person())
''')
print('Peer identity/freshness fixes and three regressions added')
