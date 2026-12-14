from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py';s=p.read_text(encoding='utf-8')+'''

def reservation_setup_pending(probe,recovery,statuses):
    if probe and probe.get('proactive'):return True
    return bool(recovery and recovery.get('proactive') and statuses.get(recovery['loser'],{}).get('state') not in ('YIELDING','YIELD_WAIT'))

def preentry_pause_acknowledged(statuses,request_ids):
    return bool(request_ids) and all(
        statuses.get(r,{}).get('request_id')==rid
        and statuses[r].get('nav_paused') is True
        and statuses[r].get('goal_execution_verified_idle') is True
        and statuses[r].get('state') in ('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME')
        for r,rid in request_ids.items())
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('reserved_winner_clear, in_rectangle','reserved_winner_clear, in_rectangle, reservation_setup_pending, preentry_pause_acknowledged')
s=s.replace('        self.route_paths={};self.route_wall={}', '        self.route_paths={};self.route_wall={};self.preentry_retry_after=0.')
s=s.replace("'proactive':proactive,'reserved_zones':list(reserved_zones or []),", "'proactive':proactive,'reserved_zones':list(reserved_zones or []),'awaiting_pause':proactive,'request_ids':{r:self.status[r].get('request_id') for r in ROBOT_IDS} if proactive else {},")
s=s.replace("        for robot in ROBOT_IDS:self._next_yield_candidate(generation,robot)\n        probe['dispatching']=False", "        if not proactive:\n            for robot in ROBOT_IDS:self._next_yield_candidate(generation,robot)\n        probe['dispatching']=False")
s=s.replace("        if probe['pending']==0:self._finish_yield_probe()", "        if probe['pending']==0 and not probe['awaiting_pause']:self._finish_yield_probe()")
needle="        if self.yield_probe and now-self.yield_probe['started']>self.yield_probe.get('deadline_s'"
at=s.index(needle)
s=s[:at]+'''        if self.yield_probe and self.yield_probe.get('awaiting_pause'):
            probe=self.yield_probe
            if preentry_pause_acknowledged(self.status,probe['request_ids']):
                probe['awaiting_pause']=False;probe['dispatching']=True
                self.record('PREENTRY_PAUSE_ACK',{'request_ids':probe['request_ids']})
                for robot in ROBOT_IDS:self._next_yield_candidate(probe['generation'],robot)
                probe['dispatching']=False
                if self.yield_probe is probe and probe['pending']==0:self._finish_yield_probe()
            elif now-probe['started']>5.:
                self.record('PREENTRY_PAUSE_TIMEOUT',{'request_ids':probe['request_ids']})
                self.yield_probe=None;self.yield_attempted.clear();self.preentry_retry_after=now+5.
'''+s[at:]
s=s.replace("if (self.preentry_zones and active and self.recovery", "if (self.preentry_zones and now>=self.preentry_retry_after and active and self.recovery")
s=s.replace("        if early_zones:traffic_conflict.update(ROBOT_IDS)","        if early_zones or reservation_setup_pending(self.yield_probe,self.recovery,self.status):traffic_conflict.update(ROBOT_IDS)")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py';s=p.read_text(encoding='utf-8').replace("'dynamic_hold':self.dynamic_hold,'dynamic_stage':", "'nav_paused':self.paused_nav,'dynamic_hold':self.dynamic_hold,'dynamic_stage':");p.write_text(s,encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_preentry.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_preentry','site_id: validation_preentry_ack');p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_preentry_corridors.py';s=p.read_text(encoding='utf-8')+'''

def test_setup_hold_persists_across_path_query_and_yield_acknowledgement():
    from cafe_autonomy.yield_policy import reservation_setup_pending
    assert reservation_setup_pending({'proactive':True},None,{})
    recovery={'proactive':True,'loser':'robot_02'}
    assert reservation_setup_pending(None,recovery,{'robot_02':{'state':'GOING_DIRECT'}})
    assert not reservation_setup_pending(None,recovery,{'robot_02':{'state':'YIELDING'}})
    assert not reservation_setup_pending(None,None,{})

def test_path_queries_wait_for_both_current_goal_cancellation_acknowledgements():
    from cafe_autonomy.yield_policy import preentry_pause_acknowledged
    ids={'robot_01':'one','robot_02':'two'}
    states={r:dict(request_id=rid,state='GOING_DIRECT',nav_paused=True,goal_execution_verified_idle=True) for r,rid in ids.items()}
    assert preentry_pause_acknowledged(states,ids)
    states['robot_02']['nav_paused']=False
    assert not preentry_pause_acknowledged(states,ids)
    states['robot_02']['nav_paused']=True;states['robot_02']['request_id']='old'
    assert not preentry_pause_acknowledged(states,ids)
''';p.write_text(s,encoding='utf-8',newline='\n')
