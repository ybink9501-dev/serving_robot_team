from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/corridor_priority.py';s=p.read_text(encoding='utf-8')+'''

def reservation_intents(poses,goals,paths,contexts,expected,route_times,now):
    """Plan absence may be caused by the other robot at the entrance.

    Goal intent permits arbitration, never velocity or unverified path execution.
    A valid current Nav2 route always takes precedence, including a bypass route.
    """
    routes={};sources={}
    for robot,position in poses.items():
        goal=goals.get(robot)
        if not goal:continue
        if contexts.get(robot)==expected.get(robot) and len(paths.get(robot,[]))>=2:
            routes[robot]=paths[robot]
            sources[robot]='NAV2_PATH' if now-route_times.get(robot,-1e9)<2. else 'SAME_GOAL_PATH_INTENT'
        else:
            routes[robot]=[tuple(position[:2]),tuple(goal[:2])];sources[robot]='GOAL_INTENT_ONLY'
    return routes,sources
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('forward_entry_observed, priority_yield_options','forward_entry_observed, priority_yield_options, reservation_intents')
s=s.replace("active=all(self.status[r].get('state') in ('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME')", "active=all(self.status[r].get('state') in ('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME','RECOVERY_WAIT')")
s=s.replace('        early_zones=[];early_priority=None',"        intent_routes,intent_sources=reservation_intents(current_map_poses,goals,self.route_paths,self.route_context,\n            {r:(self.status[r].get('request_id'),tuple(goals[r] or ())) for r in ROBOT_IDS},self.route_wall,now)\n        early_zones=[];early_priority=None")
s=s.replace("<=self.limits['dynamic_obstacles']['recognition_m']\n                and all(now-self.route_wall.get(r,-1e9)<2. and self.route_context.get(r)==(self.status[r].get('request_id'),tuple(goals[r])) for r in ROBOT_IDS)):","<=self.limits['dynamic_obstacles']['recognition_m']):")
s=s.replace('opposed_corridor_paths(current_map_poses,goals,self.route_paths,','opposed_corridor_paths(current_map_poses,goals,intent_routes,')
s=s.replace("                winner=early_priority['winner'];name=early_priority['zone']", "                early_priority['route_sources']=dict(intent_sources)\n                winner=early_priority['winner'];name=early_priority['zone']")
s=s.replace('path=self.route_paths.get(winner,[])','path=intent_routes.get(winner,[])')
s=s.replace("self.status[r].get('state') in ('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME'):","self.status[r].get('state') in ('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME','RECOVERY_WAIT'):")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py';s=p.read_text(encoding='utf-8')
s=s.replace("and statuses[r].get('nav_paused') is True\n        and statuses[r].get('goal_execution_verified_idle') is True", "and (statuses[r].get('nav_paused') is True or statuses[r].get('state')=='RECOVERY_WAIT')\n        and statuses[r].get('goal_execution_verified_idle') is True")
s=s.replace("('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME')\n        for r,rid in request_ids.items())", "('GOING_PICKUP','GOING_TABLE','GOING_DIRECT','GOING_KITCHEN','RETURNING_HOME','RECOVERY_WAIT')\n        for r,rid in request_ids.items())")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py';s=p.read_text(encoding='utf-8')
s=s.replace("                if self.paused_nav:\n                    self.yield_saved=(self.target_name,self.state,self.target);self.paused_nav=False", "                if (self.paused_nav or self.state=='RECOVERY_WAIT') and self.goal_confirmed_inactive and not self.goal_pending and not self.goal_handle:\n                    saved_state=self.recovery_phase if self.state=='RECOVERY_WAIT' else self.state\n                    self.yield_saved=(self.target_name,saved_state,self.target);self.paused_nav=False")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_corridor_arrival_priority.py';s=p.read_text(encoding='utf-8')+'''

def test_blocked_path_can_arbitrate_goal_intent_but_valid_bypass_is_preserved():
    from cafe_autonomy.corridor_priority import reservation_intents
    p={'robot_01':(-2.,0.),'robot_02':(2.,0.)};g={'robot_01':(3.,0.),'robot_02':(-3.,0.)}
    expected={r:(r,g[r]) for r in p}
    paths={'robot_01':[(-2.,2.),(3.,2.)]};contexts={'robot_01':expected['robot_01']}
    routes,sources=reservation_intents(p,g,paths,contexts,expected,{'robot_01':1.},1.5)
    assert routes['robot_01']==paths['robot_01'] and sources['robot_01']=='NAV2_PATH'
    assert routes['robot_02']==[p['robot_02'],g['robot_02']] and sources['robot_02']=='GOAL_INTENT_ONLY'
    contexts['robot_01']=('old-map-or-task',g['robot_01'])
    routes,sources=reservation_intents(p,g,paths,contexts,expected,{'robot_01':1.},1.5)
    assert sources['robot_01']=='GOAL_INTENT_ONLY'

def test_recovery_wait_is_eligible_only_after_goal_inactivity_is_confirmed():
    from cafe_autonomy.yield_policy import preentry_pause_acknowledged
    ids={'robot_01':'one','robot_02':'two'}
    states={r:dict(request_id=rid,state='RECOVERY_WAIT',nav_paused=False,goal_execution_verified_idle=True) for r,rid in ids.items()}
    assert preentry_pause_acknowledged(states,ids)
    states['robot_01']['goal_execution_verified_idle']=False
    assert not preentry_pause_acknowledged(states,ids)
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_priority_auto.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_priority_auto','site_id: validation_priority_auto_intent');p.write_text(s,encoding='utf-8',newline='\n')
