from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py';s=p.read_text(encoding='utf-8')+'''

def passed_blocking_position(position, winner_start, blocker_start, clearance):
    """Outside a zone before entry is not evidence of a completed passage.

    Require progress past the original blocker along the approach direction.
    The caller also checks current zone occupancy and destination clearance.
    """
    if position is None or winner_start is None or blocker_start is None:return False
    values=(*position[:2],*winner_start[:2],*blocker_start[:2],clearance)
    if not all(math.isfinite(v) for v in values):return False
    dx=blocker_start[0]-winner_start[0];dy=blocker_start[1]-winner_start[1]
    length=math.hypot(dx,dy)
    if length<1e-6:return False
    progress=((position[0]-blocker_start[0])*dx+(position[1]-blocker_start[1])*dy)/length
    return progress>=clearance
''';p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('choose_yield, yield_goal_clear','choose_yield, yield_goal_clear, passed_blocking_position')
s=s.replace("'blocked_goal':self.status[loser].get('target_pose'),", "'blocked_goal':self.status[loser].get('target_pose'),\n                       'winner_start':probe['robot_poses'][winner],\n                       'blocker_start':probe['robot_poses'][loser],")
s=s.replace("                if not occupied and goal_clear and safe:\n", """                winner_status=self.status[winner]
                winner_arrived=(winner_status.get('state') in ('WAIT_LOAD','WAIT_HANDOVER','WAIT_COLLECTION','COMPLETED')
                    and winner_status.get('goal_execution_verified_idle') is True
                    and winner_status.get('confirmation_pose_valid') is True)
                passage_clear=winner_arrived or passed_blocking_position(current_map_poses.get(winner),
                    self.recovery.get('winner_start'),self.recovery.get('blocker_start'),
                    self.limits['fleet']['robot_separation_m'])
                if not occupied and goal_clear and safe and passage_clear:
""")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_yield_passage_gate.py';p.write_text('''from cafe_autonomy.yield_policy import passed_blocking_position

def test_observed_outside_boundary_before_entry_is_not_completed_passage():
    start=(5.659595,1.998401);blocker=(2.432738,1.992588)
    assert not passed_blocking_position(start,start,blocker,.9)
    assert not passed_blocking_position((5.66,2.),start,blocker,.9)
    assert not passed_blocking_position((2.35,2.),start,blocker,.9)
    assert passed_blocking_position((1.50,2.),start,blocker,.9)

def test_sideways_or_away_motion_and_missing_pose_cannot_release_waiter():
    a=(5.6,2.);b=(2.4,2.)
    assert not passed_blocking_position((5.6,0.),a,b,.9)
    assert not passed_blocking_position((7.,2.),a,b,.9)
    assert not passed_blocking_position(None,a,b,.9)
    assert not passed_blocking_position((1.,2.),a,a,.9)
''',encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_meeting.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_meeting_final','site_id: validation_meeting_passage');p.write_text(s,encoding='utf-8',newline='\n')
