from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_people.py';s=p.read_text(encoding='utf-8')
s=s.replace("        self.timeout=self.declare_parameter('timeout_s',3.0).value", "        self.timeout=self.declare_parameter('timeout_s',3.0).value\n        self.confidence=float(self.declare_parameter('confidence',.65).value)\n        if not 0.<self.confidence<1.:raise ValueError('Invalid detector confidence')")
s=s.replace('classes=[0],conf=.4,','classes=[0],conf=self.confidence,')
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py';s=p.read_text(encoding='utf-8')
a=s.index('        # Keep a healthy NavigateToPose UUID during intentional safety waits.');b=s.index('        if not self.hold and self.paused_nav',a)
s=s[:a]+'''        # Fleet-controlled waits can outlast the Nav2 progress checker. Pause
        # their action explicitly, preserving the task and destination. Short
        # dynamic observation waits retain their action until a detour switch.
        if (self.traffic_hold and self.goal_handle and not self.goal_pending
                and not self.fine and not self.cancel_requested
                and not any((self.pause_pending,self.yield_pending,self.precision_pending,self.recovery_switch_pending))):
            self.pause_pending=True;self.goal_handle.cancel_goal_async()
            self.emit('FLEET_NAV_PAUSE_REQUEST')
'''+s[b:]
s=s.replace("            h.get_result_async().add_done_callback(lambda f,s=seq:self.goal_result(f,s))", "            h.get_result_async().add_done_callback(lambda f,s=seq:self.goal_result(f,s))\n            self._apply_hold()")
s=s.replace("            if status==GoalStatus.STATUS_CANCELED:\n                self.paused_nav=True;self.emit('TRAFFIC_NAV_PAUSED');return", "            if status==GoalStatus.STATUS_CANCELED:\n                self.paused_nav=True;self.emit('TRAFFIC_NAV_PAUSED')\n                if not self.yield_pending:return\n                self.paused_nav=False")
# Acknowledged cancel should flow to the pending YIELD handler, not fail.
s=s.replace("            if status!=GoalStatus.STATUS_SUCCEEDED:self.fail('TRAFFIC_PAUSE_FAILED'", "            if status not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_CANCELED):self.fail('TRAFFIC_PAUSE_FAILED'")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_fleet_nav_pause.py'
p.write_text('''from types import SimpleNamespace as NS
from cafe_autonomy.mission import Mission

def fixture():
    events=[];calls=[]
    m=NS(traffic_hold=True,dynamic_hold=False,goal_handle=NS(cancel_goal_async=lambda:calls.append('cancel')),
         goal_pending=False,fine=False,cancel_requested=False,pause_pending=False,yield_pending=False,
         precision_pending=False,recovery_switch_pending=False,paused_nav=False,emit=lambda *a:events.append(a))
    return m,calls,events

def test_fleet_wait_cancels_once_and_retains_destination():
    m,c,e=fixture();m.target=(1.,2.,0.);m.request_id='same'
    Mission._apply_hold(m);Mission._apply_hold(m)
    assert c==['cancel'] and m.pause_pending and m.hold
    assert m.target==(1.,2.,0.) and m.request_id=='same'

def test_dynamic_observation_keeps_action_and_pending_switch_is_not_overridden():
    m,c,e=fixture();m.traffic_hold=False;m.dynamic_hold=True
    Mission._apply_hold(m);assert not c
    m.traffic_hold=True;m.yield_pending=True
    Mission._apply_hold(m);assert not c

def test_hold_after_goal_acceptance_is_not_lost():
    m,c,e=fixture();m.goal_pending=True
    Mission._apply_hold(m);assert not c
    m.goal_pending=False;Mission._apply_hold(m);assert c==['cancel']
''',encoding='utf-8',newline='\n')
# Fresh isolated encounter history after this correction.
p=root/'config/integration/sites/validation_meeting.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_meeting_clearance','site_id: validation_meeting_final')
p.write_text(s,encoding='utf-8',newline='\n')
