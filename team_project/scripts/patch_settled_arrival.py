from pathlib import Path

root=Path('F:/ROS2/serving_robot_team/team_project')
path=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py'
text=path.read_text(encoding='utf-8')
old="""        if self.hold:self.fine_since=time.monotonic();self.fine_pub.publish(Twist());return
        if time.monotonic()-self.fine_since > self.fine_timeout:
"""
new="""        if self.hold:self.fine_since=time.monotonic()
        if not self.hold and time.monotonic()-self.fine_since > self.fine_timeout:
"""
assert old in text
text=text.replace(old,new)
old="""        if self.fine_aligning and d<=self.xy_tolerance and abs(eyaw)<=self.limits['arrival']['control_yaw_target_rad']:
"""
new="""        # A safety hold must never authorize motion, but it need not prevent
        # proving an already settled arrival. Stale sensors or actual contact
        # still withhold completion, as does an unreconciled Nav2 goal.
        settled_allowed = not self.hold or (
            self.dynamic_report.get('sensor_fresh') is True
            and not self.dynamic_report.get('contact_latched', False)
            and not self.dynamic_report.get('contact_active', False)
            and self.goal_confirmed_inactive
        )
        if settled_allowed and self.fine_aligning and d<=self.xy_tolerance and abs(eyaw)<=self.limits['arrival']['control_yaw_target_rad']:
"""
assert old in text
path.write_text(text.replace(old,new),encoding='utf-8',newline='\n')
(root/'tests/integration/test_settled_safety_hold.py').write_text('''"""Settled arrival may complete during a fresh non-contact safety hold."""
from types import SimpleNamespace
from rclpy.time import Time
from cafe_autonomy.mission import Mission


def run(*, fresh=True, contact=False, pose=(.02,0.,0.), inactive=True):
    commands=[]; arrivals=[]
    m=SimpleNamespace(
        hold=True, fine_since=0., fine_timeout=120., target=(0.,0.,0.),
        robot_pose=lambda:pose, fine_control_xy_target=.04, xy_tolerance=.1,
        fine_aligning=False, arrival_settle_since=9., goal_confirmed_inactive=inactive,
        dynamic_report={'sensor_fresh':fresh,'contact_latched':contact},
        limits={'arrival':{'control_yaw_target_rad':.18,'settle_linear_mps':.015,
                           'settle_angular_rps':.05,'settle_s':.5}},
        fine_pub=SimpleNamespace(publish=commands.append),
        odom=SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=0.),angular=SimpleNamespace(z=0.)))),
        get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=10.)),
        arrived=arrivals.append,
    )
    Mission.fine_step(m)
    assert commands and all(cmd.linear.x==0. and cmd.angular.z==0. for cmd in commands)
    return arrivals


def test_fresh_noncontact_hold_can_confirm_stationary_arrival():
    assert run()


def test_stale_contact_or_unreconciled_goal_cannot_confirm_arrival():
    assert not run(fresh=False)
    assert not run(contact=True)
    assert not run(inactive=False)


def test_hold_outside_goal_never_commands_motion_or_finishes():
    assert not run(pose=(.4,0.,0.))
''',encoding='utf-8',newline='\n')
print('Separated settled-arrival proof from permission to move during a hold.')
