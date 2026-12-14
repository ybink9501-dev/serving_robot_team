from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
path = root / 'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py'
text = path.read_text(encoding='utf-8')
old = """            if task and task.mode in ('KITCHEN_PICKUP','GO_KITCHEN') and (task.state=='ASSIGNED' or self.status[r].get('state') in ('GOING_PICKUP','GOING_KITCHEN','WAIT_LOAD')):
                return True
"""
new = """            status = self.status[r]
            # A temporary Nav2 recovery does not release the pickup destination.
            # Otherwise the next robot is dispatched into the same kitchen while
            # the first is still recovering its approach there.
            recovering_pickup = status.get('state') == 'RECOVERY_WAIT' and status.get('target') == 'kitchen'
            if task and task.mode in ('KITCHEN_PICKUP','GO_KITCHEN') and (task.state=='ASSIGNED' or status.get('state') in ('GOING_PICKUP','GOING_KITCHEN','WAIT_LOAD') or recovering_pickup):
                return True
"""
assert old in text
path.write_text(text.replace(old, new), encoding='utf-8', newline='\n')
test = root / 'tests/integration/test_kitchen_recovery_reservation.py'
test.write_text('''"""Pickup recovery must retain the Fleet kitchen reservation."""
from types import SimpleNamespace

from cafe_autonomy.fleet import Fleet


def busy(state, target='kitchen', mode='KITCHEN_PICKUP', assignment='RUNNING'):
    task = SimpleNamespace(mode=mode, state=assignment)
    fleet = SimpleNamespace(
        core=SimpleNamespace(active={'robot_01': 'order'}, tasks={'order': task}),
        status={'robot_01': {'state': state, 'target': target}},
    )
    return Fleet.kitchen_busy(fleet)


def test_pickup_recovery_keeps_reservation():
    assert busy('RECOVERY_WAIT')
    assert busy('RECOVERY_WAIT', mode='GO_KITCHEN')


def test_leaving_kitchen_and_other_recovery_do_not_keep_reservation():
    assert not busy('GOING_TABLE', target='table_03')
    assert not busy('RECOVERY_WAIT', target='table_03')
    assert not busy('RECOVERY_WAIT', mode='DELIVER_DIRECT')


def test_new_assignment_reserves_before_first_status():
    assert busy('COMPLETED', target='table_03', assignment='ASSIGNED')
''', encoding='utf-8', newline='\n')
print('Retained kitchen reservation during pickup recovery.')
