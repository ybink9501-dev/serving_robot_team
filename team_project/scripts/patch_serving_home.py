from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
path = root / 'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py'
text = path.read_text(encoding='utf-8')
old = """                already.append(command);self.state='COMPLETED';self.emit('MISSION_SIGNAL_COMPLETE',command=command)
"""
new = """                already.append(command)
                if self.mode=='KITCHEN_PICKUP':
                    self.start_goal(self.robot+'_HOME','RETURNING_HOME')
                    self.emit('HANDOVER_CONFIRMED_RETURNING_HOME',command=command)
                else:
                    self.state='COMPLETED';self.emit('MISSION_SIGNAL_COMPLETE',command=command)
"""
assert old in text
path.write_text(text.replace(old,new), encoding='utf-8', newline='\n')
(root / 'tests/integration/test_serving_home_transition.py').write_text('''"""Full serving ends at HOME; direct table movement remains a separate mode."""
import json
from types import SimpleNamespace
from std_msgs.msg import String
from cafe_autonomy.mission import Mission


def mission(mode):
    calls = []
    m = SimpleNamespace(request_id='order', confirmed_signals={}, mode=mode,
                        state='WAIT_HANDOVER', robot='robot_01', xy_tolerance=.1,
                        yaw_tolerance=.25, table='table_03',
                        pose_error=lambda: (.02,.02,(1.,1.,0.)),
                        emit=lambda *args, **kwargs: None)
    def start(name, state):
        calls.append((name,state))
        m.state=state
    m.start_goal=start
    return m, calls


def confirm(m):
    Mission.confirm(m, String(data=json.dumps({'command':'COMPLETE','request_id':'order'})))


def test_full_serving_returns_home_before_completed():
    m, calls = mission('KITCHEN_PICKUP')
    confirm(m)
    assert m.state == 'RETURNING_HOME'
    assert calls == [('robot_01_HOME','RETURNING_HOME')]
    confirm(m)
    assert len(calls) == 1


def test_direct_table_command_completes_at_table():
    m, calls = mission('DELIVER_DIRECT')
    confirm(m)
    assert m.state == 'COMPLETED'
    assert calls == []
''', encoding='utf-8', newline='\n')
trial = root / 'scripts/trial_serving.py'
text = trial.read_text(encoding='utf-8')
text = text.replace('Success requires supervisor COMPLETED after handover, never merely accepting a request.\nHOME is a separate GO_HOME mission; verify it with trial_go_home.py.',
                    'KITCHEN_PICKUP requires COMPLETED after HOME; DELIVER_DIRECT ends after handover.\nGO_HOME can also be verified independently with trial_go_home.py.')
trial.write_text(text,encoding='utf-8',newline='\n')
print('Full kitchen serving now returns HOME after confirmed handover.')
