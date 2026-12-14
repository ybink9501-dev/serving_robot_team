from pathlib import Path

root=Path('F:/ROS2/serving_robot_team/team_project')
path=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/mission.py'
text=path.read_text(encoding='utf-8')
text=text.replace('self.health_pending=set();self.create_timer(1.0,self.check_health)',
                  'self.health_pending={};self.create_timer(1.0,self.check_health)')
old='''        for name,client in self.health_clients.items():
            if name in self.health_pending or not client.service_is_ready():continue
            self.health_pending.add(name)
            def done(f,name=name):
                self.health_pending.discard(name)
                try:self.nav_states[name]=(f.result().current_state.id,time.monotonic())
                except Exception:self.nav_states.pop(name,None)
            client.call_async(GetState.Request()).add_done_callback(done)
'''
new='''        now=time.monotonic()
        for name,client in self.health_clients.items():
            pending=self.health_pending.get(name)
            if pending is not None:
                future,sent=pending
                if now-sent<2.0:continue
                self.health_pending.pop(name,None)
                client.remove_pending_request(future)
                future.cancel()
            if not client.service_is_ready():continue
            future=client.call_async(GetState.Request())
            self.health_pending[name]=(future,now)
            def done(f,name=name):
                current=self.health_pending.get(name)
                if current is None or current[0] is not f:return
                self.health_pending.pop(name,None)
                if f.cancelled():return
                try:self.nav_states[name]=(f.result().current_state.id,time.monotonic())
                except Exception:self.nav_states.pop(name,None)
            future.add_done_callback(done)
'''
assert old in text
path.write_text(text.replace(old,new),encoding='utf-8',newline='\n')
(root/'tests/integration/test_lifecycle_health_retry.py').write_text('''"""A lost lifecycle response must not permanently suppress readiness checks."""
from concurrent.futures import Future
from types import SimpleNamespace
import cafe_autonomy.mission as module
from cafe_autonomy.mission import Mission


class Client:
    def __init__(self):
        self.requests=[]
        self.removed=[]
    def service_is_ready(self):return True
    def call_async(self,request):
        future=Future()
        self.requests.append(future)
        return future
    def remove_pending_request(self,future):self.removed.append(future)


def test_lost_response_is_cancelled_and_retried(monkeypatch):
    clock=[0.]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    client=Client()
    mission=SimpleNamespace(health_clients={'controller_server':client},health_pending={},nav_states={})
    Mission.check_health(mission)
    first=client.requests[0]
    clock[0]=1.
    Mission.check_health(mission)
    assert len(client.requests)==1
    clock[0]=3.
    Mission.check_health(mission)
    assert first.cancelled() and client.removed==[first]
    assert len(client.requests)==2
    assert not mission.nav_states
    client.requests[-1].set_result(SimpleNamespace(current_state=SimpleNamespace(id=3)))
    assert mission.nav_states['controller_server']==(3,3.)
    assert not mission.health_pending
''',encoding='utf-8',newline='\n')
print('Lifecycle health checks now retry lost service responses.')
