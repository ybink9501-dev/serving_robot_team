from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/safety.py';s=p.read_text(encoding='utf-8')
s=s.replace('        self.fine=False;self.hold=True;self.people=[];self.xy=None', '        self.fine=False;self.hold=True;self.people=[];self.xy=None\n        self.pending_scan=None;self.scan_input_age=None;self.future_scan_count=0;self.accepted_scan_count=0')
a=s.index('    def on_scan(self,msg):');b=s.index('    def on_odom(self,msg):',a)
s=s[:a]+'''    def on_scan(self,msg):
        age=(self.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))*1e-9
        self.scan_input_age=age
        if age<0.:self.future_scan_count+=1
        self.pending_scan=(msg,time.monotonic())
        Safety.validate_pending_scan(self)
    def validate_pending_scan(self):
        pending=self.pending_scan
        if pending is None:return
        msg,received=pending;wall_age=time.monotonic()-received
        age=(self.get_clock().now().nanoseconds-(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))*1e-9
        valid=(msg.header.frame_id==self.robot+'/laser_link' and bool(msg.ranges)
               and msg.range_max>msg.range_min
               and any(math.isfinite(v) and msg.range_min<=v<=msg.range_max for v in msg.ranges))
        if not valid or wall_age>=self.safe_cfg['scan_timeout_s'] or age>=self.safe_cfg['scan_timeout_s']:
            self.pending_scan=None;return
        if age<0.:return  # /clock may follow the scan; do not accept future data.
        self.scan_stamp=received  # Rechecking never extends wall-clock freshness.
        self.accepted_scan_count+=1;self.pending_scan=None
'''+s[b:]
s=s.replace('    def tick(self):\n        now=time.monotonic();', '    def tick(self):\n        Safety.validate_pending_scan(self)\n        now=time.monotonic();')
s=s.replace("message={'robot_id':self.robot,'sensor_fresh':fresh,", "message={'robot_id':self.robot,'sensor_fresh':fresh,'scan_input_age_s':self.scan_input_age,'future_scan_count':self.future_scan_count,'accepted_scan_count':self.accepted_scan_count,")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_safety_scan_order.py';p.write_text('''from types import SimpleNamespace as NS
import cafe_autonomy.safety as module
from cafe_autonomy.safety import Safety

def fixture(monkeypatch):
    clocks={'wall':10.,'ros':.999}
    monkeypatch.setattr(module.time,'monotonic',lambda:clocks['wall'])
    m=NS(robot='robot_02',safe_cfg={'scan_timeout_s':.5},scan_stamp=0.,pending_scan=None,scan_input_age=None,future_scan_count=0,accepted_scan_count=0,
         get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(clocks['ros']*1e9))))
    msg=NS(header=NS(frame_id='robot_02/laser_link',stamp=NS(sec=1,nanosec=0)),ranges=[1.],range_min=.1,range_max=12.)
    return m,msg,clocks

def test_future_scan_waits_for_clock_without_weakening_freshness(monkeypatch):
    m,msg,c=fixture(monkeypatch);Safety.on_scan(m,msg)
    assert m.scan_stamp==0. and m.future_scan_count==1
    c.update(ros=1.01,wall=10.02);Safety.validate_pending_scan(m)
    assert m.scan_stamp==10. and m.accepted_scan_count==1
    c['wall']=10.3;Safety.validate_pending_scan(m);assert m.scan_stamp==10.

def test_late_clock_and_invalid_scan_never_refresh_gate(monkeypatch):
    m,msg,c=fixture(monkeypatch);Safety.on_scan(m,msg)
    c.update(ros=1.1,wall=10.6);Safety.validate_pending_scan(m);assert m.scan_stamp==0.
    c.update(ros=1.7,wall=11.);Safety.on_scan(m,msg);assert m.scan_stamp==0.
    msg.header.frame_id='other';c['ros']=1.1;Safety.on_scan(m,msg);assert m.scan_stamp==0.
''',encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_priority_tie.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_priority_tie','site_id: validation_priority_tie_checked');p.write_text(s,encoding='utf-8',newline='\n')
