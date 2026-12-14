from pathlib import Path
import yaml

root=Path('F:/ROS2/serving_robot_team/team_project')
pkg='ros_ws/src/cafe_autonomy/cafe_autonomy/'
def write(p,s):
    target=root/p;target.parent.mkdir(parents=True,exist_ok=True)
    target.write_text(s,encoding='utf-8',newline='\n')
def edit(p,a,b):
    s=(root/p).read_text(encoding='utf-8')
    assert a in s,(p,a[:70])
    write(p,s.replace(a,b))

# Keep the idle return decision independently testable and conservative.
edit(pkg+'policy.py', '\n\n@dataclass\nclass Task:', '''

def should_return_home(*, state, mode, active, queued, ready, pose, home, tolerance):
    return (ready and state=='COMPLETED' and mode!='GO_HOME' and not active
            and not queued and pose is not None and distance(pose,home)>tolerance)


@dataclass
class Task:''')
edit(pkg+'fleet.py','ZoneArbiter, in_bounds','ZoneArbiter, in_bounds, should_return_home')
edit(pkg+'fleet.py',"""                if (r in ready and r not in self.core.active and st.get('state')=='COMPLETED'
                        and st.get('mode')!='GO_HOME' and r in current_map_poses
                        and distance(current_map_poses[r],self.home_poses[index])>self.limits['arrival']['xy_tolerance_m']):""", """                if should_return_home(state=st.get('state'),mode=st.get('mode'),
                        active=r in self.core.active,queued=bool(self.core.queue),ready=r in ready,
                        pose=current_map_poses.get(r),home=self.home_poses[index],
                        tolerance=self.limits['arrival']['xy_tolerance_m']):""")
# Queued customer work wins even if an idle return was queued one tick earlier.
edit(pkg+'policy.py', '        for rid in list(self.queue):', "        for rid in sorted(self.queue,key=lambda rid:rid.startswith('idle-home-')):")

edit('scripts/configure_runtime.py',"'robots','world_to_map','people')", "'robots','world_to_map','people','world_file')")
edit('scripts/configure_runtime.py',"        # A new site must never silently use demo furniture geometry or spawn lanes.","""        if set(overlay['robots'])!={'robot_01','robot_02'}:
            raise ValueError('Site must define both robot spawn/initial map poses')
        for pose in overlay['robots'].values():
            if not all(k in pose for k in ('x','y','yaw','map_x','map_y','map_yaw')):
                raise ValueError('Site robot pose must be complete')
        if not all(k in overlay['world_to_map'] for k in ('x','y','yaw')):
            raise ValueError('Site requires complete world_to_map transform')
        if 'config' not in overlay['people']:
            raise ValueError('Site requires explicit people config (null when disabled)')
        if not isinstance(overlay['people'].get('enabled',False),bool):
            raise ValueError('people.enabled must be boolean')
        # A new site must never silently use demo furniture geometry or spawn lanes.""")
edit('scripts/configure_runtime.py',"    if data.get('world_file'):data['world_file']=absolute(data['world_file'])", """    if data.get('world_file'):
        data['world_file']=absolute(data['world_file'])
        import xml.etree.ElementTree as ET
        world=ET.parse(data['world_file']).getroot().find('world')
        if world is None or world.get('name')!='cafe':
            raise ValueError('Current simulation adapters require SDF world name cafe')""")
edit('scripts/configure_runtime.py',"    if not float(map_data['resolution'])>0:raise ValueError('Invalid map resolution')", """    resolution=float(map_data['resolution'])
    if not math.isfinite(resolution) or resolution<=0:raise ValueError('Invalid map resolution')
    if len(map_data['origin'])!=3 or not all(math.isfinite(float(v)) for v in map_data['origin']):
        raise ValueError('Invalid map origin')""")

system=yaml.safe_load((root/'config/integration/system.yaml').read_text())
profile={k:system[k] for k in ('site_id','map_yaml','waypoints_file','zones_file','robots','world_to_map','people')}
profile['world_file']='ros_ws/src/serving_robot_gazebo/worlds/cafe.world.sdf'
profile['static_world_geometry']=False
write('config/integration/sites/demo_store.yaml', '# Occupancy-only profile: no Gazebo furniture geometry used by robot perception.\n'+yaml.safe_dump(profile,sort_keys=False))

# Personal dashboard follows the configured site's destinations as well.
edit(pkg+'fleet.py',"snapshot.update({'supervisors':self.status", "snapshot.update({'destinations':sorted(self.table_names),'supervisors':self.status")
edit('ros_ws/src/cafe_autonomy/web/dashboard.html',"let s=await api('/api/status');", "let s=await api('/api/status');if(s.destinations){let sel=document.getElementById('table'),old=sel.value;if(JSON.stringify([...sel.options].map(o=>o.value))!==JSON.stringify(s.destinations)){sel.replaceChildren(...s.destinations.map(v=>new Option(v,v)));if(s.destinations.includes(old))sel.value=old;}}")

write('tests/integration/test_site_and_mission_contract.py','''"""Cross-site and signal regressions for the personal integration only."""
import copy
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
import yaml
from std_msgs.msg import String
from cafe_autonomy.policy import FleetCore, may_confirm, next_after_nav, should_return_home
from cafe_autonomy.waypoints import read_waypoints, table_destinations, choose_waypoint
from cafe_autonomy.mission import Mission
from cafe_autonomy.dynamic_obstacles import DynamicObstacles

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('configure_runtime_site',ROOT/'scripts/configure_runtime.py')
config=importlib.util.module_from_spec(spec);spec.loader.exec_module(config)


def test_collection_has_distinct_wait_state_and_matching_signal():
    assert next_after_nav('GOING_DIRECT','TABLE_COLLECT')=='WAIT_COLLECTION'
    assert may_confirm('COLLECTED','WAIT_COLLECTION','TABLE_COLLECT')
    assert not may_confirm('COLLECTED','WAIT_HANDOVER','TABLE_COLLECT')
    assert not may_confirm('COMPLETE','WAIT_COLLECTION','TABLE_COLLECT')
    events=[]
    m=SimpleNamespace(request_id='collect-1',confirmed_signals={},mode='TABLE_COLLECT',
        state='WAIT_COLLECTION',xy_tolerance=.1,yaw_tolerance=.25,
        pose_error=lambda:(.08,.01,(0.,0.,0.)),emit=lambda *a,**kw:events.append(a))
    Mission.confirm(m,String(data=json.dumps({'request_id':'other','command':'COLLECTED'})))
    assert m.state=='WAIT_COLLECTION'
    Mission.confirm(m,String(data=json.dumps({'request_id':'collect-1','command':'COLLECTED'})))
    assert m.state=='COMPLETED'
    assert m.confirmed_signals=={'collect-1':['COLLECTED']}


def test_idle_home_requires_empty_queue_and_healthy_completed_robot():
    args=dict(state='COMPLETED',mode='DELIVER_DIRECT',active=False,queued=False,
              ready=True,pose=(1.,1.),home=(0.,0.),tolerance=.1)
    assert should_return_home(**args)
    for change in [dict(queued=True),dict(active=True),dict(ready=False),dict(mode='GO_HOME'),
                   dict(state='WAIT_LOAD'),dict(state='ERROR'),dict(pose=None),dict(pose=(.05,0.))]:
        assert not should_return_home(**(args|change))
    core=FleetCore()
    core.submit('idle-home-123',None,'robot_01','GO_HOME')
    core.submit('customer','table_20','robot_01','DELIVER_DIRECT')
    assert core.dispatch_next({'robot_01'}).request_id=='customer'


def test_new_map_destination_names_and_rotated_table_approach(tmp_path):
    p=tmp_path/'points.yaml'
    p.write_text(yaml.safe_dump({'destinations':{'table_20':{'approaches':{
        'west':{'x':2.,'y':3.,'yaw':0.}}},'kitchen':{'x':0.,'y':1.,'yaw':0.},
        'robot_01_HOME':{'x':0.,'y':0.,'yaw':0.}}}))
    poses=read_waypoints(p)
    assert table_destinations(poses)=={'table_20'}
    assert choose_waypoint(poses,'table_20',(1.,3.))['yaw']==0.
    p.write_text(yaml.safe_dump({'destinations':{'table_20':{'approaches':{
        'bad':{'x':float('nan'),'y':0.,'yaw':0.}}}}}))
    with pytest.raises(ValueError):read_waypoints(p)


def test_occupancy_only_classification_does_not_need_world_shapes():
    # One known wall cell and one free cell: map alone distinguishes foreground.
    m=SimpleNamespace(map_meta=SimpleNamespace(origin=SimpleNamespace(
        position=SimpleNamespace(x=0.,y=0.),orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)),
        resolution=1.,width=2,height=1),distance_field=np.array([[0.,1.]]),
        cfg={'static_match_margin_m':.15},static_shapes=[])
    assert DynamicObstacles.static_points(m,np.array([.2,1.2]),np.array([.2,.2])).tolist()==[True,False]
    assert m.static_alignment=={'accepted':False}


def test_site_overlay_isolated_and_rejects_demo_fallback(tmp_path):
    # A second tiny site uses a different map origin, names and people routes.
    import shutil
    shutil.copytree(ROOT/'config/integration',tmp_path/'config/integration')
    (tmp_path/'scripts').mkdir()
    shutil.copytree(ROOT/'ros_ws/src/cafe_autonomy/cafe_autonomy',
                    tmp_path/'ros_ws/src/cafe_autonomy/cafe_autonomy',ignore=shutil.ignore_patterns('__pycache__'))
    (tmp_path/'map.pgm').write_bytes(b'P5\\n2 2\\n255\\n'+bytes([254]*4))
    (tmp_path/'map.yaml').write_text(yaml.safe_dump(dict(image='map.pgm',resolution=.1,origin=[10.,-2.,.5])))
    pts={'kitchen':{'x':10.1,'y':-1.9,'yaw':0.},'table_20':{'x':10.15,'y':-1.85,'yaw':.5}}
    for r in ('robot_01','robot_02'):pts[r+'_HOME']={'x':10.1,'y':-1.9,'yaw':0.}
    (tmp_path/'points.yaml').write_text(yaml.safe_dump({'destinations':pts}))
    (tmp_path/'zones.yaml').write_text('zones: {}\\n')
    (tmp_path/'world.sdf').write_text('<sdf version="1.9"><world name="cafe"/></sdf>')
    overlay=dict(site_id='second',map_yaml='map.yaml',waypoints_file='points.yaml',zones_file='zones.yaml',
        world_file='world.sdf',robots={r:dict(x=0.,y=0.,yaw=0.,map_x=10.1,map_y=-1.9,map_yaw=0.)
        for r in ('robot_01','robot_02')},world_to_map=dict(x=10.,y=-2.,yaw=.5),people=dict(enabled=False,config=None))
    p=tmp_path/'site.yaml';p.write_text(yaml.safe_dump(overlay))
    result=yaml.safe_load(config.configure(tmp_path,p).read_text())
    assert result['static_world_geometry'] is False
    assert '/sites/second/' in result['database_path']
    assert '/sites/second/' in result['mission_state_directory']
    assert result['people']['config'] is None
    broken=copy.deepcopy(overlay);del broken['robots']['robot_02']
    p.write_text(yaml.safe_dump(broken))
    with pytest.raises(ValueError,match='both robot'):config.configure(tmp_path,p)
    p.write_text(yaml.safe_dump(overlay))
    with pytest.raises(ValueError,match='site-specific'):config.configure(tmp_path,p,people=True)
''')
# Actual class spelling comes from the existing implementation, not a new node.
p=root/pkg/'dynamic_obstacles.py'
import re
cls=re.search(r'^class (\w+)\(',p.read_text(),re.M).group(1)
if cls!='DynamicObstacles':
    edit('tests/integration/test_site_and_mission_contract.py','DynamicObstacles',cls)
with (root/'tests/integration/test_settled_safety_hold.py').open('a',encoding='utf-8') as f:
    f.write('''\n\ndef test_position_inside_ten_cm_does_not_chase_four_cm():
    assert run(pose=(.09,0.,0.))
''')

write('PERSONAL_SITE_INTEGRATION_KO.md','''# 개인 자율주행·사람 시뮬레이션 통합

## 범위
개인 `cafe_autonomy`, 개인 실행 스크립트, `config/integration`, 사람 시뮬레이터만 수정한다.
팀 `serving_robot_mapping/navigation/bringup/description/gazebo`, Backend, common 설정과 원본 지도를 수정하지 않는다.

## 기존 팀 매핑 재사용
팀 `serving_robot_bringup/launch/mapping_mode.launch.py`는 Gazebo → 로봇/브리지 → slam_toolbox → Nav2 → frontier 후보를 준비한다.
실제 자동 탐색은 팀 `serving_robot_mapping/tools/run_lidar_mapping_session.py`가 별도로 시작한다.
개인 `scripts/start_autonomy.sh --mode mapping`은 팀 slam.yaml을 읽어 robot_01 프레임/스캔으로 SLAM을 실행한다.
개인 mapping 모드에 팀 자동 탐색 도구까지 연결한 것은 아니다. 수동 스캔이나 기존 팀 탐색으로 생성한 Occupancy Map을 재사용한다.
운영은 저장한 지도 + AMCL 위치 추정을 사용한다. 지도만으로 부엌·테이블 의미가 자동 인식되지는 않는다.

## 장소별 설정
`scripts/start_autonomy.sh --headless --site config/integration/sites/demo_store.yaml --people`

`--site` YAML은 system.yaml을 덮어쓰는 개인 장소 설정이다. 경로는 team_project 기준이다.
필수: site_id, map_yaml, waypoints_file, zones_file, world_file, 두 robots의 전체 좌표,
world_to_map 전체 변환, people 설정이다. 지도·목적지·로봇 초기 위치는 모두 같은 map 프레임이어야 한다.
로봇 스폰과 사람 이동 경로는 Gazebo world 좌표다. 별도 world_to_map 변환과 혼동하지 않는다.
지도 이미지의 resolution/origin을 보존한다. 저장 지도 픽셀을 테이블 위치에 맞춰 임의 변경하지 않는다.
새 장소에서는 HOME, kitchen, 테이블 접근점(x/y/yaw), 통행 구역과 사람 보행 경로를 확인하여 등록한다.
테이블 이름은 table_01~04에 고정되지 않는다. HOME과 kitchen을 제외한 목적지가 주문 목적지다.
테이블 접근 yaw는 테이블 변에 수직이며 테이블을 향하는 방향으로 설정한다.
통행 제한 구역이 없는 장소는 zones.yaml에 `zones: {}`를 명시할 수 있다.
장소별 주문 DB·Mission 복구 파일을 분리해 이전 지도의 미완료 임무가 재개되지 않도록 한다.

새 장소는 기본적으로 Occupancy Map만 사용하여 정적 장애물을 분리한다(`static_world_geometry: false`).
기존 데모의 SDF 가구 형상을 새 지도에 자동 적용하지 않는다. 원래 system.yaml 실행은 기존 데모 설정을 유지한다.
현재 시뮬레이터 어댑터의 world 이름은 cafe가 필요하다. world 파일은 변경 가능하지만 cafe 이름을 유지해야 한다.
다른 월드 이름, 실물 로봇 브리지, 자동 테이블 인식, 미지 공간 자동 탐색의 개인 실행 통합은 후속 작업이다.

## 사람 시뮬레이션
`--people`은 기존 people.launch.py의 브리지·manager·watchdog를 같은 실행에 포함한다.
이 옵션 자체로 사람을 생성하지 않는다. 사람 생성/시작은 기존 `/person_simulator` 제어 인터페이스에서 명시적으로 요청한다.
장소별 people.config는 사람 패키지 policy.yaml 형식을 따르며 world=cafe와 검토한 lanes를 명시한다.
다른 장소에 데모 보행 경로를 그대로 사용하지 않는다. 시뮬레이터는 사람 이동을 위해 실제 위치를 사용할 수 있으나
로봇의 사람 인식·안전 제어에는 Gazebo 사람 정답 좌표를 넣지 않는다.
로봇은 실제 RGB-D/LiDAR 관측을 사용한다. 이미지·인식 확인과 안전 대응 합격은 별개다.

## 임무 규칙
request_id 중복 실행 금지, BUSY 로봇에는 새 임무 금지, Fleet 대기열과 한 로봇당 활성 임무 하나를 유지한다.
LOAD는 WAIT_LOAD, COMPLETE는 WAIT_HANDOVER, COLLECTED는 WAIT_COLLECTION에서 해당 주문에만 적용한다.
회수 확인 후의 운반 목적지는 기존 설계 증거가 추가 확인되기 전 새로 추정하여 추가하지 않는다.
위치 10cm 이내에서는 더 가까이 접근하지 않고 목적지 yaw를 정렬한다. 기존 각도 허용 범위는 변경하지 않는다.
완료 자체는 HOME을 실행하지 않는다. Fleet가 대기열이 비었고 건강한 완료 로봇이 HOME 밖에 있을 때
별도 idle-home 요청을 저장한다. 대기 중인 실제 주문은 idle-home 요청보다 먼저 배차한다.
HOME 이동이 이미 시작된 뒤 새 주문이 들어오면 현재 HOME 이동을 마친 후 배차한다(이동 중 Goal 교체 없음).

## 검증의 한계
다른 지도 설정 검사·단위 테스트 통과는 실제 다른 매장에서의 주행 성공을 뜻하지 않는다.
복도 정면 마주침 및 사람 접근 감속/정지/재개는 별도 Gazebo 시나리오로 검증해야 한다.
과거 10cm 이내 물리 정차 실험은 이전 설정의 결과이며 이번 수정의 종단 검증을 대체하지 않는다.
''')
print('Follow-up edits, regressions and scope documentation written')
