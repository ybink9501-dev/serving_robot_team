from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
pkg = 'ros_ws/src/cafe_autonomy/cafe_autonomy/'

def edit(path, old, new):
    p = root / path
    s = p.read_text(encoding='utf-8')
    if old not in s:
        raise RuntimeError(f'Missing expected source: {path}: {old[:60]}')
    p.write_text(s.replace(old, new), encoding='utf-8', newline='\n')

def write(path, text):
    p = root / path
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text, encoding='utf-8', newline='\n')

# Resolve destinations from each site's existing waypoint contract.
edit(pkg+'waypoints.py', "        elif 'approaches' not in value:raise ValueError('Missing coordinates '+key)", """        elif 'approaches' not in value:raise ValueError('Missing coordinates '+key)
        if 'approaches' in value:
            if not isinstance(value['approaches'],dict) or not value['approaches']:
                raise ValueError('Missing approaches '+key)
            for approach in value['approaches'].values():
                if not isinstance(approach,dict) or not all(
                        k in approach and math.isfinite(float(approach[k])) for k in ('x','y','yaw')):
                    raise ValueError('Invalid approach '+key)""")
with (root/pkg/'waypoints.py').open('a',encoding='utf-8') as f:
    f.write("\n\ndef table_destinations(poses):\n    return {name for name in poses if name != 'kitchen' and not name.endswith('_HOME')}\n")
edit(pkg+'mission.py', 'read_waypoints, choose_waypoint', 'read_waypoints, choose_waypoint, table_destinations')
edit(pkg+'mission.py', "v.get('table') not in ('table_01','table_02','table_03','table_04')", "v.get('table') not in table_destinations(self.poses)")
edit(pkg+'mission.py', "GOAL_NAV_XY_M, ARRIVAL_DETECT_M, FINAL_PHYSICAL_M, next_after_nav)", "GOAL_NAV_XY_M, ARRIVAL_DETECT_M, FINAL_PHYSICAL_M, next_after_nav, may_confirm)")
edit(pkg+'mission.py', "elif ((command=='COMPLETE' and self.mode in ('KITCHEN_PICKUP','DELIVER_DIRECT')) or (command=='COLLECTED' and self.mode=='TABLE_COLLECT')) and self.state=='WAIT_HANDOVER':", "elif may_confirm(command,self.state,self.mode):")
edit(pkg+'mission.py', "        # Once within the 4 cm control target, finish yaw alignment while the\n        # existing 10 cm acceptance remains valid; map jitter must not reverse\n        # the turn toward the position target on every tick.\n        if d<=self.fine_control_xy_target:self.fine_aligning=True", "        # Position is accepted within 10 cm; then align to the table-facing yaw.\n        if d<=self.xy_tolerance:self.fine_aligning=True")
edit('config/integration/runtime_limits.yaml', 'control_xy_target_m: 0.04', 'control_xy_target_m: 0.1')
edit(pkg+'policy.py', "'WAIT_HANDOVER','RETURNING_HOME'", "'WAIT_HANDOVER','WAIT_COLLECTION','RETURNING_HOME'")
edit(pkg+'policy.py', "command=='COLLECTED' and state=='WAIT_HANDOVER'", "command=='COLLECTED' and state=='WAIT_COLLECTION'")
edit(pkg+'policy.py', "if state in ('GOING_TABLE','GOING_DIRECT'):return 'WAIT_HANDOVER'", "if state in ('GOING_TABLE','GOING_DIRECT'):return 'WAIT_COLLECTION' if mode=='TABLE_COLLECT' else 'WAIT_HANDOVER'")
edit(pkg+'goal_recovery.py', "'WAIT_LOAD','WAIT_HANDOVER'", "'WAIT_LOAD','WAIT_HANDOVER','WAIT_COLLECTION'")
edit('tests/integration/test_third_contract.py', "may_confirm('COLLECTED','WAIT_HANDOVER','TABLE_COLLECT')", "may_confirm('COLLECTED','WAIT_COLLECTION','TABLE_COLLECT')")

edit(pkg+'fleet.py', 'import hashlib', 'import hashlib\nimport uuid\nfrom .waypoints import read_waypoints, table_destinations')
edit(pkg+'fleet.py', "        self.declare_parameter('waypoints_file','')", "        self.declare_parameter('waypoints_file','')\n        self.auto_home_when_idle=self.declare_parameter('auto_home_when_idle',True).value")
edit(pkg+'fleet.py', "        if not zone_map:raise ValueError('Missing Fleet zones from SETUP contract')", "        if not isinstance(zone_map,dict):raise ValueError('Fleet zones must be a mapping')")
edit(pkg+'fleet.py', "        destinations=yaml.safe_load(Path(waypoint_file).read_text(encoding='utf8'))['destinations']", "        destinations=read_waypoints(waypoint_file)\n        self.table_names=table_destinations(destinations)")
edit(pkg+'fleet.py', "table not in ('table_01','table_02','table_03','table_04')", "table not in self.table_names")
edit(pkg+'fleet.py', "        snapshot=self.core.snapshot()", """        # An idle return is a separate, persisted Fleet request, never part of
        # delivery completion. Any queued customer work takes precedence.
        if self.auto_home_when_idle and not self.core.queue:
            for index,r in enumerate(ROBOT_IDS):
                st=self.status[r]
                if (r in ready and r not in self.core.active and st.get('state')=='COMPLETED'
                        and st.get('mode')!='GO_HOME' and r in current_map_poses
                        and distance(current_map_poses[r],self.home_poses[index])>self.limits['arrival']['xy_tolerance_m']):
                    self.process({'action':'SUBMIT','request_id':'idle-home-'+uuid.uuid4().hex,
                                  'robot_id':r,'mode':'GO_HOME'})
                    self.record('IDLE_HOME_QUEUED',{'robot_id':r})
        snapshot=self.core.snapshot()""")

# An occupancy map is sufficient; authored simulator geometry is an optional
# demo aid, not a requirement for a newly scanned site.
edit(pkg+'dynamic_obstacles.py', "        ax,ay,aa=self.alignment;dx=x-ax;dy=y-ay", "        if not self.static_shapes:\n            self.static_alignment={'accepted':False}\n            return result\n        ax,ay,aa=self.alignment;dx=x-ax;dy=y-ay")

# Site overlays keep all original team configuration untouched.
write('scripts/configure_runtime.py', '''"""Resolve personal site configuration without modifying TEAM assets."""
from pathlib import Path
import math
import re
import yaml


def merge(base, overlay):
    for key, value in overlay.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def configure(root, site=None, people=False):
    root=Path(root).resolve()
    data=yaml.safe_load((root/'config/integration/system.yaml').read_text(encoding='utf-8'))
    if site:
        path=Path(site)
        if not path.is_absolute():path=root/path
        overlay=yaml.safe_load(path.read_text(encoding='utf-8'))
        if not isinstance(overlay,dict):raise ValueError('Site must be a YAML mapping')
        required=('site_id','map_yaml','waypoints_file','zones_file','robots','world_to_map','people')
        for key in required:
            if key not in overlay:raise ValueError('Site requires explicit '+key)
        # A new site must never silently use demo furniture geometry or spawn lanes.
        overlay.setdefault('static_world_geometry',False)
        data=merge(data,overlay)
    site_id=data.get('site_id','demo_store')
    if not isinstance(site_id,str) or not re.fullmatch(r'[A-Za-z0-9_-]+',site_id):
        raise ValueError('Invalid site_id')
    def absolute(value):
        p=Path(value)
        return str(p if p.is_absolute() else root/p)
    for key in ('map_yaml','limits_file','waypoints_file','zones_file','database_path'):
        data[key]=absolute(data[key])
    data['perception']['weights']=absolute(data['perception']['weights'])
    data['nav2_files']={r:absolute(path) for r,path in data['nav2_files'].items()}
    if data.get('world_file'):data['world_file']=absolute(data['world_file'])
    data.setdefault('people',{})
    data['people']['enabled']=bool(people or data['people'].get('enabled',False))
    if data['people'].get('config'):data['people']['config']=absolute(data['people']['config'])
    if data['people']['enabled'] and not data['people'].get('config'):
        raise ValueError('Enabled people require a site-specific config')
    for key in ('map_yaml','limits_file','waypoints_file','zones_file'):
        if not Path(data[key]).is_file():raise ValueError('Missing '+key+': '+data[key])
    map_data=yaml.safe_load(Path(data['map_yaml']).read_text(encoding='utf-8'))
    if not (Path(data['map_yaml']).parent/map_data['image']).is_file():
        raise ValueError('Map image missing')
    if not float(map_data['resolution'])>0:raise ValueError('Invalid map resolution')
    from sys import path as module_path
    source=str(root/'ros_ws/src/cafe_autonomy')
    if source not in module_path:module_path.insert(0,source)
    from cafe_autonomy.waypoints import read_waypoints
    points=read_waypoints(data['waypoints_file'])
    for name in ('kitchen','robot_01_HOME','robot_02_HOME'):
        if name not in points:raise ValueError('Missing destination '+name)
    for robot,pose in data['robots'].items():
        if robot not in ('robot_01','robot_02'):raise ValueError('Unknown robot '+robot)
        if not all(k in pose and math.isfinite(float(pose[k])) for k in ('x','y','yaw','map_x','map_y','map_yaw')):
            raise ValueError('Invalid spawn/initial map pose '+robot)
    zones=yaml.safe_load(Path(data['zones_file']).read_text(encoding='utf-8'))
    if not isinstance(zones.get('zones'),dict):raise ValueError('zones must be a mapping')
    if data['people']['enabled']:
        pc=yaml.safe_load(Path(data['people']['config']).read_text(encoding='utf-8'))
        if pc.get('world')!='cafe' or not pc.get('lanes'):
            raise ValueError('People config requires cafe world and reviewed walking lanes')
    # Persistent requests and mission recovery must not leak between maps.
    if site:
        data['database_path']=str(root/'_local_only/sites'/site_id/'fleet.sqlite3')
        data['mission_state_directory']=str(root/'_local_only/sites'/site_id/'missions')
    output=root/'_local_only/config';output.mkdir(parents=True,exist_ok=True)
    out=output/'system.yaml'
    out.write_text(yaml.safe_dump(data,sort_keys=False),encoding='utf-8')
    return out


if __name__=='__main__':
    import argparse
    ap=argparse.ArgumentParser()
    ap.add_argument('--site');ap.add_argument('--people',action='store_true')
    args=ap.parse_args()
    print(configure(Path(__file__).resolve().parents[1],args.site,args.people))
''')
edit('scripts/team_control.py', "args=ap.parse_args()", "ap.add_argument('--site',help='Personal site overlay YAML, paths relative to team_project');ap.add_argument('--people',action='store_true',help='Start people subsystem; spawning remains explicit');args=ap.parse_args()")
edit('scripts/team_control.py', 'config=configure(root)', 'config=configure(root,args.site,args.people)')
edit('config/integration/system.yaml', 'map_yaml:', '''site_id: demo_store
static_world_geometry: true
auto_home_when_idle: true
people:
  enabled: false
  config: ros_ws/src/serving_robot_person_simulator/config/policy.yaml
map_yaml:''')
launch='ros_ws/src/cafe_autonomy/launch/team.launch.py'
edit(launch, "    world=Path(share('serving_robot_gazebo'))/'worlds/cafe.world.sdf'", """    world=Path(c['world_file']) if c.get('world_file') else Path(share('serving_robot_gazebo'))/'worlds/cafe.world.sdf'
    if ET.parse(world).getroot().find('world').get('name')!='cafe':
        raise ValueError('Personal simulation adapters currently require world name cafe')""")
edit(launch, "'static_world_file':str(world)", "'static_world_file':str(world) if c.get('static_world_geometry',True) else ''")
edit(launch, "str(cfg.parents[2]/'_local_only/missions'/(r+'.json'))", "str(Path(c.get('mission_state_directory',str(cfg.parents[2]/'_local_only/missions')))/(r+'.json'))")
edit(launch, "'http_port':c['http_port'],'database_path'", "'auto_home_when_idle':c.get('auto_home_when_idle',True),'http_port':c['http_port'],'database_path'")
edit(launch, '    def after_contact(event,context):', """    if mode=='operation' and c.get('people',{}).get('enabled',False):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('serving_robot_person_simulator'))/'launch/people.launch.py')),
            launch_arguments={'config':c['people']['config']}.items()))
    def after_contact(event,context):""")

edit('ros_ws/src/cafe_autonomy/web/dashboard.html', 'WAIT_LOAD / WAIT_HANDOVER 상태', 'WAIT_LOAD / WAIT_HANDOVER / WAIT_COLLECTION 상태')
edit('ros_ws/src/cafe_autonomy/web/dashboard.html', '완료 후 제자리에 대기합니다. 후속 HOME·부엌 이동은 새 요청으로 접수하세요.', '대기 임무를 우선 처리하며 대기열이 비면 HOME 복귀 요청을 생성합니다.')
print('Personal integration edits written')
