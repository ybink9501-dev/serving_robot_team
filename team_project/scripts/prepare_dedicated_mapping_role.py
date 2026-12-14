from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
launch='''"""Same TEAM robot chassis, dedicated TEAM mapping system; no serving stack."""
from pathlib import Path
import math,sys,yaml
from ament_index_python.packages import get_package_share_directory,get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription,ExecuteProcess,RegisterEventHandler,EmitEvent,LogInfo
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def mapping_setup(context):
    config=Path(LaunchConfiguration('config').perform(context));c=yaml.safe_load(config.read_text())
    world=Path(c.get('world_file') or Path(get_package_share_directory('serving_robot_gazebo'))/'worlds/cafe.world.sdf')
    generated=config.parent/'mapping_robot_start.yaml';pose=c['robots']['robot_01']
    generated.write_text(yaml.safe_dump({'robot_01':{'start_pose':{'x':pose['x'],'y':pose['y'],'yaw_deg':math.degrees(pose['yaw'])}}}),encoding='utf-8')
    gz_args='-r -v3 '+str(world)
    if LaunchConfiguration('gui').perform(context)=='false':gz_args='-s --headless-rendering '+gz_args
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':gz_args,'on_exit_shutdown':'true'}.items())
    team=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('serving_robot_bringup'))/'launch/mapping_mode.launch.py')),
        launch_arguments={'world':'false','rviz':'false','start_config':str(generated),'store':'demo_store','wait_timeout':'180'}.items())
    wait=ExecuteProcess(cmd=[sys.executable,str(Path(get_package_prefix('serving_robot_bringup'))/'lib/serving_robot_bringup/wait_for_ready.py'),'--name','mapping_world','--timeout','180','--gz-topic','/clock'],output='screen')
    def after_world(event,context):
        if event.returncode==0:return [LogInfo(msg='Personal mapping role: reuse TEAM SLAM + Nav2 + frontier stack'),team]
        return [EmitEvent(event=Shutdown(reason='Mapping world did not become ready'))]
    return [gazebo,RegisterEventHandler(OnProcessExit(target_action=wait,on_exit=after_world)),wait]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config'),DeclareLaunchArgument('gui',default_value='true'),OpaqueFunction(function=mapping_setup)])
'''
(root/'ros_ws/src/cafe_autonomy/launch/mapping_robot.launch.py').write_text(launch,encoding='utf-8',newline='\n')
p=root/'scripts/team_control.py';s=p.read_text(encoding='utf-8')
s=s.replace("args=ap.parse_args()", "ap.add_argument('--mapping-stack',choices=['personal','team'],default='personal',help='team reuses the original autonomous mapping stack; personal is the prior SLAM-only scan lab');args=ap.parse_args()",1)
s=s.replace("pidfile=local/'runtime.json'", "if args.action=='start' and args.mode=='mapping' and args.robot not in (None,'robot_01'):raise SystemExit('Mapping role uses the same Robot 01 chassis; Robot 02 is not spawned')\nif args.action=='start' and args.mode=='mapping' and args.people:raise SystemExit('Start people in operation mode; mapping uses an empty static scene')\nif args.action=='start' and args.mode!='mapping' and args.mapping_stack=='team':raise SystemExit('--mapping-stack team requires --mode mapping')\npidfile=local/'runtime.json'")
needle="stamp=time.strftime('%Y%m%d_%H%M%S');logpath="
s=s.replace(needle,"if args.mode=='mapping' and args.mapping_stack=='team':\n    command='source /opt/ros/jazzy/setup.bash && source '+str(root/'ros_ws/install/setup.bash')+' && exec ros2 launch cafe_autonomy mapping_robot.launch.py config:='+str(config)+' gui:='+('false' if args.headless else 'true')\n"+needle)
s=s.replace("'log':str(logpath),'mode':args.mode}","'log':str(logpath),'mode':args.mode,'mapping_stack':args.mapping_stack,'site_id':__import__('yaml').safe_load(config.read_text()).get('site_id'),'config':str(config)}")
p.write_text(s,encoding='utf-8',newline='\n')
(root/'scripts/start_mapping.sh').write_text('''#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$ROOT/scripts/team_control.py" start "$@" --mode mapping --mapping-stack team
''',encoding='utf-8',newline='\n')
(root/'scripts/run_mapping_session.sh').write_text('''#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}"
export GZ_PARTITION="${GZ_PARTITION:-team_integration_${ROS_DOMAIN_ID}}"
exec python3 "$ROOT/scripts/mapping_session.py" "$@"
''',encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/package.xml';s=p.read_text(encoding='utf-8').replace('</package>','<exec_depend>serving_robot_bringup</exec_depend><exec_depend>serving_robot_mapping</exec_depend></package>');p.write_text(s,encoding='utf-8',newline='\n')
session='''"""Own a TEAM exploration session for the dedicated mapping role; save drafts."""
import argparse,fcntl,json,math,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid,Odometry
from serving_robot_navigation.interfaces import names_for

root=Path(__file__).resolve().parents[1]
ap=argparse.ArgumentParser();ap.add_argument('--max-seconds',type=int,default=1200);ap.add_argument('--ready-timeout',type=float,default=180.);ap.add_argument('--log-dir');args=ap.parse_args()
if args.max_seconds<=0:raise SystemExit('Use a positive bounded --max-seconds')
runtime=root/'_local_only/runtime.json'
entry=json.loads(runtime.read_text())
if entry.get('mode')!='mapping' or entry.get('mapping_stack')!='team':raise SystemExit('Start scripts/start_mapping.sh first; operation and the SLAM-only lab are different roles')
lock=open(root/'_local_only/mapping_session.lock','w')
try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
except BlockingIOError:raise SystemExit('A mapping session already owns the explorer')
stamp=time.strftime('%Y%m%d_%H%M%S');output=Path(args.log_dir).resolve() if args.log_dir else root/'maps/drafts'/(entry.get('site_id','site')+'_'+stamp)
output.mkdir(parents=True,exist_ok=False)
rclpy.init();node=Node('personal_mapping_session_observer');nm=names_for('robot_01');state={'map':None,'map_wall':0.,'odom':None,'first_odom':None,'max_odom_displacement_m':0.,'map_updates':0};stopping=False;child=None
def on_map(msg):
    state.update(map=msg,map_wall=time.monotonic());state['map_updates']+=1
def on_odom(msg):
    p=(msg.pose.pose.position.x,msg.pose.pose.position.y);state['odom']=p
    if state['first_odom'] is None:state['first_odom']=p
    state['max_odom_displacement_m']=max(state['max_odom_displacement_m'],math.dist(state['first_odom'],p))
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
subscriptions=[node.create_subscription(OccupancyGrid,'/map',on_map,q),node.create_subscription(Odometry,nm.topic('odom'),on_odom,qos_profile_sensor_data)]
names=('planner_server','controller_server','behavior_server','bt_navigator','velocity_smoother','collision_monitor')
clients={name:node.create_client(GetState,'/'+name+'/get_state') for name in names};pending={};active=set();before=None;error=None;returncode=None
def owner_alive():
    if not runtime.exists():return False
    try:return json.loads(runtime.read_text()).get('pid')==entry['pid'] and Path('/proc/'+str(entry['pid'])+'/cmdline').exists()
    except (OSError,ValueError):return False
def request_stop(*_):
    global stopping
    stopping=True
signal.signal(signal.SIGINT,request_stop);signal.signal(signal.SIGTERM,request_stop)
try:
    deadline=time.monotonic()+args.ready_timeout
    while time.monotonic()<deadline:
        if stopping or not owner_alive():raise RuntimeError('Mapping owner stopped before readiness')
        rclpy.spin_once(node,timeout_sec=.1)
        for name,client in clients.items():
            future=pending.get(name)
            if future and future.done():
                if future.result().current_state.id==3:active.add(name)
                else:active.discard(name)
                pending.pop(name)
            if name not in active and name not in pending and client.service_is_ready():pending[name]=client.call_async(GetState.Request())
        nodes={'/'+name for name,ns in node.get_node_names_and_namespaces() if ns=='/'}
        forbidden=nodes&{'/cafe_fleet','/amcl','/person_simulator_manager','/exploration_manager'}
        if active==set(names) and state['map'] is not None and time.monotonic()-state['map_wall']<5. and state['odom'] and not forbidden:
            before={'nodes':sorted(nodes),'map_dimensions':[state['map'].info.width,state['map'].info.height],'known_cells':sum(v>=0 for v in state['map'].data)};break
    else:raise RuntimeError('Mapping readiness timed out: lifecycle='+str(sorted(active)))
    print('Mapping role ready: same Robot 01 model; TEAM SLAM/Nav2/frontier, no serving Fleet or AMCL',flush=True)
    tool=root/'ros_ws/src/serving_robot_mapping/tools/run_lidar_mapping_session.py'
    with (output/'personal_session_console.log').open('wb') as log:
        child=subprocess.Popen(['python3',str(tool),'--run','--max-seconds',str(args.max_seconds),'--log-dir',str(output)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        stop_at=None
        while child.poll() is None:
            rclpy.spin_once(node,timeout_sec=.1)
            if (stopping or not owner_alive()) and stop_at is None:
                os.killpg(child.pid,signal.SIGINT);stop_at=time.monotonic()
            if stop_at is not None and time.monotonic()-stop_at>65.:
                os.killpg(child.pid,signal.SIGKILL);raise RuntimeError('Owned mapping finalizer did not finish')
        returncode=child.returncode
except Exception as exc:error=str(exc);print(error,flush=True)
finally:
    if child and child.poll() is None:
        os.killpg(child.pid,signal.SIGINT)
        try:child.wait(timeout=65)
        except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL)
    source=output/'R16-147_session_result.json';team_result=json.loads(source.read_text()) if source.exists() else None
    manifest={'role':'mapping','stack':'unmodified TEAM mapping/exploration','same_robot_model':'serving_robot_description/urdf/serving_robot.urdf.xacro','robot':'robot_01','owner':entry,'error':error,'runner_returncode':returncode,'startup':before,'map_updates':state['map_updates'],'max_odom_displacement_m':state['max_odom_displacement_m'],'team_session_report':str(source) if source.exists() else None,'map_complete':bool(team_result and team_result.get('map_complete')),'raw_map_saved':bool(team_result and team_result.get('raw_map_saved')),'operation_map_changed':False}
    (output/'personal_mapping_role.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print(json.dumps(manifest,indent=2),flush=True)
    node.destroy_node();rclpy.shutdown()
raise SystemExit(1 if error else returncode if returncode is not None else 1)
'''
(root/'scripts/mapping_session.py').write_text(session,encoding='utf-8',newline='\n')
