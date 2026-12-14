from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
(root/'scripts/scan_site_map.py').write_text('''"""Mapping-only scan route with fresh LiDAR/contact stops; saves actual SLAM map.

Test operator substitute, not an operation-mode navigation controller.
Never writes synthetic occupancy or a Gazebo pose into SLAM.
"""
import argparse,json,math,subprocess,time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from ros_gz_interfaces.msg import Contacts
from tf2_ros import Buffer,TransformListener

ap=argparse.ArgumentParser();ap.add_argument('--site',required=True);ap.add_argument('--output',required=True)
ap.add_argument('--timeout',type=float,default=600.);args=ap.parse_args()
root=Path(__file__).resolve().parents[1]
runtime=json.loads((root/'_local_only/runtime.json').read_text())
if runtime['mode']!='mapping':raise SystemExit('Refusing cmd_vel: managed runtime is not mapping')
site=yaml.safe_load((root/args.site).read_text());route=site['mapping_route']
rclpy.init();n=Node('personal_mapping_scan_operator');tf=Buffer();listener=TransformListener(tf,n)
pub=n.create_publisher(Twist,'/robot_01/cmd_vel',10);scan=None;scan_wall=0.;contacts={};samples=[]
def scan_cb(msg):
    global scan,scan_wall
    scan=msg;scan_wall=time.monotonic()
def contact_cb(msg,index):
    contacts[index]=any(not any('ground' in c.name for c in (v.collision1,v.collision2)) for v in msg.contacts)
subs=[n.create_subscription(LaserScan,'/robot_01/scan',scan_cb,qos_profile_sensor_data)]
for i in range(3):subs.append(n.create_subscription(Contacts,'/robot_01/contacts/sensor_'+str(i),lambda m,i=i:contact_cb(m,i),qos_profile_sensor_data))
start=time.monotonic();step=0;blocked=None;success=False;last_sample=0.;error=None
def norm(a):return math.atan2(math.sin(a),math.cos(a))
try:
    while time.monotonic()-start<args.timeout:
        rclpy.spin_once(n,timeout_sec=.05);cmd=Twist()
        if any(contacts.values()):raise RuntimeError('Physical contact; mapping stopped')
        try:
            t=tf.lookup_transform('map','robot_01/base_footprint',Time())
            q=t.transform.rotation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            x=t.transform.translation.x;y=t.transform.translation.y
            age=n.get_clock().now().nanoseconds*1e-9-(t.header.stamp.sec+t.header.stamp.nanosec*1e-9)
            ready=abs(age)<1. and scan is not None and time.monotonic()-scan_wall<.5
        except Exception:ready=False
        if not ready:pub.publish(cmd);continue
        if step>=len(route):success=True;break
        tx,ty=route[step];d=math.hypot(tx-x,ty-y)
        if d<.16:step+=1;blocked=None;pub.publish(cmd);continue
        turn=norm(math.atan2(ty-y,tx-x)-a)
        echoes=[r for r in scan.ranges if math.isfinite(r) and r>=scan.range_min]
        nearest=min(echoes,default=scan.range_max)
        front=[r for i,r in enumerate(scan.ranges) if abs(norm(scan.angle_min+i*scan.angle_increment))<.35 and r>=scan.range_min]
        front_clear=min(front,default=0.)
        if abs(turn)>.15:
            if nearest>.38:cmd.angular.z=max(-.4,min(.4,turn))
        elif front_clear>.5:
            cmd.linear.x=min(.18,.6*d);cmd.angular.z=max(-.2,min(.2,turn))
        if cmd.linear.x==0. and cmd.angular.z==0.:
            if blocked is None:blocked=time.monotonic()
            if time.monotonic()-blocked>12:raise RuntimeError('Reviewed scan route blocked; no blind detour')
        else:blocked=None
        pub.publish(cmd)
        if time.monotonic()-last_sample>1:
            last_sample=time.monotonic();samples.append(dict(step=step,map_pose=[x,y,a],front_clear_m=front_clear,nearest_m=nearest,v=cmd.linear.x,w=cmd.angular.z))
            print(json.dumps(samples[-1]),flush=True)
    if not success:raise RuntimeError('Mapping scan route timeout')
    pub.publish(Twist())
    until=time.monotonic()+4
    while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.1)
    target=root/args.output;target.parent.mkdir(parents=True,exist_ok=True)
    subprocess.run(['ros2','run','nav2_map_server','map_saver_cli','-f',str(target),'--ros-args',
        '-p','use_sim_time:=true','-p','save_map_timeout:=10.0','-r','map:=/robot_01/map'],check=True,timeout=30)
except Exception as exc:error=str(exc);success=False;print(error,flush=True)
finally:
    for _ in range(3):pub.publish(Twist());rclpy.spin_once(n,timeout_sec=.05)
    report=dict(success=success,error=error,source='SLAM Toolbox consuming actual /robot_01/scan',
                route_points_reached=step,site=args.site,output=args.output,samples=samples)
    target=root/(args.output+'.provenance.json');target.parent.mkdir(parents=True,exist_ok=True)
    target.write_text(json.dumps(report,indent=2));n.destroy_node();rclpy.shutdown()
raise SystemExit(0 if success else 1)
''',encoding='utf-8')
(root/'_local_only/create_validation_sites.py').write_text('''from pathlib import Path
import copy,xml.etree.ElementTree as ET,yaml
root=Path(__file__).resolve().parents[1]
base=yaml.safe_load((root/'config/integration/sites/demo_store.yaml').read_text())
base['site_id']='demo_lidar';base['mapping_route']=[[5.6,0.],[3.2,0.],[3.2,3.85],[0.,3.85],[0.,0.]]
base['people']['enabled']=False
base['auto_home_when_idle']=True
(root/'config/integration/sites/demo_lidar.yaml').write_text(yaml.safe_dump(base,sort_keys=False))
doc=ET.parse(root/'ros_ws/src/serving_robot_gazebo/worlds/cafe.world.sdf');world=doc.getroot().find('world')
for model in list(world.findall('model')):
    if model.get('name')!='ground_plane':world.remove(model)
def box(name,x,y,z,sx,sy,sz,color='.7 .7 .7 1'):
    model=ET.SubElement(world,'model',{'name':name});ET.SubElement(model,'static').text='true'
    ET.SubElement(model,'pose').text=f'{x} {y} {z} 0 0 0';link=ET.SubElement(model,'link',{'name':'body'})
    for kind in ('collision','visual'):
        node=ET.SubElement(link,kind,{'name':kind});geometry=ET.SubElement(node,'geometry')
        ET.SubElement(ET.SubElement(geometry,'box'),'size').text=f'{sx} {sy} {sz}'
        if kind=='visual':
            material=ET.SubElement(node,'material');ET.SubElement(material,'diffuse').text=color;ET.SubElement(material,'ambient').text=color
for name,x,y,sx,sy in [('north',0,3.5,10.2,.2),('south',0,-3.5,10.2,.2),('west',-5,0,.2,7.),('east',5,0,.2,7.)]:
    box(name,x,y,1.,sx,sy,2.)
box('corridor_north',0,.65,.6,2.,.2,1.2);box('corridor_south',0,-.65,.6,2.,.2,1.2)
box('kitchen_counter',-3.5,2.8,.5,2.,.6,1.,'.45 .25 .1 1')
for name,x in [('table_A',-2.),('table_B',2.)]:
    box(name+'_base',x,1.3,.35,.25,.25,.7)
    box(name+'_top',x,1.3,.75,1.,1.,.08,'.5 .3 .1 1')
world_path='ros_ws/src/cafe_autonomy/worlds/validation_cafe.world.sdf'
doc.write(root/world_path,encoding='utf-8',xml_declaration=True)
site=copy.deepcopy(base);site.update(site_id='validation_cafe',world_file=world_path,world_to_map=dict(x=4.,y=2.,yaw=0.))
site['robots']={'robot_01':dict(x=-4.,y=-2.,yaw=0.,map_x=0.,map_y=0.,map_yaw=0.),
                'robot_02':dict(x=4.,y=-2.,yaw=3.141592653589793,map_x=8.,map_y=0.,map_yaw=3.141592653589793)}
site['waypoints_file']='config/integration/sites/validation_waypoints.yaml';site['zones_file']='config/integration/sites/validation_zones.yaml'
site['mapping_route']=[[8.,0.],[8.,4.],[8.,0.],[0.,0.],[0.,3.5],[1.,3.9],[0.,3.5],[0.,0.]]
site['people']['config']='config/integration/sites/validation_people.yaml'
(root/'config/integration/sites/validation_cafe.yaml').write_text(yaml.safe_dump(site,sort_keys=False))
points={'robot_01_HOME':dict(x=0.,y=0.,yaw=0.),'robot_02_HOME':dict(x=8.,y=0.,yaw=3.141592653589793),
        'kitchen':dict(x=1.,y=3.9,yaw=1.5707963267948966),
        'table_A':{'approaches':{'south':dict(x=2.,y=2.4,yaw=1.5707963267948966)}},
        'table_B':{'approaches':{'south':dict(x=6.,y=2.4,yaw=1.5707963267948966)}},
        'meet_left':dict(x=1.8,y=2.,yaw=3.141592653589793),'meet_right':dict(x=6.2,y=2.,yaw=0.)}
(root/site['waypoints_file']).write_text(yaml.safe_dump({'destinations':points},sort_keys=False))
zones=dict(zones={'central_lane':[2.8,5.2,1.45,2.55],'kitchen_access':[.1,2.,3.5,4.5]},no_go={},slow={},retreat={r:points[r+'_HOME'] for r in site['robots']})
(root/site['zones_file']).write_text(yaml.safe_dump(zones,sort_keys=False))
people=yaml.safe_load((root/'ros_ws/src/serving_robot_person_simulator/config/policy_dual.yaml').read_text())
people['seed']=20261030;people['lanes']=[dict(start=[-3.,-2.],end=[3.,-2.]),dict(start=[4.,-1.],end=[4.,2.])]
people['test_spawn'].update(x=0.,y=-2.5,yaw=1.5707963267948966)
(root/site['people']['config']).write_text(yaml.safe_dump(people,sort_keys=False))
print('Prepared demo and different-layout validation sites; map references await actual SLAM saves')
''',encoding='utf-8')
print('Mapping-only scan operator and site preparation written')
