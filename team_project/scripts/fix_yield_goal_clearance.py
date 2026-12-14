from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/yield_policy.py'
s=p.read_text(encoding='utf-8')+'''

def yield_goal_clear(grid, point, radius):
    """A yield endpoint needs known free space for final approach/rotation.

    Nav2's path planner can accept a goal whose point is free but whose
    final body envelope reaches furniture. Unknown cells are not free.
    """
    if grid is None:return False
    info=grid.info;res=info.resolution
    if not math.isfinite(res) or res<=0:return False
    q=info.origin.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    dx=point[0]-info.origin.position.x;dy=point[1]-info.origin.position.y
    x=(math.cos(yaw)*dx+math.sin(yaw)*dy)/res
    y=(-math.sin(yaw)*dx+math.cos(yaw)*dy)/res
    r=radius/res
    if x-r<0 or y-r<0 or x+r>=info.width or y+r>=info.height:return False
    for iy in range(math.floor(y-r),math.floor(y+r)+1):
        for ix in range(math.floor(x-r),math.floor(x+r)+1):
            ex=max(ix-x,0.,x-(ix+1));ey=max(iy-y,0.,y-(iy+1))
            if ex*ex+ey*ey>r*r:continue
            value=grid.data[iy*info.width+ix]
            if value<0 or value>=50:return False
    return True
'''
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('from nav_msgs.msg import Odometry','from nav_msgs.msg import Odometry, OccupancyGrid\nfrom rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy')
s=s.replace('candidate_poses, assess_path, choose_yield','candidate_poses, assess_path, choose_yield, yield_goal_clear')
s=s.replace('        self.yield_probe=None;self.yield_generation=0;self.last_yielder=None',"        self.yield_probe=None;self.yield_generation=0;self.last_yielder=None\n        self.yield_grid=None\n        map_qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)\n        self.create_subscription(OccupancyGrid,'/robot_01/map',lambda m:setattr(self,'yield_grid',m),map_qos)")
s=s.replace("            probe['queues'][robot]=[(c,'ForwardPath') for c in sorted(candidates,key=lambda c:c[3])[:8]]", """            radius=self.limits['dynamic_obstacles']['robot_radius_m']+self.limits['dynamic_obstacles']['prediction_margin_m']
            clear_candidates=[c for c in candidates if yield_goal_clear(self.yield_grid,c,radius)]
            probe['rejected'].extend({'robot':robot,'pose':c[:3],'reason':'YIELD_GOAL_BODY_NOT_KNOWN_FREE'} for c in candidates if c not in clear_candidates)
            probe['queues'][robot]=[(c,'ForwardPath') for c in sorted(clear_candidates,key=lambda c:c[3])[:8]]""")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_yield_goal_clearance.py'
p.write_text('''from types import SimpleNamespace as NS
from cafe_autonomy.yield_policy import yield_goal_clear

def grid():
    return NS(info=NS(resolution=.1,width=30,height=30,origin=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),data=[0]*900)

def test_point_free_but_body_hits_furniture_is_rejected():
    g=grid();g.data[15*30+18]=100
    assert not yield_goal_clear(g,(1.5,1.5),.48)
    assert yield_goal_clear(g,(1.0,1.5),.48)

def test_unknown_and_map_boundary_do_not_offer_yield_space():
    g=grid();g.data[15*30+15]=-1
    assert not yield_goal_clear(g,(1.5,1.5),.48)
    assert not yield_goal_clear(g,(.2,1.5),.48)
    assert not yield_goal_clear(None,(1.5,1.5),.48)
''',encoding='utf-8',newline='\n')
# Keep the dedicated encounter isolated; HOME has separate end-to-end proofs.
p=root/'config/integration/sites/validation_meeting.yaml';s=p.read_text(encoding='utf-8').replace('auto_home_when_idle: true','auto_home_when_idle: false').replace('site_id: validation_meeting','site_id: validation_meeting_clearance')
p.write_text(s,encoding='utf-8',newline='\n')
