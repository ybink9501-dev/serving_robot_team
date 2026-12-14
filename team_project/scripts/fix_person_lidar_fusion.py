from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_projection.py'
s=p.read_text(encoding='utf-8')+'''

def conservative_person_geometry(person, centre, radius, robot, body_radius):
    """Fuse associated LiDAR body geometry without enlarging free space.

    A partial visible arc needs a body-centre offset. A fitted full body arc
    already provides its centre. RGB-D retains classification, not precedence
    over a closer measured physical surface.
    """
    import math
    x,y=map(float,centre);d=math.hypot(x-robot[0],y-robot[1])
    if radius<body_radius*.7 and d>0:
        x+=(x-robot[0])*body_radius/d;y+=(y-robot[1])*body_radius/d
    body=max(body_radius,float(radius))
    old_gap=math.hypot(person[0]-robot[0],person[1]-robot[1])-person[2]
    new_gap=math.hypot(x-robot[0],y-robot[1])-body
    return (x,y,body,'person') if new_gap<old_gap else person
'''
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/dynamic_obstacles.py'
s=p.read_text(encoding='utf-8')
s='from .rgbd_projection import conservative_person_geometry\n'+s
s=s.replace("            if any(distance(centre,p)<self.cfg['person_lidar_merge_m']+p[2] for p in people):continue", """            matches=[i for i,p in enumerate(people) if distance(centre,p)<self.cfg['person_lidar_merge_m']+p[2]]
            if matches and radius<=self.cfg['person_radius_m']*1.6:
                index=min(matches,key=lambda i:distance(centre,people[i]))
                people[index]=conservative_person_geometry(people[index],centre,radius,robot,self.cfg['person_radius_m'])
                continue""")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'tests/integration/test_person_lidar_fusion.py'
p.write_text('''import pytest
from cafe_autonomy.rgbd_projection import conservative_person_geometry

def test_lidar_body_prevents_rgbd_overestimated_gap():
    p=conservative_person_geometry((1.6,0.,.25,'person'),(1.,0.),.22,(0.,0.),.25)
    assert p[:3]==pytest.approx((1.,0.,.25))

def test_partial_arc_and_farther_return_cannot_increase_free_space():
    p=(1.,0.,.25,'person')
    assert conservative_person_geometry(p,(1.2,0.),.22,(0.,0.),.25)==p
    q=conservative_person_geometry((2.,0.,.25,'person'),(.7,0.),.1,(0.,0.),.25)
    assert q[:3]==pytest.approx((.95,0.,.25))
''',encoding='utf-8',newline='\n')
