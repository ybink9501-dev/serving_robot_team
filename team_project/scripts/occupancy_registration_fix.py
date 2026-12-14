from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
(pkg/'occupancy_registration.py').write_text('''"""Robust sensor-to-occupancy registration; never changes map, TF or goals."""
import math
import numpy as np
from scipy.spatial import cKDTree


def register_occupancy(points, tree, max_shift, max_yaw, match_limit):
    identity={'accepted':False,'frame':'map'}
    if tree is None or len(points)<30:return points,identity
    original=np.asarray(points,dtype=float)
    current=original.copy();rotation=np.eye(2);translation=np.zeros(2)
    before=tree.query(original)[0]
    for _ in range(6):
        residual,indices=tree.query(current)
        valid=residual<match_limit
        if np.count_nonzero(valid)<30:return original,identity
        valid&=residual<=np.percentile(residual[valid],65)
        if np.count_nonzero(valid)<20:return original,identity
        source=current[valid];target=tree.data[indices[valid]]
        a=source.mean(axis=0);b=target.mean(axis=0)
        u,_,vt=np.linalg.svd((source-a).T@(target-b))
        r=vt.T@u.T
        if np.linalg.det(r)<0:vt[-1]*=-1;r=vt.T@u.T
        t=b-r@a
        current=current@r.T+t;translation=r@translation+t;rotation=r@rotation
    angle=math.atan2(rotation[1,0],rotation[0,0])
    centre=original.mean(axis=0)
    shift=np.linalg.norm(rotation@centre+translation-centre)
    after=tree.query(current)[0]
    accepted=(shift<=max_shift and abs(angle)<=max_yaw and
              np.median(after)<=np.median(before)+1e-6 and np.median(after)<match_limit*.5)
    if not accepted:return original,identity
    return current,{'accepted':True,'frame':'map','rotation':rotation.tolist(),
                   'translation':translation.tolist(),'residual_m':float(np.median(after))}


def occupancy_tree(grid, info):
    iy,ix=np.where(grid>=65)
    if not len(ix):return None
    q=info.origin.orientation
    angle=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    x=(ix+.5)*info.resolution;y=(iy+.5)*info.resolution
    return cKDTree(np.column_stack((info.origin.position.x+x*math.cos(angle)-y*math.sin(angle),
                                   info.origin.position.y+x*math.sin(angle)+y*math.cos(angle))))
''',encoding='utf-8')
p=pkg/'dynamic_obstacles.py';s=p.read_text(encoding='utf-8')
s=s.replace('import cv2','import cv2\nfrom .occupancy_registration import register_occupancy, occupancy_tree')
s=s.replace('        self.map_meta=msg.info','        self.map_meta=msg.info\n        self.occupancy_reference=occupancy_tree(self.grid,msg.info)')
s=s.replace("            self.static_alignment={'accepted':False}\n            return result", """            points=np.column_stack((x,y))
            tree=getattr(self,'occupancy_reference',None)
            aligned,self.static_alignment=register_occupancy(points,tree,
                self.cfg.get('static_registration_shift_m',.4),
                self.cfg.get('static_registration_yaw_rad',.2),
                self.cfg.get('static_registration_match_m',.6))
            if tree is not None and self.static_alignment.get('accepted'):
                result|=tree.query(aligned)[0]<=self.cfg['static_match_margin_m']
            return result""")
s=s.replace("            ax,ay,aa=self.alignment;rotation=np.array(self.static_alignment['rotation']);translation=np.array(self.static_alignment['translation'])", """            rotation=np.array(self.static_alignment['rotation']);translation=np.array(self.static_alignment['translation'])
            if self.static_alignment.get('frame')=='map':
                return [rotation@np.array(obs[:2])+translation for obs in observations]
            ax,ay,aa=self.alignment""")
s=s.replace("        return static_echo(point,self.alignment,self.static_alignment,self.static_shapes,", """        if not self.static_shapes:
            tree=getattr(self,'occupancy_reference',None)
            meta=getattr(self,'static_alignment',{})
            if tree is None or not meta.get('accepted'):return False
            registered=np.array(meta['rotation'])@np.array(point)+np.array(meta['translation'])
            return bool(tree.query(registered)[0]<=self.cfg['static_match_margin_m'])
        return static_echo(point,self.alignment,self.static_alignment,self.static_shapes,""")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/package.xml';s=p.read_text();s=s.replace('</package>','<exec_depend>python3-scipy</exec_depend></package>');p.write_text(s,encoding='utf-8')
p=root/'tests/integration/test_site_and_mission_contract.py';s=p.read_text();s=s.replace("assert m.static_alignment=={'accepted':False}","assert m.static_alignment['accepted'] is False");p.write_text(s,encoding='utf-8')
(root/'tests/integration/test_occupancy_registration.py').write_text('''import math
import numpy as np
from scipy.spatial import cKDTree
from cafe_autonomy.occupancy_registration import register_occupancy


def test_map_surfaces_register_without_erasing_foreground_person():
    v=np.linspace(-3.,3.,150)
    walls=np.concatenate([np.column_stack((v,np.full_like(v,3.))),
                          np.column_stack((np.full_like(v,-3.),v)),
                          np.column_stack((np.full_like(v,3.),v))])
    person=np.column_stack((.2*np.cos(np.linspace(0.,6.28,20)),.2*np.sin(np.linspace(0.,6.28,20))))
    a=.03;r=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    points=np.concatenate([walls,person])@r.T+np.array([.06,-.04])
    tree=cKDTree(walls)
    aligned,meta=register_occupancy(points,tree,.4,.2,.6)
    assert meta['accepted'] and meta['frame']=='map'
    assert np.median(tree.query(aligned[:len(walls)])[0])<.04
    assert np.min(tree.query(aligned[len(walls):])[0])>2.
    assert not np.shares_memory(points,aligned)


def test_missing_reference_and_large_displacement_are_not_trusted():
    points=np.column_stack((np.linspace(0.,1.,60),np.zeros(60)))
    assert not register_occupancy(points,None,.4,.2,.6)[1]['accepted']
    assert not register_occupancy(points+10.,cKDTree(points),.4,.2,.6)[1]['accepted']
''',encoding='utf-8')
print('Occupancy registration and regression tests written')
