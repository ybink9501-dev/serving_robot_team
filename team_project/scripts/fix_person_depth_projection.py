from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project');pkg=root/'ros_ws/src/cafe_autonomy/cafe_autonomy'
(pkg/'rgbd_projection.py').write_text('''"""Pixel-consistent torso projection; reject floor/background depth mixtures."""
import numpy as np

def torso_position(depth,box,k,quaternion,translation):
    x1,y1,x2,y2=box;h,w=depth.shape
    x1,x2=max(0,int(x1)),min(w,int(x2));y1,y2=max(0,int(y1)),min(h,int(y2))
    left=int(x1+.25*(x2-x1));right=int(x1+.75*(x2-x1))
    top=int(y1+.20*(y2-y1));bottom=int(y1+.55*(y2-y1))
    if right-left<2 or bottom-top<2:raise ValueError('Person torso has insufficient pixels')
    vv,uu=np.mgrid[top:bottom,left:right];dd=depth[top:bottom,left:right]
    valid=np.isfinite(dd)&(dd>.1)&(dd<8.)
    d=dd[valid];u=uu[valid];v=vv[valid]
    if len(d)<4:raise ValueError('Person torso has no usable depth')
    q=np.column_stack((d,-(u-k[2])*d/k[0],-(v-k[5])*d/k[4]))
    xyz=np.asarray(quaternion[:3]);qw=quaternion[3]
    world=q+2*np.cross(xyz,np.cross(xyz,q)+qw*q)+np.asarray(translation)
    valid=(world[:,2]>.35)&(world[:,2]<2.3)
    world=world[valid];d=d[valid]
    if len(d)<4:raise ValueError('Person depth lies outside body-height range')
    bins=np.floor(d/.15).astype(int);counts=np.bincount(bins)
    supported=np.flatnonzero(counts>=max(4,int(len(d)*.15)))
    if not len(supported):raise ValueError('Person torso depth has no supported mode')
    mode=supported[0];centre=(mode+.5)*.15
    selected=np.abs(d-centre)<=.2
    return np.median(world[selected],axis=0)
''',encoding='utf-8')
p=pkg/'rgbd_people.py';s=p.read_text(encoding='utf-8');s=s.replace('import numpy as np','import numpy as np\nfrom .rgbd_projection import torso_position')
s=s.replace('if depth.shape!=images[0].shape[:2]:','if depth.shape!=(rgb.height,rgb.width):')
a=s.index('                        roi=depth[y1:y2,x1:x2]');b=s.index('                        try:\n                            tf=',a)
s=s[:a]+s[b:]
a=s.index('                        rot=tf.transform.rotation;xyz=');b=s.index('                    with self.lock:self.results[v]',a)
s=s[:a]+'''                        rot=tf.transform.rotation;tr=tf.transform.translation
                        point=torso_position(depth,(x1,y1,x2,y2),info.k,
                            [rot.x,rot.y,rot.z,rot.w],[tr.x,tr.y,tr.z])
                        detections.append(point.tolist())
'''+s[b:]
p.write_text(s,encoding='utf-8',newline='\n')
(root/'tests/integration/test_rgbd_projection.py').write_text('''import numpy as np
import pytest
from cafe_autonomy.rgbd_projection import torso_position

K=[100.,0.,160.,0.,100.,120.,0.,0.,1.]
def test_torso_uses_supported_foreground_depth_and_matching_pixels():
    d=np.full((240,320),6.,dtype=float)
    d[50:110,130:170]=2.
    p=torso_position(d,(110,20,190,200),K,[0.,0.,0.,1.],[0.,0.,1.])
    assert abs(p[0]-2.)<1e-6
    assert abs(p[1]-.21)<.04
    assert .35<p[2]<2.3

def test_invalid_or_floor_depth_cannot_create_a_far_person():
    with pytest.raises(ValueError):torso_position(np.full((240,320),np.nan),(100,20,200,200),K,[0,0,0,1],[0,0,1])
    with pytest.raises(ValueError):torso_position(np.ones((240,320)),(100,150,200,230),K,[0,0,0,1],[0,0,0])

def test_projection_respects_camera_rotation_and_translation():
    d=np.full((240,320),2.);p=torso_position(d,(140,60,180,160),K,[0,0,2**-.5,2**-.5],[3.,4.,1.])
    assert abs(p[1]-6.)<1e-6 and abs(p[0]-3.)<.03
''',encoding='utf-8')
print('Person depth now uses pixel-consistent torso foreground and body-height filtering')
