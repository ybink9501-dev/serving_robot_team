from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
code='''"""Discover known narrow passage segments on actual Nav2 paths from a map.

Only two observed occupied walls qualify. Unknown cells cannot establish width.
This supplies map-local traffic regions; it never generates robot velocity.
"""
import math

def discover_corridors(grid,path,min_width,max_width,spacing=.15):
    if grid is None or len(path)<3:return []
    info=grid.info;res=info.resolution
    if res<=0 or not 0<min_width<max_width:return []
    q=info.origin.orientation
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));c=math.cos(yaw);s=math.sin(yaw)
    def cell(x,y):
        dx=x-info.origin.position.x;dy=y-info.origin.position.y
        ix=math.floor((c*dx+s*dy)/res);iy=math.floor((-s*dx+c*dy)/res)
        if not 0<=ix<info.width or not 0<=iy<info.height:return None
        v=grid.data[iy*info.width+ix]
        return None if v<0 else v
    points=[]
    for p in path:
        if not all(math.isfinite(v) for v in p[:2]):return []
        if not points or math.dist(p[:2],points[-1])>=spacing:points.append(tuple(p[:2]))
    step=max(.025,res)
    def wall(p,n,sign):
        for i in range(1,math.ceil(max_width/step)+1):
            d=i*step;x=p[0]+n[0]*sign*d;y=p[1]+n[1]*sign*d;v=cell(x,y)
            if v is None:return None
            if v>=65:return d,(x,y)
        return None
    regions=[];run=[]
    def flush():
        if len(run)>=3 and sum(math.dist(a[0],b[0]) for a,b in zip(run,run[1:]))>=.3:
            hits=[p for item in run for p in item[2:]]
            bounds=[min(p[0] for p in hits),max(p[0] for p in hits),min(p[1] for p in hits),max(p[1] for p in hits)]
            if bounds[1]-bounds[0]>=res and bounds[3]-bounds[2]>=res:regions.append(bounds)
        run.clear()
    for i in range(1,len(points)-1):
        p=points[i];dx=points[i+1][0]-points[i-1][0];dy=points[i+1][1]-points[i-1][1];length=math.hypot(dx,dy)
        if length<1e-6:flush();continue
        direction=(dx/length,dy/length);normal=(-direction[1],direction[0])
        left=wall(p,normal,1);right=wall(p,normal,-1)
        valid=left and right and min_width<=left[0]+right[0]<=max_width
        if not valid:flush();continue
        if run and (math.dist(run[-1][0],p)>spacing*3 or sum(a*b for a,b in zip(run[-1][1],direction))<.94):flush()
        run.append((p,direction,left[1],right[1]))
    flush();return regions

def same_corridor(a,b):
    overlap=max(0.,min(a[1],b[1])-max(a[0],b[0]))*max(0.,min(a[3],b[3])-max(a[2],b[2]))
    area=min((a[1]-a[0])*(a[3]-a[2]),(b[1]-b[0])*(b[3]-b[2]))
    return area>0 and overlap/area>=.6
'''
(root/'ros_ws/src/cafe_autonomy/cafe_autonomy/map_corridors.py').write_text(code,encoding='utf-8',newline='\n')
p=root/'ros_ws/src/cafe_autonomy/cafe_autonomy/fleet.py';s=p.read_text(encoding='utf-8')
s=s.replace('from .corridor_priority import CorridorArrivalPriority', 'from .map_corridors import discover_corridors, same_corridor\nfrom .corridor_priority import CorridorArrivalPriority')
s=s.replace("        preentry=self.zone_config.get('preentry',{})", "        preentry=self.zone_config.get('preentry',{})\n        self.discover_corridors=preentry.get('discover_from_map',not bool(zone_map))\n        self.auto_regions=set();self.discovered_route_contexts=set();self.auto_region_serial=0")
s=s.replace("        self.route_context[robot]=(state.get('request_id'),tuple(state.get('target_pose') or ()))", """        self.route_context[robot]=(state.get('request_id'),tuple(state.get('target_pose') or ()))
        key=(self.map_signature,self.route_context[robot])
        if self.discover_corridors and self.yield_grid is not None and state.get('request_id') and key not in self.discovered_route_contexts:
            regions=discover_corridors(self.yield_grid,self.route_paths[robot],
                2*self.limits['dynamic_obstacles']['robot_radius_m'],2*self.limits['fleet']['robot_separation_m'])
            for bounds in regions:
                if any(same_corridor(bounds,b) for b in self.zones.zones.values()):continue
                self.auto_region_serial+=1;name='map_corridor_'+str(self.auto_region_serial)
                self.zones.zones[name]=bounds;self.preentry_zones.append(name);self.auto_regions.add(name)
                self.record('MAP_CORRIDOR_DISCOVERED',{'zone':name,'bounds':bounds,'map_key':str(self.map_signature)})
            if regions:self.discovered_route_contexts.add(key)""")
s=s.replace("            self.map_signature=signature;self.arrival_priority.reset", "            for name in self.auto_regions:\n                self.zones.zones.pop(name,None)\n                if name in self.preentry_zones:self.preentry_zones.remove(name)\n            self.auto_regions.clear();self.discovered_route_contexts.clear()\n            self.map_signature=signature;self.arrival_priority.reset")
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'config/integration/sites/validation_priority_first.yaml';s=p.read_text(encoding='utf-8').replace('site_id: validation_priority_first','site_id: validation_priority_auto').replace('sites/validation_preentry_zones.yaml','sites/validation_auto_zones.yaml').replace('x: 1.8\n    y: 0.0','x: 1.5\n    y: 0.0').replace('map_x: 5.8','map_x: 5.5')
(p.parent/'validation_priority_auto.yaml').write_text(s,encoding='utf-8',newline='\n')
(p.parent/'validation_auto_zones.yaml').write_text('zones: {}\nno_go: {}\nslow: {}\npreentry:\n  enabled: true\n  discover_from_map: true\n',encoding='utf-8',newline='\n')
test='''import math
from types import SimpleNamespace as NS
from cafe_autonomy.map_corridors import discover_corridors

def scene(angle=0.,translation=(0.,0.),unknown=False):
    width,height,res=160,80,.05;data=[-1 if unknown else 0]*(width*height)
    for iy in range(height):
        y=-2+(iy+.5)*res
        for ix in range(width):
            x=-4+(ix+.5)*res
            if -1.05<x<1.05 and .5<abs(y)<.65:data[iy*width+ix]=100
    c,s=math.cos(angle),math.sin(angle)
    def transform(p):return (translation[0]+c*p[0]-s*p[1],translation[1]+s*p[0]+c*p[1])
    ox,oy=transform((-4.,-2.))
    grid=NS(info=NS(width=width,height=height,resolution=res,origin=NS(position=NS(x=ox,y=oy),orientation=NS(x=0.,y=0.,z=math.sin(angle/2),w=math.cos(angle/2)))),data=data)
    return grid,[transform((-3+i*.05,0.)) for i in range(121)]

def test_narrow_corridor_is_derived_from_two_known_map_walls():
    g,p=scene();regions=discover_corridors(g,p,.66,1.8)
    assert regions and any(b[0]<-.7 and b[1]>.7 and b[2]<-.45 and b[3]>.45 for b in regions)

def test_new_map_origin_and_rotation_require_no_fixed_corridor_coordinates():
    g,p=scene(math.pi/2,(10.,20.));regions=discover_corridors(g,p,.66,1.8)
    assert regions and any(b[0]<9.55 and b[1]>10.45 and b[2]<19.3 and b[3]>20.7 for b in regions)

def test_unknown_space_cannot_establish_corridor_width():
    g,p=scene(unknown=True);assert not discover_corridors(g,p,.66,1.8)
'''
(root/'tests/integration/test_map_corridor_discovery.py').write_text(test,encoding='utf-8',newline='\n')
