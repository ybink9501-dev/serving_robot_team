import json,math,sys
from pathlib import Path
import numpy as np,yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
r=Path('/mnt/f/ROS2/serving_robot_team/team_project')
site=yaml.safe_load((r/'config/integration/system.yaml').read_text())
points=yaml.safe_load((r/site['waypoints_file']).read_text())['destinations']
maps=[r/site['map_yaml']]+sorted((r/'maps/drafts').glob('*/R16-147_official_raw_map.yaml'))[-2:]
report=[]
for p in maps:
 c=yaml.safe_load(p.read_text());pixels=np.flipud(np.array(Image.open(p.parent/c['image']).convert('L')))
 if c.get('mode')=='raw':free=pixels<=25
 else:free=pixels>255*(1-c['free_thresh'])
 clearance=distance_transform_edt(np.pad(free,1))*c['resolution'];results={}
 for name,d in points.items():
  for side,q in d.get('approaches',{'pose':d}).items():
   ox,oy,a=c['origin'];dx=q['x']-ox;dy=q['y']-oy
   x=math.floor((math.cos(a)*dx+math.sin(a)*dy)/c['resolution']);y=math.floor((-math.sin(a)*dx+math.cos(a)*dy)/c['resolution'])
   results[name+'/'+side]=float(clearance[y+1,x+1]) if 0<=x<free.shape[1] and 0<=y<free.shape[0] else 0.
 report.append({'map':str(p),'clearance_m':results,'all_destination_centers_have_body_clearance':all(v>=.33 for v in results.values())})
out=r/'_local_only/map_handoff_audit_20261101.json';out.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
