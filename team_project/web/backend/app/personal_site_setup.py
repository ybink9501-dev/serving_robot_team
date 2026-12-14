"""Reuse TEAM map editor/validator in personal mode; outputs stay provisional."""
import copy,hashlib,json,math,os,re,shutil,tempfile,threading,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
from PIL import Image
from fastapi import APIRouter,Request
from .semantics import SemanticStore,SemanticError,validate,_atomic_json,_read_json,digest
from .mapping.session import MappingConfig,MappingSession,MappingError
from .util import now_iso


def runtime_mode(root):
    try:
        record=json.loads((Path(root)/'_local_only/runtime.json').read_text())
        command=Path('/proc/'+str(int(record['pid']))+'/cmdline').read_bytes()
        return record['mode'] if b'team_control.py' in command else None
    except (OSError,ValueError,KeyError):return None


def mapping_motion_active(root):
    if runtime_mode(root)!='mapping':return False
    try:
        import fcntl
        with (Path(root)/'_local_only/mapping_session.lock').open('r') as lock:
            try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:return True
            fcntl.flock(lock,fcntl.LOCK_UN);return False
    except (OSError,ImportError):return False


def active_body(profile,root):
    """Read the active local footprints; never fall back to another site's body."""
    dimensions=[]
    try:
        for robot in profile['robots']:
            p=Path(profile['nav2_files'][robot]);p=p if p.is_absolute() else Path(root)/p
            nav=yaml.safe_load(p.read_text())
            local=next(v for k,v in nav.items() if k=='local_costmap' or k.endswith('/local_costmap'))
            pts=json.loads(local['local_costmap']['ros__parameters']['footprint'])
            if len(pts)<3 or not all(len(p)==2 and all(math.isfinite(float(v)) for v in p) for p in pts):raise ValueError('Invalid footprint')
            shape=(max(float(x) for x,y in pts),-min(float(x) for x,y in pts),max(abs(float(y)) for x,y in pts))
            if min(shape)<=0:raise ValueError('Invalid body dimensions')
            dimensions.append(shape)
        if any(any(abs(a-b)>1e-9 for a,b in zip(d,dimensions[0])) for d in dimensions):
            raise ValueError('Mixed robot footprints require per-robot route validation')
    except (OSError,KeyError,TypeError,ValueError,StopIteration) as exc:
        raise SemanticError(422,'FOOTPRINT_CONTRACT_FAILED',str(exc))
    return dimensions[0]


def seed_semantics(gateway,store):
    entities,waypoints=[],[]
    for name,dest in gateway.destinations.items():
        poses=dest.get('approaches',{'default':dest});coords=list(poses.values())
        kind='table' if name in gateway.tables else 'kitchen' if name=='kitchen' else 'robot_wait'
        center=dict(x=sum(v['x'] for v in coords)/len(coords),y=sum(v['y'] for v in coords)/len(coords),yaw=0.)
        eid=('robot_wait_'+name.split('_')[1]) if kind=='robot_wait' else name
        entities.append(dict(id=eid,type=kind,label=name,pose=center))
        for side,pose in poses.items():waypoints.append(dict(id=f'wp_{eid}_{side}',entity_id=eid,pose=pose,manual=True))
    zones=[];active=yaml.safe_load(Path(gateway.profile['zones_file']).read_text())
    for kind,key in [('exclusive','zones'),('no_go','no_go'),('slow','slow')]:
        for name,zone in (active.get(key,{}) or {}).items():
            b=zone.get('bounds') if isinstance(zone,dict) else zone
            if isinstance(b,(list,tuple)) and len(b)==4:
                zones.append(dict(id=kind+'_'+name,type=kind,polygon=[[b[0],b[2]],[b[1],b[2]],[b[1],b[3]],[b[0],b[3]]]))
    return dict(store_id=store,map_revision=1,entities=entities,waypoints=waypoints,zones=zones)


class PersonalSiteSetup:
    def __init__(self,gateway,settings):
        self.gateway,self.settings=gateway,settings
        db=Path(settings.personal_db) if settings.personal_db and settings.personal_db!=':memory:' else Path(settings.repo)/'_local_only/web_personal/backend.sqlite3'
        self.folder=db.parent/'site_setup';self.lock=threading.RLock()
        self.site=SimpleNamespace(store_id=settings.store_id,revision=1,map_yaml_path=gateway.profile['map_yaml'],semantics=seed_semantics(gateway,settings.store_id))
        self.store=SemanticStore(self.site,settings.repo,str(self.folder))
        self.mapping=MappingSession(MappingConfig(store_id=settings.store_id,work_dir=settings.mapping_work_dir or str(self.folder/'mapping'),
            runner=settings.mapping_runner or str(Path(settings.repo)/'scripts/mapping_session.py'),ros_python=settings.mapping_ros_python,
            enabled=settings.mapping_enabled,require_ros_env=settings.mapping_require_ros_env))

    def context(self,store):
        if store!=self.settings.store_id:raise SemanticError(404,'NO_SEMANTICS','매장을 찾지 못했습니다.')
        from .personal import load_shared
        try:current=load_shared(self.settings.repo,'profile_contract').load_profile(self.settings.repo,self.settings.personal_config)
        except (OSError,ValueError,KeyError,yaml.YAMLError) as exc:
            raise SemanticError(409,'ACTIVE_PROFILE_UNAVAILABLE','현재 지도·프로필을 확인할 수 없습니다: '+str(exc))
        if current['profile_revision']!=self.gateway.profile['profile_revision']:
            raise SemanticError(409,'ACTIVE_PROFILE_CHANGED','지도·운영 프로필이 바뀌었습니다. 현재 프로필로 Backend를 다시 실행하세요.')
        return current['profile_revision']

    def load(self,store):
        context=self.context(store);saved=_read_json(str(self.folder/'context.json'))
        return self.store.load_draft() if saved and saved.get('profile_revision')==context else None

    def save(self,store,doc):
        with self.lock:
            context=self.context(store);saved=self.store.save_draft(doc)
            _atomic_json(str(self.folder/'context.json'),dict(profile_revision=context,frame_id='map',coordinate_transform='identity'))
            return saved

    def graph(self,store,doc=None):
        if mapping_motion_active(self.settings.repo):raise SemanticError(409,'MAPPING_BUSY','매핑 종료 후 경로·좌표 검사를 실행하세요. 설정 초안 저장은 가능합니다.')
        self.context(store);doc=doc or self.load(store) or seed_semantics(self.gateway,store)
        validate(doc,store,1)
        result=self.store.graph(doc)
        result['notes'].append('개인 Fleet는 Nav2로 경로를 계획합니다. 이 미리보기만으로 Gazebo 주행 검증이나 운영 적용을 완료하지 않습니다.')
        owners=[p['entity_id'] for p in doc['waypoints']]
        if len(set(owners))<len(owners):result['notes'].append('기존 그래프 생성기는 객체당 대표 접근점 하나를 표시합니다. 전체 명시 접근점은 별도의 지도·목적지 묶음 검사에서 보존·검사합니다.')
        return result

    def bundle(self,store,doc):
        """All explicit approaches remain in ROS map coordinates; no silent snapping."""
        context=self.context(store);validate(doc,store,1)
        operating=[z for z in doc['zones'] if z['type']=='operating']
        if len(operating)!=1:raise SemanticError(422,'OPERATING_REGION_REQUIRED','운영 구역을 하나 지정하세요.')
        from .personal import load_shared
        import sys
        source=str(Path(self.settings.repo)/'ros_ws/src/serving_robot_mapping')
        if source not in sys.path:sys.path.insert(0,source)
        from serving_robot_mapping.mapping_polygon import validate_polygon,contains,polygon_mask
        try:polygon=validate_polygon(operating[0]['polygon'])
        except (ValueError,TypeError) as exc:raise SemanticError(422,'INVALID_OPERATING_REGION',str(exc))
        profile=self.gateway.profile;m=yaml.safe_load(Path(profile['map_yaml']).read_text())
        pixels=np.flipud(np.array(Image.open(profile['image_path']))).astype(float);h,w=pixels.shape
        res=float(m['resolution']);ox,oy,yaw=map(float,m['origin']);co,si=math.cos(yaw),math.sin(yaw)
        if m.get('mode')=='raw':free=(pixels>=0)&(pixels<=25)
        else:
            occupancy=pixels/255. if m.get('negate',0) else 1.-pixels/255.
            free=occupancy<float(m.get('free_thresh',.25))
        yy,xx=np.mgrid[:h,:w];xx=(xx+.5)*res;yy=(yy+.5)*res
        mx=ox+co*xx-si*yy;my=oy+si*xx+co*yy
        free &= polygon_mask(polygon,mx,my)
        zones={'zones':{},'no_go':{},'slow':{},'retreat':{}}
        for z in doc['zones']:
            if z['type']=='operating':continue
            p=validate_polygon(z['polygon']);xs=[v[0] for v in p];ys=[v[1] for v in p]
            bounds=[min(xs),max(xs),min(ys),max(ys)]
            if len(p)!=4 or set(p)!={(bounds[0],bounds[2]),(bounds[0],bounds[3]),(bounds[1],bounds[2]),(bounds[1],bounds[3])}:
                raise SemanticError(422,'NON_RECTANGULAR_RUNTIME_ZONE','현재 로봇 구역 형식에는 직사각형 금지·감속·전용 구역이 필요합니다. 운영 구역은 오목 다각형도 지원합니다.')
            if z['type']=='no_go':zones['no_go'][z['id']]=bounds;free &= ~polygon_mask(p,mx,my)
            elif z['type']=='slow':
                current=yaml.safe_load(Path(profile['zones_file']).read_text()).get('slow',{}) or {}
                name=z['id'][len('slow_'):] if z['id'].startswith('slow_') else z['id']
                ratio=float(current.get(name,{}).get('speed_ratio',min((float(v.get('speed_ratio',.4)) for v in current.values()),default=.4)))
                zones['slow'][z['id']]=dict(bounds=bounds,speed_ratio=ratio)
            else:zones['zones'][z['id']]=bounds
        limits_path=Path(profile['limits_file'])
        limits_path=limits_path if limits_path.is_absolute() else Path(self.settings.repo)/limits_path
        limits=yaml.safe_load(limits_path.read_text())
        margin=float(limits['dynamic_obstacles']['hard_stop_clearance_m'])
        # Same body and HardStop source as the existing TEAM site generator.
        self.store._site_builder();from site_builder.params import load_params
        body=load_params(self.settings.repo)
        body.front_m,body.rear_m,body.half_width_m=active_body(profile,self.settings.repo)
        radius=math.hypot(max(body.front_m,body.rear_m)+margin,body.half_width_m+margin)
        from site_builder.clearance import clearance_map
        field=clearance_map(~free,res)-res*(1/math.sqrt(2)-.5)
        body_radius=float(limits['dynamic_obstacles']['robot_radius_m'])
        alignment_required=[]
        def check_pose(p,label):
            x,y=float(p['x'])-ox,float(p['y'])-oy
            col,row=math.floor((co*x+si*y)/res),math.floor((-si*x+co*y)/res)
            if not (0<=row<h and 0<=col<w) or field[row,col]<body_radius:
                raise SemanticError(422,'UNSAFE_STOP',label+'의 차체·장애물 여유가 부족합니다.')
            heading=float(p.get('yaw',0.));c,s=math.cos(heading),math.sin(heading)
            corners=[(p['x']+c*x-s*y,p['y']+s*x+c*y) for x,y in
                     [(body.front_m+margin,body.half_width_m+margin),(body.front_m+margin,-body.half_width_m-margin),
                      (-body.rear_m-margin,-body.half_width_m-margin),(-body.rear_m-margin,body.half_width_m+margin)]]
            local=[(co*(x-ox)+si*(y-oy),-si*(x-ox)+co*(y-oy)) for x,y in corners]
            left,right=min(q[0] for q in local),max(q[0] for q in local)
            bottom,top=min(q[1] for q in local),max(q[1] for q in local)
            if left<=0 or bottom<=0 or right>=w*res or top>=h*res:raise SemanticError(422,'UNSAFE_STOP',label+'의 footprint가 지도 밖입니다.')
            # Exact rectangle/square separating-axis test. This tests the requested
            # orientation, not an unnecessary full rotation at every serving stop.
            rows,cols=np.mgrid[max(0,int(bottom/res)):min(h,int(top/res)+1),max(0,int(left/res)):min(w,int(right/res)+1)]
            gx,gy=(cols+.5)*res,(rows+.5)*res
            wx,wy=ox+co*gx-si*gy,oy+si*gx+co*gy
            dx,dy=wx-p['x'],wy-p['y'];rx,ry=c*dx+s*dy,-s*dx+c*dy
            half=res/2*(abs(math.cos(yaw-heading))+abs(math.sin(yaw-heading)))
            hit=((~free[rows,cols])&(gx+res/2>=left)&(gx-res/2<=right)&(gy+res/2>=bottom)&(gy-res/2<=top)
                 &(rx+half>=-body.rear_m-margin)&(rx-half<=body.front_m+margin)
                 &(ry+half>=-body.half_width_m-margin)&(ry-half<=body.half_width_m+margin))
            if hit.any():raise SemanticError(422,'UNSAFE_STOP',label+'의 정차 방향 footprint가 장애물·미확인 영역과 겹칩니다.')
            if field[row,col]<radius:alignment_required.append(label)
            return (row,col)
        entities={e['id']:e for e in doc['entities']};destinations={};components=set();homes=set();kitchens=0;tables=0
        for eid,e in entities.items():
            if e['type']=='counter':continue
            stops=[p for p in doc['waypoints'] if p['entity_id']==eid]
            if not stops:raise SemanticError(422,'MISSING_APPROACH',eid+'의 접근 위치가 없습니다.')
            poses={}
            for p in stops:
                pose=copy.deepcopy(p['pose']);components.add(check_pose(pose,p['id']))
                if e['type']=='table':
                    if not e.get('pose') or not e.get('top_size_m'):raise SemanticError(422,'MISSING_TABLE_GEOMETRY',eid+'의 중심·상판 크기가 필요합니다.')
                    center=e['pose'];dx,dy=pose['x']-center['x'],pose['y']-center['y'];angle=center.get('yaw',0.)
                    lx,ly=math.cos(angle)*dx+math.sin(angle)*dy,-math.sin(angle)*dx+math.cos(angle)*dy
                    normal=(0. if lx<0 else math.pi) if abs(lx)>=abs(ly) else (math.pi/2 if ly<0 else -math.pi/2)
                    error=math.atan2(math.sin(pose['yaw']-angle-normal),math.cos(pose['yaw']-angle-normal))
                    if abs(error)>float(limits['arrival']['control_yaw_target_rad']):raise SemanticError(422,'TABLE_NOT_PERPENDICULAR',p['id']+'의 방향이 테이블 변에 수직이 아닙니다.')
                    axis_x=abs(lx)>=abs(ly)
                    across=abs(ly) if axis_x else abs(lx)
                    half_across=e['top_size_m']['y' if axis_x else 'x']/2
                    half_front=e['top_size_m']['x' if axis_x else 'y']/2
                    gap=(abs(lx) if axis_x else abs(ly))-half_front-body.front_m
                    if across>half_across or not body.gap_min_m<=gap<=body.gap_max_m:
                        raise SemanticError(422,'TABLE_APPROACH_MISSES_FACE',p['id']+'가 상판 변을 바라보지 않거나 앞 간격이 맞지 않습니다.')
                side=p['id'][len('wp_'+eid+'_'):] if p['id'].startswith('wp_'+eid+'_') else p['id']
                poses[side]=pose
            if e['type']=='table':destinations[eid]={'approaches':poses};tables+=1
            elif e['type']=='kitchen':
                kitchens+=1
                if len(poses)!=1:raise SemanticError(422,'AMBIGUOUS_KITCHEN','주방 접근 위치를 하나 지정하세요.')
                destinations['kitchen']=next(iter(poses.values()))
            else:
                match=re.fullmatch(r'(robot_\d+)_HOME',eid) or re.fullmatch(r'robot_wait_(\d+)',eid)
                robot=(match[1] if eid.endswith('_HOME') else 'robot_'+match[1]) if match else None
                if robot not in profile['robots'] or robot in homes or len(poses)!=1:raise SemanticError(422,'HOME_ROBOT_BINDING','대기 위치와 로봇의 연결이 모호합니다.')
                homes.add(robot);destinations[robot+'_HOME']=next(iter(poses.values()));zones['retreat'][robot]=destinations[robot+'_HOME']
        if kitchens!=1 or not tables or homes!=set(profile['robots']):raise SemanticError(422,'INCOMPLETE_DESTINATIONS','주방 하나·테이블·각 로봇 HOME이 필요합니다.')
        for robot,p in profile['robots'].items():components.add(check_pose(dict(x=p['map_x'],y=p['map_y'],yaw=p['map_yaw']),robot+' 초기 위치'))
        from collections import deque
        reachable={next(iter(components))};queue=deque(reachable)
        while queue:
            row,col=queue.popleft()
            for rr,cc in ((row-1,col),(row+1,col),(row,col-1),(row,col+1)):
                if 0<=rr<h and 0<=cc<w and (rr,cc) not in reachable and field[rr,cc]>=body_radius:
                    reachable.add((rr,cc));queue.append((rr,cc))
        if not components.issubset(reachable):raise SemanticError(422,'DISCONNECTED_DESTINATIONS','접근 위치가 동일한 안전 이동 영역에 연결되지 않습니다.')
        return dict(schema_version=1,frame_id='map',site_id=profile['site_id'],source_profile_revision=context,
                    map_revision=doc['map_revision'],source_semantics_sha=digest(doc),coordinate_transform='identity',
                    map_yaml=profile['map_yaml'],destinations=destinations,zones=zones,operating_polygon=polygon,
                    turn_clearance_radius_m=radius,alignment_required=alignment_required,
                    static_checks_scope='oriented_HardStop_and_body_connected_component',
                    static_checks_passed=True,gazebo_validation='NOT_RUN',navigation_authorized=False)

    def apply(self,store):
        if mapping_motion_active(self.settings.repo):raise SemanticError(409,'MAPPING_BUSY','매핑 종료 후 설정 인계 검사를 실행하세요.')
        with self.lock:
            doc=self.load(store)
            if doc is None:raise SemanticError(409,'NO_DRAFT','먼저 매장 설정을 저장하세요.')
            bundle=self.bundle(store,doc)
            import tempfile,shutil
            parent=self.folder/'bundles';parent.mkdir(parents=True,exist_ok=True)
            final=parent/(bundle['source_profile_revision'][:12]+'_'+digest(doc))
            if final.exists():
                applied=_read_json(str(final/'applied.json'))
                _atomic_json(str(self.folder/'personal_bundle/applied.json'),applied)
                return applied
            out=Path(tempfile.mkdtemp(prefix='staging-',dir=parent))
            for name,value in [('waypoints.yaml',{'destinations':bundle['destinations']}),('zones.yaml',bundle['zones']),
                               ('mapping_boundary.yaml',dict(schema_version=1,frame_id='map',site_id=bundle['site_id'],operator_approved=False,
                                   approval_basis='Frontend draft only; explicit boundary approval still required',interior_polygon=bundle['operating_polygon'],closed_portals=[]))]:
                target=out/name;temporary=target.with_suffix('.tmp');temporary.write_text(yaml.safe_dump(value));temporary.replace(target)
            profile=copy.deepcopy(self.gateway.profile)
            source_meta=yaml.safe_load(Path(profile['map_yaml']).read_text());source_meta['image']='map.pgm'
            (out/'map.yaml').write_text(yaml.safe_dump(source_meta));shutil.copy2(profile['image_path'],out/'map.pgm')
            profile.update(map_yaml=str(final/'map.yaml'),waypoints_file=str(final/'waypoints.yaml'),zones_file=str(final/'zones.yaml'),
                           mapping_boundary_contract=str(final/'mapping_boundary.yaml'),mapping_wall_first=True,
                           mapping_grid_resolution_m=float(source_meta['resolution']),mapping_goal_tolerance_m=.01,
                           mapping_bootstrap_yaw_rad=.18,mapping_planner_clearance_alignment=True,
                           mapping_slam_overlay='_local_only/mapping_slam_285/install/setup.bash')
            profile.pop('profile_revision',None);profile.pop('image_path',None)
            (out/'profile.yaml').write_text(yaml.safe_dump(profile))
            warnings=['운영 지도·로봇 실행은 변경되지 않았습니다.']
            if bundle['alignment_required']:warnings.append('제자리 회전 여유가 부족하여 접근 중 방향 정렬의 Gazebo 검증이 필요합니다: '+', '.join(bundle['alignment_required']))
            summary=dict(OK=len(doc['waypoints']),WARN=len(warnings),FAIL=0)
            applied=dict(applied_at=now_iso(),source_sha=digest(doc),summary=summary,output_dir=str(final),notes=['개인 Fleet용 좌표·방향·연결을 정적 검사했습니다. Gazebo 검증과 운영 전환 승인은 별도입니다.'],warnings=warnings)
            _atomic_json(str(out/'bundle.json'),bundle);_atomic_json(str(out/'applied.json'),applied)
            self.context(store)  # Refuse a map/profile race before publishing the inactive bundle.
            out.replace(final)
            _atomic_json(str(self.folder/'personal_bundle/applied.json'),applied)
            return applied

    @staticmethod
    def _file_sha(path):
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()

    def _profile_revision_for_waypoints(self,profile,waypoints_path):
        identity={'site_id':profile['site_id'],'frame_id':'map','robots':profile['robots'],
                  'world_to_map':profile['world_to_map'],'map':self._file_sha(profile['map_yaml']),
                  'image':self._file_sha(profile['image_path']),
                  'waypoints':self._file_sha(waypoints_path),'zones':self._file_sha(profile['zones_file'])}
        return hashlib.sha256(json.dumps(identity,sort_keys=True,allow_nan=False).encode()).hexdigest()

    @staticmethod
    def _home_waypoint(doc):
        matches=[w for w in doc.get('waypoints',[]) if w.get('entity_id')=='robot_wait_01']
        if len(matches)!=1:
            raise SemanticError(422,'HOME_WAYPOINT_REQUIRED','Robot 01 HOME 접근 위치가 정확히 하나 필요합니다.')
        return copy.deepcopy(matches[0]['pose'])

    def _home_candidate(self,store):
        doc=self.load(store)
        if doc is None:raise SemanticError(409,'NO_DRAFT','먼저 매장 설정을 저장하세요.')
        applied=_read_json(str(self.folder/'personal_bundle/applied.json'))
        if not applied or applied.get('source_sha')!=digest(doc):
            raise SemanticError(409,'NOT_IN_SYNC','HOME 변경 초안을 정적 적용한 뒤 검증하세요.')
        bundle_dir=Path(applied.get('output_dir','')).resolve()
        bundles=(self.folder/'bundles').resolve()
        if not bundle_dir.is_relative_to(bundles):
            raise SemanticError(409,'INVALID_APPLIED_BUNDLE','시험 산출물 경로가 유효하지 않습니다.')
        bundle=_read_json(str(bundle_dir/'bundle.json'))
        if not bundle or bundle.get('source_semantics_sha')!=digest(doc) or bundle.get('static_checks_passed') is not True:
            raise SemanticError(409,'INVALID_APPLIED_BUNDLE','현재 초안에 대응하는 정적 검사 산출물이 없습니다.')
        candidate=yaml.safe_load((bundle_dir/'waypoints.yaml').read_text(encoding='utf-8')) or {}
        self.context(store)
        from .personal import load_shared
        current_profile=load_shared(self.settings.repo,'profile_contract').load_profile(
            self.settings.repo,self.settings.personal_config)
        active=yaml.safe_load(Path(current_profile['waypoints_file']).read_text(encoding='utf-8')) or {}
        candidate_dest=candidate.get('destinations',{});active_dest=active.get('destinations',{})
        expected=self._home_waypoint(doc)
        target=bundle.get('destinations',{}).get('robot_01_HOME')
        if not target or any(abs(float(target[k])-float(expected[k]))>1e-9 for k in ('x','y','yaw')):
            raise SemanticError(409,'HOME_CANDIDATE_MISMATCH','정적 적용 산출물의 HOME이 저장 초안과 다릅니다.')
        other_candidate=copy.deepcopy(candidate_dest);other_active=copy.deepcopy(active_dest)
        other_candidate.pop('robot_01_HOME',None);other_active.pop('robot_01_HOME',None)
        if other_candidate!=other_active:
            raise SemanticError(409,'NON_HOME_PROFILE_CHANGE','이번 승인 범위에서는 Robot 01 HOME 외 목적지를 적용할 수 없습니다.')
        candidate_map=yaml.safe_load((bundle_dir/'map.yaml').read_text(encoding='utf-8')) or {}
        active_map=yaml.safe_load(Path(current_profile['map_yaml']).read_text(encoding='utf-8')) or {}
        candidate_image=bundle_dir/'map.pgm'
        if self._file_sha(candidate_image)!=self._file_sha(current_profile['image_path']) or \
                {k:v for k,v in candidate_map.items() if k!='image'}!={k:v for k,v in active_map.items() if k!='image'}:
            raise SemanticError(409,'MAP_CHANGE_REQUIRES_FULL_VALIDATION','지도가 달라졌습니다. HOME 전용 승격은 허용되지 않습니다.')
        return doc,applied,bundle_dir,bundle,current_profile,active,candidate,copy.deepcopy(target)

    def record_home_validation(self,store,evidence):
        if mapping_motion_active(self.settings.repo):raise SemanticError(409,'MAPPING_BUSY','매핑 종료 후 검증 기록을 남기세요.')
        with self.lock:
            doc,applied,bundle_dir,bundle,profile,active,candidate,target=self._home_candidate(store)
            if not isinstance(evidence,dict):raise SemanticError(400,'INVALID_GAZEBO_EVIDENCE','검증 결과 객체가 필요합니다.')
            required=('run_id','fleet_request_id','mission_request_id','nav2_goal_uuid','candidate_profile_revision')
            if any(not isinstance(evidence.get(k),str) or not evidence[k] for k in required):
                raise SemanticError(422,'INCOMPLETE_GAZEBO_EVIDENCE','Gazebo 실행·Fleet·Mission·Nav2 식별자가 필요합니다.')
            if evidence.get('environment')!='gazebo' or evidence.get('pose_source')!='gazebo_model_pose':
                raise SemanticError(422,'GAZEBO_POSE_REQUIRED','Gazebo 모델 실제 위치 증거가 필요합니다.')
            nav2_status=evidence.get('nav2_status')
            nav2_ok=(nav2_status=='SUCCEEDED' or
                     (nav2_status=='CANCELED' and
                      evidence.get('mission_arrival_proof')=='SETTLED_MAP_ESTIMATE_10CM_AND_YAW'))
            if evidence.get('fleet_status')!='SUCCEEDED' or evidence.get('mission_status')!='COMPLETED' or not nav2_ok:
                raise SemanticError(422,'HOME_TRIAL_NOT_SUCCESSFUL','Fleet·Mission 완료와 기존 Mission 정착 증명이 필요합니다.')
            if evidence.get('goal_publish_count')!=1 or evidence.get('goal_retry_count')!=0:
                raise SemanticError(422,'HOME_GOAL_RETRIED','재시도 없이 한 번 발행된 HOME Goal만 검증에 사용할 수 있습니다.')
            reported=evidence.get('target_pose');actual=evidence.get('actual_pose')
            if not isinstance(reported,dict) or not isinstance(actual,dict):
                raise SemanticError(422,'INVALID_HOME_POSE_EVIDENCE','목표·실제 위치가 필요합니다.')
            try:
                if any(not math.isfinite(float(reported[k])) or not math.isfinite(float(actual[k])) for k in ('x','y','yaw')):raise ValueError()
            except (KeyError,TypeError,ValueError):
                raise SemanticError(422,'INVALID_HOME_POSE_EVIDENCE','목표·실제 위치는 유한한 x, y, yaw여야 합니다.')
            if any(abs(float(reported[k])-float(target[k]))>1e-9 for k in ('x','y','yaw')):
                raise SemanticError(409,'HOME_EVIDENCE_TARGET_MISMATCH','검증한 HOME이 현재 저장 초안과 다릅니다.')
            dx=float(actual['x'])-float(target['x']);dy=float(actual['y'])-float(target['y'])
            yaw_error=math.atan2(math.sin(float(actual['yaw'])-float(target['yaw'])),math.cos(float(actual['yaw'])-float(target['yaw'])))
            limits_path=Path(profile['limits_file']);limits_path=limits_path if limits_path.is_absolute() else Path(self.settings.repo)/limits_path
            limits=yaml.safe_load(limits_path.read_text(encoding='utf-8'))['arrival']
            xy_error=math.hypot(dx,dy)
            if xy_error>float(limits['xy_tolerance_m']) or abs(yaw_error)>float(limits['yaw_tolerance_rad']):
                raise SemanticError(422,'HOME_TOLERANCE_FAILED','실제 Gazebo 도착 위치가 기존 도착 허용오차를 벗어났습니다.')
            candidate_path=bundle_dir/'waypoints.yaml'
            expected_revision=self._profile_revision_for_waypoints(profile,candidate_path)
            if evidence['candidate_profile_revision']!=expected_revision:
                raise SemanticError(409,'GAZEBO_PROFILE_MISMATCH','Gazebo 시험에 사용한 지도·목적지 프로필이 적용 후보와 다릅니다.')
            record=dict(schema_version=1,recorded_at=now_iso(),source_profile_revision=profile['profile_revision'],
                        source_semantics_sha=digest(doc),applied_source_sha=applied['source_sha'],
                        source_waypoints_sha256=self._file_sha(profile['waypoints_file']),
                        source_map_sha256=self._file_sha(profile['map_yaml']),source_map_image_sha256=self._file_sha(profile['image_path']),
                        source_zones_sha256=self._file_sha(profile['zones_file']),candidate_waypoints_sha256=self._file_sha(candidate_path),
                        target_pose=target,actual_pose={k:float(actual[k]) for k in ('x','y','yaw')},
                        xy_error_m=xy_error,yaw_error_rad=yaw_error,
                        tolerances=dict(xy_m=float(limits['xy_tolerance_m']),yaw_rad=float(limits['yaw_tolerance_rad'])) ,
                        evidence={k:evidence[k] for k in required+('environment','pose_source','fleet_status','mission_status','nav2_status','goal_publish_count','goal_retry_count')},
                        mission_arrival_proof=evidence.get('mission_arrival_proof'))
            _atomic_json(str(self.folder/'home_validation.json'),record)
            return dict(recorded=True,home_validation=record)

    def promote(self,store):
        if mapping_motion_active(self.settings.repo):raise SemanticError(409,'MAPPING_BUSY','매핑 종료 후 HOME을 적용하세요.')
        with self.lock:
            doc,applied,bundle_dir,bundle,profile,active,candidate,target=self._home_candidate(store)
            record=_read_json(str(self.folder/'home_validation.json'))
            if not record or record.get('source_profile_revision')!=profile['profile_revision'] or \
                    record.get('source_semantics_sha')!=digest(doc) or record.get('applied_source_sha')!=applied.get('source_sha') or \
                    record.get('source_waypoints_sha256')!=self._file_sha(profile['waypoints_file']) or \
                    record.get('source_map_sha256')!=self._file_sha(profile['map_yaml']) or \
                    record.get('source_map_image_sha256')!=self._file_sha(profile['image_path']) or \
                    record.get('source_zones_sha256')!=self._file_sha(profile['zones_file']) or \
                    record.get('candidate_waypoints_sha256')!=self._file_sha(bundle_dir/'waypoints.yaml') or \
                    record.get('target_pose')!=target:
                raise SemanticError(409,'GAZEBO_VALIDATION_REQUIRED','현재 초안·지도·목적지·프로필과 일치하는 HOME Gazebo 검증 기록이 필요합니다.')
            dest=active.get('destinations',{});old=dest.get('robot_01_HOME')
            if old==target:raise SemanticError(409,'ALREADY_LIVE','Robot 01 HOME이 이미 적용된 좌표와 같습니다.')
            dest['robot_01_HOME']=target
            target_path=Path(profile['waypoints_file']);stamp=time.strftime('%Y%m%d-%H%M%S')
            backup_id=stamp+'-'+record['source_semantics_sha'][:8]
            backup_dir=self.folder/'home_backups'/backup_id;backup_dir.mkdir(parents=True,exist_ok=False)
            backup_path=backup_dir/'waypoints.yaml';shutil.copy2(target_path,backup_path)
            temporary=None
            try:
                fd,name=tempfile.mkstemp(prefix=target_path.name+'.',suffix='.tmp',dir=str(target_path.parent));temporary=Path(name)
                with os.fdopen(fd,'w',encoding='utf-8') as stream:yaml.safe_dump(active,stream,sort_keys=False,allow_unicode=True)
                os.replace(str(temporary),str(target_path));temporary=None
            except Exception:
                if temporary is not None:temporary.unlink(missing_ok=True)
                raise
            promotion=dict(at=now_iso(),backup_id=backup_id,backup_path=str(backup_path),
                           source_semantics_sha=digest(doc),source_profile_revision=profile['profile_revision'],
                           previous_home=old,applied_home=target,restart_required=True,scope='robot_01_HOME_only')
            _atomic_json(str(backup_dir/'promotion.json'),promotion)
            record['promoted_at']=promotion['at'];record['promotion_backup_id']=backup_id
            _atomic_json(str(self.folder/'home_validation.json'),record)
            return dict(backup=dict(id=backup_id,path=str(backup_path)),live=dict(at=promotion['at'],kind='promote',
                        backup_id=backup_id,note='검증된 Robot 01 HOME 좌표만 시험 프로필에 적용',restart_required=True),
                        home_promotion=promotion)

    def status(self,store):
        self.context(store);draft=self.load(store);applied=_read_json(str(self.folder/'personal_bundle/applied.json'))
        return dict(draft=None if draft is None else self.store.status()['draft'],applied=applied,
                    in_sync=bool(draft and applied and digest(draft)==applied['source_sha']))

    def mapping_status(self):
        result=self.mapping.status();result['saved']=self.mapping.saved
        result['runtime_mode']=runtime_mode(self.settings.repo)
        result['external_session_active']=mapping_motion_active(self.settings.repo) and not self.mapping.active
        result['enabled']=bool(self.settings.mapping_enabled and result['runtime_mode']=='mapping' and not result['external_session_active'])
        return result


def mount_site_setup(app,setup):
    """Same frontend contracts; no second order dispatcher or auto map adoption."""
    from .personal import Problem,TERMINAL
    from fastapi.responses import JSONResponse,Response
    router=APIRouter();store=setup.settings.store_id
    @app.exception_handler(SemanticError)
    @app.exception_handler(MappingError)
    async def setup_error(request,exc):
        return JSONResponse(dict(code=exc.code,message=exc.message,details=exc.details),status_code=exc.status)

    @router.get('/api/runtime/mode')
    def mode():return dict(mode=runtime_mode(setup.settings.repo),supported=['mapping','operation'],exclusive_owner=True)

    @router.put('/api/stores/{sid}/semantics')
    def save(sid:str,body:dict):return setup.save(sid,body)

    @router.get('/api/stores/{sid}/semantics/status')
    def status(sid:str):return setup.status(sid)

    @router.get('/api/stores/{sid}/semantics/graph')
    def graph(sid:str):return setup.graph(sid)

    @router.post('/api/stores/{sid}/semantics/graph')
    def graph_body(sid:str,body:dict):return setup.graph(sid,body)

    @router.post('/api/stores/{sid}/semantics/apply')
    def apply(sid:str):return setup.apply(sid)

    @router.get('/api/stores/{sid}/semantics/live')
    def live(sid:str):setup.context(sid);return dict(matches_applied=False,backup_count=0,last=None)

    @router.get('/api/stores/{sid}/semantics/backups')
    def backups(sid:str):setup.context(sid);return []

    def record_home_validation(sid:str,body:dict,request:Request):
        if request.client and request.client.host not in ('127.0.0.1','::1','testclient'):
            raise SemanticError(403,'LOCAL_OPERATOR_REQUIRED','HOME Gazebo 검증 기록은 Backend 로컬에서만 등록할 수 있습니다.')
        return setup.record_home_validation(sid,body)

    @router.post('/api/stores/{sid}/semantics/home-validation')
    def home_validation(sid:str,body:dict,request:Request):return record_home_validation(sid,body,request)

    @router.post('/api/stores/{sid}/semantics/promote')
    def promote(sid:str):return setup.promote(sid)

    @router.post('/api/mapping/start')
    def mapping_start(body:dict):
        if runtime_mode(setup.settings.repo)!='mapping':raise Problem('MAPPING_MODE_REQUIRED')
        if mapping_motion_active(setup.settings.repo):raise Problem('ALREADY_MAPPING')
        setup.context(store)
        setup.mapping.start(lambda:any(t['status'] not in TERMINAL for t in setup.gateway.view()['tasks']))
        return setup.mapping_status()

    @router.post('/api/mapping/stop')
    def mapping_stop(body:dict):setup.mapping.stop();return setup.mapping_status()

    @router.post('/api/mapping/discard')
    def mapping_discard(body:dict):setup.mapping.discard();return setup.mapping_status()

    @router.get('/api/stores/{sid}/map-review')
    def review(sid:str):setup.context(sid);return setup.mapping.review_service().describe()

    @router.get('/api/stores/{sid}/map-review.png')
    def review_image(sid:str):setup.context(sid);return Response(setup.mapping.review_service().preview_png(),media_type='image/png')

    @router.post('/api/mapping/save')
    def mapping_save(body:dict):
        result=setup.mapping.save_review(body)
        return dict(review_result=result,adopted=False,adopt_error=dict(code='MAP_AND_DESTINATIONS_VALIDATION_REQUIRED',message='초안을 저장했습니다. 목적지·접근 방향·Gazebo 검증 후 운영 전환은 별도 승인합니다.'))

    @router.post('/api/mapping/adopt')
    def mapping_adopt(body:dict):raise Problem('MAP_AND_DESTINATIONS_VALIDATION_REQUIRED')
    app.include_router(router)
