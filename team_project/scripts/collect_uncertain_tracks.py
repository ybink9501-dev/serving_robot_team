"""Read saved evidence only; do not modify robot code, logs or simulator."""
from pathlib import Path
import collections
import csv
import json
import math
import xml.etree.ElementTree as ET

root=Path('F:/ROS2/serving_robot_team/team_project')
out=Path(__file__).resolve().parent/'uncertainty_audit_20261030'
out.mkdir(exist_ok=True)
models=[]
world=root/'ros_ws/src/serving_robot_gazebo/worlds/cafe.world.sdf'
for model in ET.parse(world).findall('.//world/model'):
    name=model.get('name','')
    pose=list(map(float,(model.findtext('pose') or '0 0 0 0 0 0').split()))
    if 'chair' in name or 'table' in name:
        models.append((name,pose[0]+3.2,pose[1]+2.25))

rows=[];runs=[];bad=0
for path in sorted((root/'_local_only/dynamic').glob('robot_*.jsonl')):
    tracks={};samples=0;stage_uncertain=0;unknown_only=0
    with path.open(encoding='utf-8') as f:
        for line_no,line in enumerate(f,1):
            try:report=json.loads(line)
            except ValueError:bad+=1;continue
            samples+=1
            stage_uncertain+=report.get('stage')=='TRACK_UNCERTAIN'
            stamp=report.get('time_s',0.)
            for t in report.get('tracks',[]):
                key=t['id']
                x=tracks.setdefault(key,dict(file=path.name,robot=report.get('robot_id',path.name[:8]),
                    track=key,classes=set(),sources=set(),uncertain_samples=0,track_uncertain_samples=0,
                    recent_registration_invalid=0,stale_unverified=0,other_or_ambiguous=0,
                    first_uncertain=None,last_uncertain=None,first_line=None,last_line=None,
                    min_distance=math.inf,last_state=None,last_state_time=None,positions=[],
                    sensor_stale_samples=0,first_example=None))
                x['last_state']=t.get('motion_state');x['last_state_time']=stamp
                x['last_uncertain_flag']=bool(t.get('uncertain'))
                if not t.get('uncertain'):
                    if t.get('motion_state')=='UNKNOWN':unknown_only+=1
                    continue
                x['classes'].add(t.get('class','unknown'));x['sources'].update(t.get('sources',[]))
                x['uncertain_samples']+=1
                x['track_uncertain_samples']+=t.get('stage')=='TRACK_UNCERTAIN'
                x['sensor_stale_samples']+=report.get('sensor_fresh') is not True
                age=stamp-t.get('last_seen_s',stamp)
                recent=age<=1.00001
                registration_bad=report.get('static_registration',{}).get('accepted') is not True
                if not recent:x['stale_unverified']+=1
                elif registration_bad and any(s in t.get('sources',[]) for s in ('RGBD_YOLO','LiDAR_FOREGROUND')):
                    x['recent_registration_invalid']+=1
                else:x['other_or_ambiguous']+=1
                if x['first_uncertain'] is None:
                    x['first_uncertain']=stamp;x['first_line']=line_no
                    x['first_example']={'report':{k:report.get(k) for k in ('time_s','stage','sensor_fresh','static_registration','robot_pose')},'track':t}
                x['last_uncertain']=stamp;x['last_line']=line_no
                if t.get('distance_m') is not None:x['min_distance']=min(x['min_distance'],t['distance_m'])
                x['positions'].append((t.get('x',0.),t.get('y',0.)))
    selected=[]
    for x in tracks.values():
        if not x['uncertain_samples']:continue
        pts=x.pop('positions');x['mean_map_x']=sum(p[0] for p in pts)/len(pts);x['mean_map_y']=sum(p[1] for p in pts)/len(pts)
        x['map_x_min']=min(p[0] for p in pts);x['map_x_max']=max(p[0] for p in pts)
        x['map_y_min']=min(p[1] for p in pts);x['map_y_max']=max(p[1] for p in pts)
        x['classes']=';'.join(sorted(x['classes']));x['sources']=';'.join(sorted(x['sources']))
        x['nearest_authored_model']='';x['nearest_model_center_m']=''
        if models and x['classes']=='unclassified_object':
            name,mx,my=min(models,key=lambda m:math.hypot(m[1]-x['mean_map_x'],m[2]-x['mean_map_y']))
            delta=math.hypot(mx-x['mean_map_x'],my-x['mean_map_y'])
            if delta<.8:x['nearest_authored_model']=name+' (candidate only)';x['nearest_model_center_m']=delta
        if not math.isfinite(x['min_distance']):x['min_distance']=None
        selected.append(x);rows.append(x)
    runs.append(dict(file=path.name,samples=samples,total_tracks=len(tracks),uncertain_tracks=len(selected),
        uncertain_track_samples=sum(x['uncertain_samples'] for x in selected),
        track_uncertain_report_samples=stage_uncertain,unknown_but_not_uncertain_track_samples=unknown_only))

fields=[k for k in rows[0] if k!='first_example'] if rows else []
with (out/'all_uncertain_tracks.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
with (out/'runs.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(runs[0]));w.writeheader();w.writerows(runs)
summary=dict(files=len(runs),uncertain_tracks=len(rows),malformed_lines=bad,
    uncertain_track_samples=sum(x['uncertain_samples'] for x in rows),
    recent_registration_invalid=sum(x['recent_registration_invalid'] for x in rows),
    stale_unverified=sum(x['stale_unverified'] for x in rows),
    other_or_ambiguous=sum(x['other_or_ambiguous'] for x in rows),
    runs=runs,tracks=rows)
(out/'evidence.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
md=['# 장애물 불확실 판정 전수 확인','',
    f'대상: 개인 dynamic 로그 {len(runs)}개. 파일을 순차로 읽은 시점까지의 스냅샷.',
    f'불확실 이력이 있는 실행별 트랙: {len(rows)}개. 물체 개수가 아니라 실행별 ID 개수이며 동일 물체가 중복 포함될 수 있다.',
    f'uncertain=true 관측 {summary["uncertain_track_samples"]}건. 시간이나 물체 개수와 다르다.','',
    '원인은 원본 로그의 accepted/last_seen/time 필드와 코드 분기로 분류한 추론이다. 당시 로그에는 원인 문자열이 없다.',
    f'- 최근 관측이 있으나 정합 미승인: {summary["recent_registration_invalid"]}건',
    f'- 마지막 관측 1초 초과, 해소를 확인하지 못해 유지: {summary["stale_unverified"]}건',
    f'- 나머지/분기 확정 불가: {summary["other_or_ambiguous"]}건','',
    '`motion_state=UNKNOWN` 자체는 불확실 판정과 다르다. 초기 속도 관측 시간이 부족해도 UNKNOWN이 나온다.',
    '`unclassified_object`는 물체 종류 미분류이고 이동 판정 불확실과 다르다.',
    '`TRACK_UNCERTAIN`은 uncertain=true인 트랙이 현재 경로까지 막을 때 나오는 상태다.',
    'SENSOR_STALE은 센서 유효성 상태로 별개이며 동시에 발생할 수 있다.','',
    '## 실행별 전체 집계','',
    '| 로그 | 불확실 트랙 | 불확실 관측 | TRACK_UNCERTAIN 보고 |',
    '|---|---:|---:|---:|']
for run in runs:md.append(f'| {run["file"]} | {run["uncertain_tracks"]} | {run["uncertain_track_samples"]} | {run["track_uncertain_report_samples"]} |')
md+=['','## 10월 30일 개별 트랙','',
     '위치는 map 좌표 평균이다. 모델 후보는 현재 데모 변환(+3.2,+2.25)으로 저작된 테이블/의자 중심과 비교한 추정이며, 센서 인식 결과가 아니다.',
     '평균 위치는 이동 트랙의 정체 판정에 사용할 수 없다. 정확한 범위·최초 원문은 CSV/JSON에 보존했다.','',
     '| 실행 로그 | 로봇/ID | 분류 | 평균 map (m) | 최근관측·정합실패 | 관측유실 | 경로 차단 | 모델 후보 |',
     '|---|---|---|---|---:|---:|---:|---|']
for x in rows:
    if '20261030' in x['file']:
        md.append(f'| {x["file"]} | {x["robot"]}/{x["track"]} | {x["classes"]} | ({x["mean_map_x"]:.3f}, {x["mean_map_y"]:.3f}) | {x["recent_registration_invalid"]} | {x["stale_unverified"]} | {x["track_uncertain_samples"]} | {x["nearest_authored_model"] or "미확정"} |')
md+=['','전체 실행의 개별 트랙은 all_uncertain_tracks.csv, 최초 원문 예시는 evidence.json을 참조한다.']
(out/'REPORT_KO.md').write_text('\n'.join(md)+'\n',encoding='utf-8')
print(json.dumps({k:v for k,v in summary.items() if k not in ('tracks','runs')},ensure_ascii=False))
print(json.dumps([r for r in runs if '20261030' in r['file']],ensure_ascii=False))
print(str(out))
