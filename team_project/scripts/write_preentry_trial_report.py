from pathlib import Path
import json
root=Path('F:/ROS2/serving_robot_team/team_project');out=root/'_local_only'
baseline_file=out/'corridor_trial_20261031_220443.json';baseline=json.loads(baseline_file.read_text(encoding='utf-8'))
trials=[]
for file in out.glob('corridor_trial_20261031_*.json'):
    data=json.loads(file.read_text(encoding='utf-8'))
    if data.get('request_ids',{}).get('robot_01')=='corridor-2b1c127d1a0e':trials.append((file,data))
assert len(trials)==1
file,data=trials[0];assert data['success'] and set(data['robots_physically_in_corridor'])=={'robot_01','robot_02'}
def stamp(s):return max(v.get('wall_time',0) for v in s.get('dynamic',{}).values())
first=stamp(baseline['history'][0]);old_duration=stamp(baseline['history'][-1])-first
old_choice=next(stamp(s) for s in baseline['history'] if s.get('recovery'))-first
new_duration=data['elapsed_s'];new_choice=data['first_recovery_s']
def physical_config(name):
    return [line for line in (root/'config/integration/sites'/name).read_text(encoding='utf-8').splitlines() if not line.startswith(('site_id:','zones_file:'))]
assert physical_config('validation_meeting.yaml')==physical_config('validation_preentry.yaml')
text=f'''# 복도 진입 전 예약 시험 — 2026-10-31

## 결과
동일한 두 로봇 시작 위치·목적지·실제 SLAM 지도·Gazebo 월드·속도 제한에서 비교했다.
기존 방식은 validation_meeting.yaml, 개선 시험은 validation_preentry.yaml이다.
기존 사례와 개선 사례 각각 1회 결과이며 반복 통계나 모든 지도에 대한 성능 보증은 아니다.

| 항목 | 기존 방식 | 사전 예약 시험 |
|---|---:|---:|
| 양보·우선 통행 결정 | 약 {old_choice:.1f}초 | {new_choice:.1f}초 |
| 두 임무 전체 완료 | 약 {old_duration:.1f}초 | {new_duration:.1f}초 |
| 두 로봇 실제 복도 통과·주문 완료 | 성공 | 성공 |
| 실제 최소 중심 간격 | {baseline['minimum_actual_robot_separation_m']:.3f}m | {data['minimum_actual_robot_separation_m']:.3f}m |
| 충돌 | 없음 | 없음 |

이 사례의 전체 완료 시간 약 {(old_duration-new_duration)/old_duration*100:.1f}% 단축.
전체 완료 시간은 교착 대기만이 아니라 실제 이동·양보 이동·최종 도착 정렬·수령 확인을 포함한다.
개선 사례 개별 완료: Robot 01 {data['completion_times_s']['robot_01']:.1f}초, Robot 02 {data['completion_times_s']['robot_02']:.1f}초.
기존 시간은 저장 Fleet 이력의 센서 wall_time 차이, 새 시험은 요청 전송부터의 단조 시계 계측이다. 비교값은 초 단위 근사치로 해석한다.

기존 증거: _local_only/{baseline_file.name}.
개선 증거: _local_only/{file.name}.

## 변경한 대응
1. 신선한 두 Nav2 계획이 같은 등록 복도를 반대 방향으로 통과하고, 두 로봇 모두 아직 밖에 있을 때 예약을 시작한다.
2. 두 기존 Goal의 일시정지·종료 확인을 받은 뒤 Nav2로 양보 경로를 검증한다. 기존 임무 ID/목적지는 유지한다.
3. 양보 경로는 점유 지도에서 몸체 여유가 확인된 곳이어야 하며 예약한 복도 안으로 돌아 들어가면 거절한다.
4. 양보 로봇이 입구 밖 공간으로 이동하는 동안 우선 로봇도 안전한 범위에서 전진할 수 있다.
5. 상대가 복도를 점유하거나 간격이 0.9m 미만이면 통행 허가를 내지 않는다. 실제 카메라·LiDAR 기반 Semantic Safety/Collision Monitor는 계속 감속·정지한다.
6. 원래 차단 위치를 실제로 지나간 증거 또는 검증된 목적지 도착과 구역 비점유를 확인한 뒤 양보 로봇이 재개한다.

통행 예측은 Fleet가 공유하는 위치·Nav2 경로·등록 통행 구역으로 수행한다. 카메라가 상대 로봇 ID를 새로 판독하거나 복도 끝까지 항상 보는 기능을 추가한 것은 아니다.
센서가 가려지거나 신선하지 않으면 기존 안전 제어가 멈춘다. 공유 정보·센서 검사 없이 속도를 허용하지 않는다.
후진 금지, 최대 0.25m/s, 기존 안전 거리, 최종 도착 기준은 유지한다.

## 첫 시험에서 발견한 순서 오류와 보완
초기 시험에서는 예약용 경로를 계산하는 중 대기가 풀려 YIELD_PROBE_STALE가 반복됐다.
예약 준비 중 대기를 유지하고, 양쪽 현재 request_id의 nav_paused 및 Goal 비활성 확인 후 계획을 요청하도록 수정했다.
확인 응답이 5초 안에 오지 않으면 예약 준비를 중단하고 기존 안전 동작으로 돌아간다.
준비·검증·YIELD 수락까지 대기를 유지하는 회귀 검사를 추가했다.

## 적용 범위·검사
시험용 config/integration/sites/validation_preentry_zones.yaml의 preentry.enabled=true에서만 활성화된다.
개인 기본 운용 및 기존 비교 프로필은 그대로 두었다. 시험은 scripts/start_autonomy.sh --headless --site config/integration/sites/validation_preentry.yaml --people로 재현한다.
개인 전체 회귀 173개 통과(38.22초). 개인 두 패키지 빌드 통과.
팀 원본·Robot 02 제어기 설정 보존, Git commit/push 미실행.
'''
(root/'PERSONAL_CORRIDOR_PREENTRY_TRIAL_20261031.md').write_text(text,encoding='utf-8',newline='\n')
print(json.dumps({'artifact':file.name,'baseline_s':old_duration,'preentry_s':new_duration,'improvement_percent':(old_duration-new_duration)/old_duration*100},indent=2))
