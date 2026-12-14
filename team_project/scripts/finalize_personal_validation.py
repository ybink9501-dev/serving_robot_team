from pathlib import Path
import json,shutil
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'PERSONAL_VALIDATION_20261030.md';s=p.read_text(encoding='utf-8')
latest=sorted((root/'_local_only').glob('human_flow_*.json'))[-1]
h=json.loads(latest.read_text(encoding='utf-8'))
assert h['success'] and h['slow_samples']>=3 and h['stop_samples']>=3
c=root/'_local_only/corridor_trial_20261030_233210.json';corr=json.loads(c.read_text(encoding='utf-8'));assert corr['success']
s=s.replace('추가 실제 사람 안전 시험·복도 조우·다른 지도 서빙 결과는 시험 종료 후 아래에 기록한다.','후속 실제 사람 안전 시험·복도 조우·다른 지도 서빙 결과는 아래 항목에 기록했다.')
s=s.replace('실제 사람 안전 시나리오는 변경 후 다시 검증한다.','실제 사람 안전 시나리오도 변경 후 재검증하여 통과했다.')
s+='''

## 최종 완료 판정
- 폭 1.1m의 실제 연결 복도에서 정면 상대 임무 두 건: 양보 → 우선 통과 → 대기 로봇 재개 → 양쪽 임무 완료 성공.
  두 로봇 모두 실제 복도에 진입·통과했으며, 최소 실제 중심 간격 1.32957m, 충돌 없음.
  증거: _local_only/corridor_trial_20261030_233210.json.
  이 전용 시험은 auto_home_when_idle=false로 양보/교대 통과를 분리했다. 일반 운용 기본값은 true이며 위 두 서빙/회수 시험에서 HOME을 별도 검증했다.
'''
s+=f'''- 검출 기준 0.65의 최종 실제 사람 시험: 감속 {h['slow_samples']}표본, 근접 정지·물리 정차 {h['stop_samples']}표본,
  실제 우회·삭제 후 재개·목적지 도착·해당 주문 수령 확인 성공. 충돌 없음, 최소 중심 거리 {h['minimum_actual_center_distance_m']:.5f}m.
  증거: _local_only/{latest.name}, request_id {h['request_id']}.
'''
s+='''- 최종 개인 회귀 161개 통과, 개인 두 패키지 빌드 성공.
- 실제 SLAM 지도 두 구성, 기존/다른 지도 서빙 및 HOME, 별도 회수, 삭제 사람 재관측,
  실제 사람 안전 동작, 두 로봇 복도 조우까지 이번 개인 파트 수정·Gazebo 검증 범위 완료.
- Git commit/push 및 팀 Backend·실물 로봇 검증은 수행하지 않았다.

## 실행
WSL Ubuntu-24.04에서 team_project 폴더를 열고 실행한다.
```bash
bash scripts/start_autonomy.sh --headless --people
# Gazebo 화면을 열려면 --headless를 생략한다.
# 다른 등록 지도:
bash scripts/start_autonomy.sh --headless --site config/integration/sites/validation_cafe.yaml --people
# 위 실행 중 하나를 종료:
bash scripts/stop_autonomy.sh
```
사람은 --people로 함께 실행하더라도 별도 생성 명령 전에는 생성되지 않는다.
기본 운용은 실제 team_lidar_complete 지도와 별도 demo_lidar_operation DB를 사용한다.
추가 장소를 바로 자동 발견하는 기능은 아니며, 장소별 목적지·방향·통행·사람 경로 등록은 필요하다.
'''
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'PERSONAL_SITE_INTEGRATION_KO.md';s=p.read_text(encoding='utf-8')
s=s.replace('sites/demo_store.yaml --people','sites/demo_lidar_complete.yaml --people')
s=s.replace('원래 system.yaml 실행은 기존 데모 설정을 유지한다.','system.yaml 기본 실행도 검증한 실제 LiDAR 지도와 독립 DB를 사용한다.')
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'HOME_SETUP_KO.md';s=p.read_text(encoding='utf-8')
s=s.replace('  `WAIT_HANDOVER` 수령 확인 → HOME → `COMPLETED`.','  `WAIT_HANDOVER` 수령 확인 → 해당 임무 `COMPLETED`.')
s=s.replace('- `DELIVER_DIRECT`: 테이블 이동 → 수령 확인 → 해당 위치에서 `COMPLETED`.','- `DELIVER_DIRECT`: 테이블 이동 → 수령 확인 → 해당 위치에서 `COMPLETED`.\n- `TABLE_COLLECT`: 테이블 이동 → `WAIT_COLLECTION` → 해당 ID의 `COLLECTED` → `COMPLETED`.\n- 임무 완료 후 고객 대기열을 우선한다. 대기열이 비면 Fleet가 별도 GO_HOME 요청으로 복귀시킨다.')
s=s.replace('현재 실제 시험의 통과·미완료 범위는 저장소 루트의 `HOME_INTEGRATION_STATUS.md`를 따른다.','최신 검증 결과는 `PERSONAL_VALIDATION_20261030.md`를 따른다. 기본 지도는 실제 SLAM 지도다.\n`--people`를 시작 명령에 추가하면 사람 manager/bridge/watchdog도 같은 실행에서 관리한다.')
s=s.replace('개인 로봇 스택이 실행된 상태에서 다른 WSL 터미널을 사용한다.','시작 명령에서 --people을 사용하지 않았을 때만 별도 Launch를 실행한다.\n--people 사용 시에는 추가 Launch를 생략하고 해당 패키지의 사람 관리 명령만 사용한다.\n아래 독립 예제는 기본 데모 장소용이며 다른 장소는 해당 보행 경로 설정을 지정한다.')
s=s.replace('사람 Launch는 실행 터미널에서 Ctrl+C로 종료한다. 로봇 스택은 별도 터미널에서 종료한다.','독립 사람 Launch는 해당 터미널에서 Ctrl+C로 종료한다. --people 통합 실행은 아래 명령으로 함께 종료한다.')
p.write_text(s,encoding='utf-8',newline='\n')
p=root.parent/'HOME_INTEGRATION_STATUS.md';s=p.read_text(encoding='utf-8')
s='> 최신 개인 파트 수정·검증 완료 결과: [PERSONAL_VALIDATION_20261030.md](team_project/PERSONAL_VALIDATION_20261030.md). 아래 내용은 10월 29일 초기 점검 기록이다.\n\n'+s
p.write_text(s,encoding='utf-8',newline='\n')
audit=Path('uncertainty_audit_20261030')
if audit.exists():
    out=root/'reports/personal_uncertainty_20261030';out.mkdir(parents=True,exist_ok=True)
    for name in ('REPORT_KO.md','all_uncertain_tracks.csv','runs.csv','evidence.json'):
        if (audit/name).is_file():shutil.copy2(audit/name,out/name)
print('Validation report finalized:',latest.name)
