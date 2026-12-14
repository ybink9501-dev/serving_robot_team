from pathlib import Path
import json
root=Path('F:/ROS2/serving_robot_team/team_project')
probes=sorted((root/'_local_only').glob('uncertainty_runtime_20261030_*.json'))
probe_path=probes[-1]
probe=json.loads(probe_path.read_text())
smoke=json.loads((root/'_local_only/person_integrated_smoke_20261030.json').read_text())
text='''# 불확실 이력 관련 개인 코드 수정 — 2026-10-30

## 범위와 판정
수정은 개인 cafe_autonomy의 dynamic_policy.py, dynamic_obstacles.py와 개인 회귀 테스트에 한정한다.
과거 불확실 트랙 76개는 실행별 ID 집계이며, 물체 76개나 버그 76개를 뜻하지 않는다.
관측 유실 후 빈 공간을 확인하지 못해 유지하는 불확실 상태는 필요한 안전 동작이다.
실제 장애물은 불확실 이력만으로 삭제하지 않는다. 안전 거리·속도·정지 한계는 변경하지 않았다.

## 수정 항목
| 문제 | 변경 | 재현·보호 검증 |
|---|---|---|
| 근처 물체를 순서대로 연결하면서 기존 ID가 고아로 남음 | 센서 배치 전체에서 기존 연결을 우선하고 총 이동량을 최소화하는 할당 | 두 트랙이 세 개로 늘어나는 실패를 재현, 가까운 물체의 불필요한 ID 교환도 검증 |
| 정합 실패 때 이전 이동 속도·정지 이력을 재사용 | 속도·관측 이력·정지 기준점을 초기화하고 이유 기록 | invalid reference 전후 속도·정지 판정 검증 |
| 관측 유실 후 재관측 시 오래된 속도·타이머가 남음 | 새 관측 구간으로 이동 판정 재시작 | 관측 공백 뒤 재획득 검증 |
| 좌표 기준이 바뀌면 좌표 오프셋을 실제 속도로 오인 | motion_reference 변경 시 이력 초기화 | registered world → map 전환 검증 |
| 음수 지도 셀 좌표를 int로 잘라 지도 경계 셀로 오인 | floor로 셀 번호 계산 | 지도 왼쪽 바깥 -0.01m 관측 보존 검증 |
| 오래된 LiDAR로 유실 트랙 삭제 가능 | 수신 시각과 ROS stamp 유효성 검사 | 오래된 scan으로 사람 삭제 불가 |
| 중앙 광선 하나가 비면 몸체 전체가 사라진 것으로 오인 | 트랙 반경에 걸친 광선 묶음과 시야·최대거리 확인 | 중앙 틈, 부분 시야, 거리 한계 보호 검증 |
| 상대 로봇의 위치가 바뀌면 다른 ID가 생기거나 이전 위치에 잔류 | TF의 로봇 고유 entity_id로 재연결, 신선한 TF의 실제 이동 증거로만 이전 트랙 해소 | 재관측 점프·stale TF 보호 검증 |
| 불확실 이유가 로그에 없어 사후 추정에 의존 | uncertainty_reason과 motion_reference/entity_id 기록 | 정합 기준 없음·관측 유실 사유와 정상 복귀 시 해제 검증 |

새 회귀 테스트는 tests/integration/test_uncertainty_regressions.py에 있다.
변경 전 첫 시험에서 6개 실패·1개 통과로 버그를 재현했고, 수정 후 추가 보호 조건까지 포함했다.
최종 개인 전체 테스트: 130개 통과. 개인 cafe_autonomy 빌드 성공.

## 실제 실행 확인
Gazebo 가구 형상을 사용하지 않는 Occupancy Map 전용 프로필에서 두 로봇의 지도 정합·트랙 상태·원인 필드를 관측했다.
아래 수치는 이번 실행의 트랙 샘플 집계이며 물체 수나 전체 운행의 안전 보증이 아니다.
'''
text+='\n최신 증거: `'+str(probe_path.relative_to(root))+'`\n\n'
text+='| 로봇 | 승인된 지도 정합 샘플 | 트랙 샘플 | 불확실 샘플 | 정지 물체 판정 샘플 | 원인 필드 누락 |\n|---|---:|---:|---:|---:|---:|\n'
for r,s in probe['summary'].items():
    text+=f"| {r} | {s['accepted_map_registration_samples']} | {s['track_samples']} | {s['uncertain_samples']} | {s['stationary_samples']} | {s['missing_reason_fields']} |\n"
text+='\n사람 시뮬레이터 실험 결과: `'+json.dumps(smoke.get('report',{}),ensure_ascii=False)+'`\n'
text+='''
## 남은 검증
과거 76개 트랙을 실제 물체와 모두 일대일 대응하여 해소했다는 뜻은 아니다.
가려짐·유실 때문에 현재 증거가 부족한 트랙은 계속 불확실로 남아야 한다.
좁은 복도 마주침, 사람 근접 감속·정지·우회·재출발 및 다른 실제 SLAM 지도에서의 종단 시험은 별도다.
합성 지도에서 빠진 의자가 장애물로 남아 주행을 막는 문제도 이번 불확실 버그 수정과 구분한다.

## 되돌리기
이번 변경의 대상은 개인 dynamic_policy.py/dynamic_obstacles.py 및 신규 회귀 테스트다.
기존 개인 변경이 함께 있으므로 파일 전체를 Git HEAD로 덮어쓰지 말고 이번 diff만 역적용한다.
운행 설정·지도·팀 원본·Robot 02 제어기 설정은 이번 버그 수정에서 바꾸지 않았다.
'''
(root/'PERSONAL_UNCERTAINTY_FIXES_20261030.md').write_text(text,encoding='utf-8',newline='\n')
p=root/'PERSONAL_SITE_INTEGRATION_KO.md'
s=p.read_text(encoding='utf-8')
s=s.replace('현재 Robot 01 integration 설정의 FollowPath는 MPPIController 직접 연결이다.\nRotation Shim은 이 설정에 연결되어 있지 않다. 팀 navigation 원본의 Rotation Shim + RPP와 혼동하지 않는다.\n따라서 개인의 과거 MPPI + Rotation Shim 구성이 현재 실행에도 그대로 보존됐다고 주장할 수 없다.\n이번 범용화 작업에서 제어기 플러그인을 임의 교체하지 않았으며, 과거 개인 구성과의 차이는 별도 복원 검토 항목이다.',
'''초기 확인에서는 Robot 01 integration 설정이 MPPI 직접 연결이었으나, 후속 승인 작업에서 Rotation Shim + MPPI 연결을 복원했다.
Robot 01의 FollowPath는 Rotation Shim이며 primary_controller는 MPPI다. Robot 02 제어기와 팀 원본은 유지했다.
기존 데모 형상 조건에서 두 로봇의 테이블 이동·수령 확인·완료를 약 33.9초에 검증했다.
이 결과를 Occupancy Map 전용 주행이나 사람 안전 대응 합격으로 확대하지 않는다.''')
s+='\n불확실 이력 관련 후속 수정·최종 검증은 PERSONAL_UNCERTAINTY_FIXES_20261030.md를 참조한다.\n'
p.write_text(s,encoding='utf-8',newline='\n')
print(json.dumps({'document':'PERSONAL_UNCERTAINTY_FIXES_20261030.md','probe_success':probe['success'],'person_report':smoke.get('report',{})},ensure_ascii=False))
