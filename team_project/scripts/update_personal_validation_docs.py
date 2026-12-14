from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'PERSONAL_SITE_INTEGRATION_KO.md'
s=p.read_text(encoding='utf-8')
start=s.index('## 검증의 한계')
s=s[:start]+'''## 현재 실행 구성과 검증
Robot 01은 Rotation Shim + MPPI다. Robot 02 제어기와 팀 원본 패키지는 수정하지 않았다.
개인 기본 operation 지도는 실제 SLAM Toolbox/LiDAR로 저장한 maps/stores/demo_store/team_lidar_complete.yaml이다.
SDF 가구 형상에 의존하는 장애물 정합은 기본 해제했다. 지도 생성 때에도 SDF를 지도 픽셀로 변환하지 않았다.
기본 DB와 임무 상태는 _local_only/sites/demo_lidar_operation 아래로 분리했다.

테이블 도착 허용 오차는 10cm다. 위치추정 오차 여유 3cm를 제외한 내부 정렬 목표는 7cm이며,
2.5mm 정차를 요구하지 않는다. 최종 yaw 제어 목표는 5도, 기존 확인 허용 각도는 0.25rad다.
테이블 목적지 yaw는 해당 변을 바라보는 수직 방향으로 장소별 등록한다.

기존 카페의 실제 지도에서 두 로봇 KITCHEN_PICKUP → LOAD → WAIT_HANDOVER → COMPLETE → 자동 HOME을 검증했다.
190.3초, 물리 정차 오차 Robot 01 7.06cm / Robot 02 5.74cm,
테이블 수직 방향 오차 각각 약 3.02도 / 3.01도였다.
기록: _local_only/serving_trial_20261030_220112.summary.json,
_local_only/metrics/measure_20261030_220050.csv.

별도 validation_cafe 구조에서도 실제 LiDAR SLAM 지도 생성·저장까지 완료했다.
이름이 cafe인 다른 SDF 월드를 지원하되 현재 Gazebo 어댑터의 world 이름 cafe 제약은 남는다.
새 장소의 테이블·주방·HOME·통행 구역·사람 보행 구역은 등록해야 한다. 자동 테이블 인식이나 자동 탐사 완료를 뜻하지 않는다.
지도 생성 시험은 검토한 경유점을 운영자 대신 따라간 것이며, 새로운 production 탐사기를 추가한 것이 아니다.

불확실 트랙 수정과 시나리오별 최신 결과는 PERSONAL_VALIDATION_20261030.md를 참조한다.
과거 로그의 모든 불확실 상태가 오류인 것은 아니다. 가림·관측 유실 때 증거가 없으면 안전 정지를 유지한다.
팀 Backend와 실제 적재/수령 장치는 수정하지 않았고, 종단 시험의 LOAD/COMPLETE/COLLECTED는 운영자 신호를 시험 도구가 대신 전송한다.
'''
s=s.replace('위치 10cm 이내에서는 더 가까이 접근하지 않고 목적지 yaw를 정렬한다. 기존 각도 허용 범위는 변경하지 않는다.','위치·방향의 최종 정렬은 아래 오차 여유 및 yaw 기준을 따른다.')
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'PERSONAL_VALIDATION_20261030.md'
p.write_text('''# 개인 자율주행·사람 시뮬레이션 검증 기록

검증 범위는 개인 cafe_autonomy, Robot 01 Nav2, 사람 시뮬레이터와 개인 실행·시험 설정이다.
Robot 02 제어기와 팀 원본 Gazebo·로봇·SLAM·Backend 패키지는 보존한다. Git commit/push는 하지 않았다.

## 확인된 수정
- Occupancy Map 점유면 기반 정합, 관측 배치 최소 비용 연결, 고유 로봇 ID 재연결.
- 좌표 기준 변경·정합 실패·재획득 시 운동 이력 재설정. 불확실 사유 명시.
- 신선한 LiDAR의 몸체 전체 광선과 실제 재관측으로만 유실 트랙 해소.
- 확인된 정지 가구의 관측 표면을 Costmap/충돌 판단에 반영하여 가상 큰 원이 통로를 막는 문제 수정.
- RGB-D 몸통 픽셀별 3차원 정합. 연결된 LiDAR의 더 가까운 사람 몸체 관측을 버리지 않도록 보수적으로 융합.
- Robot 01 Rotation Shim + MPPI 복원, Nav2 취소 확인 후 최종 위치·yaw 정렬로 인계.
- 도착 허용 10cm, 위치추정 여유 3cm, 내부 위치 목표 7cm, yaw 제어 목표 5도.
- WAIT_COLLECTION과 COLLECTED 분리, request_id/대기 상태/출처 확인, 고객 대기열 우선·빈 대기열 HOME.
- 장소별 지도·목적지·통행 구역·사람 구역·DB/임무 상태 분리, 사람 실행은 --people로 선택.
- 좁은 복도 선점권 유지, 근거리 교착 인식, Nav2 양보 경로 후보를 로봇별 순차 검증.

## 완료된 실행 증거
| 시나리오 | 결과 | 증거 |
|---|---|---|
| 기존 카페 실제 SLAM 지도 생성 | 검토한 9개 경유점, 의자 주변 포함 | maps/stores/demo_store/team_lidar_complete.provenance.json |
| 다른 구조의 지도 실제 SLAM 생성 | 두 방·좁은 연결 복도 포함 10개 경유점 | maps/stores/validation_cafe/lidar_map.provenance.json |
| 실제 지도 양쪽 적재·배달·빈 대기열 HOME | 성공, 190.3초 | _local_only/serving_trial_20261030_220112.summary.json |
| 물리 테이블 정차 | R1 7.06cm/3.02도, R2 5.74cm/3.01도 | _local_only/metrics/measure_20261030_220050.csv |
| 사람 manager 생성·이동·정지·삭제 | 실제 이동 0.539m, 정지 명령 0, 삭제 성공 | _local_only/person_integrated_smoke_20261030.json |
| 삭제한 사람의 유실 이력 | R1 배달 성공, R2 실제 5.912m 이동 후 재관측으로 잔류 해소, 충돌 없음 | _local_only/removed_person_*.json, reobserve_*.json |

추가 실제 사람 안전 시험·복도 조우·다른 지도 서빙 결과는 시험 종료 후 아래에 기록한다.

## 해석 범위
실제 센서 외의 사람 검출 결과나 우회용 cmd_vel을 주입하지 않는다. Gazebo truth는 시험 계측에만 사용한다.
10cm와 방향 오차는 시험에서 측정한 결과이며 임의의 미지 지도에 대한 보증은 아니다.
새 매장의 의미 목적지 등록과 사람 보행 구역 검토는 필요하다. 현재 Gazebo world 이름은 cafe여야 한다.
실제 하드웨어·팀 Backend·적재 장치 연동은 이번 개인 범위 검증에 포함되지 않는다.
과거 76개 트랙은 실행별 ID 집계이며 76개 버그나 76개의 실제 물체가 아니다.
''',encoding='utf-8',newline='\n')
