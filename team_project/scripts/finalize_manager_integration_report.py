from pathlib import Path
import json
root=Path('F:/ROS2/serving_robot_team/team_project')
matching=[]
for file in (root/'_local_only').glob('corridor_trial_20261031_*.json'):
    data=json.loads(file.read_text(encoding='utf-8'))
    if data.get('success') and data['request_ids']['robot_01']=='corridor-8f226c5fda48':matching.append((file,data))
assert len(matching)==1
file,data=matching[0]
p=root/'PERSONAL_MANAGER_INTEGRATION_20261031.md';s=p.read_text(encoding='utf-8')
s=s.replace('개인 전체 검사 166개 통과(38.36초)', '최종 개인 전체 검사 168개 통과(42.34초)')
s=s.replace('실제 빈 복도 조우 회귀 결과는 아래에 추가 기록한다.', '실제 빈 복도 조우 회귀 결과는 아래에 기록했다.')
s+='''

## 회귀 중 추가 확인한 양보 조기 재개 원인
실패 증거: _local_only/corridor_trial_20261031_220033.json 및 해당 Fleet DB 영구 이벤트.
우선 Robot 02 초기 x=5.65959475는 통행 구역 확장 경계 x=5.65보다 0.00959m 바깥이었다.
양보 Robot 01이 YIELD_WAIT에 도착하자 기존 코드는 이를 ‘우선 로봇이 구역을 벗어남’으로 판단했다.
하지만 우선 로봇은 아직 시작 위치에 있었고, 통과를 시작하기 전이었다.
그 상태에서 Robot 01이 원래 목표로 재개하여 복도가 막혀 있는 동안 계획 실패를 반복하고 GOAL_RETRY_EXHAUSTED가 됐다.
이는 사람 분류 실패와 별개의 Fleet 통행 상태 판정 오류다.

수정: 양보 시작 때 우선 로봇과 원래 차단 로봇의 위치를 저장한다.
구역 비점유·목적지 간격·센서 신선도 조건에 더해, 우선 로봇이 원래 차단 위치를 접근 방향으로 지나
기존 로봇 간격 0.9m만큼 벗어났는지 확인한다. 다른 방향의 경로는 실제 목표 도착·행동 종료 확인을 대안으로 사용한다.
수정 파일: cafe_autonomy/fleet.py, yield_policy.py. 실제 실패 좌표의 전·후·측면 이동을 test_yield_passage_gate.py에서 검증했다.
'''
s+=f'''
수정 후 실제 복도 시험: 성공, 두 로봇 모두 실제 복도 통과·각 주문 완료, 충돌 없음.
최소 실제 중심 간격 {data['minimum_actual_robot_separation_m']:.5f}m.
증거: _local_only/{file.name}.

## 최종 판정
정식 사람 manager의 생성·이동·정지·삭제 → 두 로봇 인식/추적 → Robot 01 안전 제어·동일 임무 완료 연결을 확인했다.
실제 빈 복도 양보/교대 통과도 최종 수정으로 재검증했다.
개인 전체 회귀 168개, 두 개인 패키지 빌드 통과. 시험 세션은 종료한다.
팀 원본 및 Robot 02 제어기 설정 보존, Git commit/push 미실행.
'''
p.write_text(s,encoding='utf-8',newline='\n')
print(file.name)
