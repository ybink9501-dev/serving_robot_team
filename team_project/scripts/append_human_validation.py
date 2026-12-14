from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'PERSONAL_VALIDATION_20261030.md'
s=p.read_text(encoding='utf-8')+'''

## 실제 사람 안전 종단 시험
증거: _local_only/human_flow_20261030_231007.json, request_id human-flow-ecb8a9ba511e.
실제 YOLO/RGB-D·LiDAR 관측으로 SLOW 3표본, STOP 및 최종 속도 0/물리 정차 8표본을 확인했다.
로봇이 실제 사람 모델 옆을 지나간 후 삭제, 재출발, WAIT_HANDOVER 도착, 해당 ID의 COMPLETE 수락까지 성공했다.
충돌 없음, 실제 로봇·사람 중심 최소 거리 0.90295m. 별도 DETOUR 이벤트 없이 Nav2의 경로 회피로 통과했다.
시험용 사람 이동은 Gazebo 직접 서비스로 실제 경과 시간에 맞춰 연속 이동한다.
이전 CLI 반복 호출은 명령 소요 시간이 누적되어 로봇이 사람 도착 전에 먼저 지나가는 시험 문제가 있었다.
이전 실패 기록도 _local_only/human_flow_*.json에 보존한다.
'''
p.write_text(s,encoding='utf-8',newline='\n')
p=root/'PERSONAL_UNCERTAINTY_FIXES_20261030.md'
s=p.read_text(encoding='utf-8')
s='> 후속 실제 지도·물리 정차·사람 시험 및 최신 테스트 결과는 PERSONAL_VALIDATION_20261030.md를 기준으로 한다. 아래 수치와 미완료 목록은 첫 수정 배치 당시의 기록이다.\n\n'+s
p.write_text(s,encoding='utf-8',newline='\n')
