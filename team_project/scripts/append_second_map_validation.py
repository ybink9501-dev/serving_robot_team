from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
p=root/'PERSONAL_VALIDATION_20261030.md'
s=p.read_text(encoding='utf-8')+'''

## 別도 구조 지도 서빙 종단 시험
validation_cafe 실제 SLAM 지도에서 KITCHEN_PICKUP 두 건과 빈 대기열 HOME이 187.3초에 완료됐다.
증거: _local_only/serving_trial_20261030_231031.summary.json.
Robot 01 trial-764c14a23d52 → table_A, Robot 02 trial-9e2480cfee0f → table_B.
두 로봇 모두 LOAD/COMPLETE를 해당 request_id에만 적용했다.
물리 정차 오차: R1 7.72cm/수직 방향 2.99도, R2 3.26cm/3.68도.
계측: _local_only/metrics/measure_20261030_230843.csv의 해당 테이블 WAIT_HANDOVER 표본.
R1 주방 경로 계획 실패 1회, R2 회전 누적 제한 후 전진 경로 회복 1회가 있었고, 안전 제한을 해제하지 않고 재시도하여 완료했다.
'''
s=s.replace('## 別도','## 별도')
p.write_text(s,encoding='utf-8',newline='\n')
