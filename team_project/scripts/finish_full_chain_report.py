from pathlib import Path
p=Path(r'F:\ROS2\serving_robot_team\team_project\PERSONAL_FULL_CHAIN_AUDIT_20261101.md')
s=p.read_text(encoding='utf-8').replace('복도 재시험 최종 결과와 종료 확인은 아래에 추가한다.','''## 복도 재시험과 종료

`_local_only/corridor_trial_20261101_002133.json`: 성공, 오류 없음. 수동 통로 등록 없이 `map_corridor_1` 추출, Robot 02 선도착 우선권(FIRST_ARRIVAL)과 실제 진입 순서 02→01 일치. 주문 수신 번호는 Robot 01=3, Robot 02=4였지만 선도착 Robot 02가 우선했다. 두 주문 완료, 실제 최소 중심 간격 1.313990m, 접촉 없음.

시험 런타임은 stop_autonomy.sh로 종료했고 runtime.json 제거 및 소유 Gazebo/Explorer 잔류 여부를 확인했다. 다음 기본 실행은 system.yaml의 기존 demo_lidar_operation 프로필을 사용한다. 시험용 장소 선택은 기본 설정을 변경하지 않았다.

결론: 개인 서빙·사람·교행 체인은 이번 재시험에서 통과했다. 새 자동 매핑 지도의 전체 완성·목적지 인계는 미통과이며, 이를 해결했다고 보고하지 않는다.''')
p.write_text(s,encoding='utf-8')
