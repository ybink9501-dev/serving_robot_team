from pathlib import Path
root=Path('F:/ROS2/serving_robot_team/team_project')
for name in ('config/integration/system.yaml','config/integration/sites/demo_store.yaml'):
    p=root/name;s=p.read_text(encoding='utf-8')
    p.write_text(s.replace('serving_robot_person_simulator/config/policy.yaml','serving_robot_person_simulator/config/policy_dual.yaml'),encoding='utf-8',newline='\n')
p=root/'PERSONAL_SITE_INTEGRATION_KO.md'
with p.open('a',encoding='utf-8') as f:
    f.write('''
## 현재 기술 구성 확인
현재 Robot 01 integration 설정의 FollowPath는 MPPIController 직접 연결이다.
Rotation Shim은 이 설정에 연결되어 있지 않다. 팀 navigation 원본의 Rotation Shim + RPP와 혼동하지 않는다.
따라서 개인의 과거 MPPI + Rotation Shim 구성이 현재 실행에도 그대로 보존됐다고 주장할 수 없다.
이번 범용화 작업에서 제어기 플러그인을 임의 교체하지 않았으며, 과거 개인 구성과의 차이는 별도 복원 검토 항목이다.
현재 operation 지도는 TEAM map_meta.yaml이 synthetic으로 명시한 map.pgm이며 새 SLAM 산출물이 아니다.
mapping 모드 코드에 slam_toolbox 실행이 있는 것과 실제 SLAM 지도 생성 완료는 별개다.
''')
source=(root/'_local_only/person_smoke.py').read_text()
start=source.index('log = ');end=source.index('rclpy.init()')
source=source[:start]+source[end:]
source=source.replace("'person_home_smoke.json'","'person_integrated_smoke_20261030.json'")
start=source.index('    os.killpg(child.pid, signal.SIGINT)');end=source.index('    node.destroy_node()',start)
source=source[:start]+source[end:]
source=source.replace('    log.close()\n','')
(root/'_local_only/person_integrated_smoke.py').write_text(source,encoding='utf-8')
print('Dual robot people policy selected; integrated smoke prepared')
