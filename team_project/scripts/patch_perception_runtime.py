from pathlib import Path

root = Path('F:/ROS2/serving_robot_team/team_project')
path = root / 'ros_ws/src/cafe_autonomy/cafe_autonomy/rgbd_people.py'
text = path.read_text(encoding='utf-8')
text = text.replace("self.model=YOLO(weights);self.tf=Buffer();self.listener=TransformListener(self.tf,self)",
    """requested = self.declare_parameter('device', 'auto').value
        self.device = ('cuda:0' if torch.cuda.is_available() else 'cpu') if requested == 'auto' else requested
        self.get_logger().info('YOLO inference device: ' + str(self.device))
        self.model=YOLO(weights);self.tf=Buffer();self.listener=TransformListener(self.tf,self)""")
assert "device='cpu'" in text
text = text.replace("device='cpu'", "device=self.device")
path.write_text(text, encoding='utf-8', newline='\n')
(root / 'requirements-perception.txt').write_text(
    'numpy==1.26.4\nopencv-python==4.10.0.84\n'
    'ultralytics==8.3.203\ntorch==2.6.0\ntorchvision==0.21.0\n',
    encoding='utf-8', newline='\n')
(root / 'scripts/setup_perception.sh').write_text('''#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python3 -m venv --system-site-packages "$ROOT/_local_only/venv"
"$ROOT/_local_only/venv/bin/python" -m pip install -r "$ROOT/requirements-perception.txt"
"$ROOT/_local_only/venv/bin/python" -m pip check
''', encoding='utf-8', newline='\n')
print('Prepared reproducible perception setup and automatic GPU selection.')
