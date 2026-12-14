import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
out = root / '_local_only'
log = (out / 'person_home_smoke.log').open('w')
child = subprocess.Popen([
    'ros2', 'launch', 'serving_robot_person_simulator', 'people.launch.py',
    'config:=' + str(root / 'ros_ws/src/serving_robot_person_simulator/config/policy_dual.yaml'),
], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
rclpy.init()
node = Node('home_person_smoke')
latest = {}
history = []


def status(msg):
    latest.clear()
    latest.update(json.loads(msg.data))
    history.append({'wall': time.time(), 'status': dict(latest)})


subscription = node.create_subscription(String, '/person_simulator/status', status, 10)
pub = node.create_publisher(String, '/person_simulator/command', 10)


def spin(seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)


def send(action, **fields):
    pub.publish(String(data=json.dumps({'action': action, **fields})))
    spin(1)


report = {}
try:
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline and not latest.get('robot_pose_valid'):
        spin(.5)
    if not latest.get('robot_pose_valid'):
        raise RuntimeError('People manager did not acquire both robot poses: ' + str(latest))
    send('spawn', count=1, mode='legacy')
    spin(3)
    people = latest.get('people', [])
    if not people or people[0].get('position') is None:
        raise RuntimeError('Person was not physically created: ' + str(latest))
    first = people[0]['position']
    send('start', id=1)
    spin(12)
    last = latest['people'][0]['position']
    movement = math.dist(first[:2], last[:2])
    send('stop', id=1)
    spin(2)
    stopped = latest['people'][0]['velocity_cmd'] == 0
    send('cleanup')
    spin(2)
    report = {'actual_gazebo_displacement_m': movement, 'stop_command_zero': stopped,
              'deleted': not latest.get('people'),
              'success': movement > .05 and stopped and not latest.get('people')}
    print(json.dumps(report, indent=2), flush=True)
finally:
    send('cleanup')
    (out / 'person_home_smoke.json').write_text(json.dumps({'report': report, 'history': history}, indent=2))
    os.killpg(child.pid, signal.SIGINT)
    try:
        child.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        child.wait(timeout=5)
    node.destroy_node()
    rclpy.shutdown()
    log.close()
raise SystemExit(0 if report.get('success') else 1)
