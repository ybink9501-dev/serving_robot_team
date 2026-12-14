from pathlib import Path
import subprocess
import sys

root=Path('/mnt/f/ROS2/serving_robot_team/team_project')
scenario=str(root/'scripts/person_scenario.py')
subprocess.run([sys.executable,scenario,'spawn','--relative-to','robot_02','--distance','1.3'],check=True)
try:
    result=subprocess.run([sys.executable,str(root/'scripts/human_acceptance.py')])
finally:
    subprocess.run([sys.executable,scenario,'clear'],check=True)
raise SystemExit(result.returncode)
