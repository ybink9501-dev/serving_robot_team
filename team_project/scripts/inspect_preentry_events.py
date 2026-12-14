import sqlite3,json
from pathlib import Path
p=Path('/mnt/f/ROS2/serving_robot_team/team_project/_local_only/sites/validation_preentry/fleet.sqlite3')
db=sqlite3.connect('file:'+str(p)+'?mode=ro',uri=True)
for stamp,event,payload in db.execute("SELECT stamp,event,payload FROM events WHERE event LIKE 'YIELD%' OR event LIKE 'PREENTRY%' ORDER BY id DESC LIMIT 16"):
    print(stamp,event,json.loads(payload))
