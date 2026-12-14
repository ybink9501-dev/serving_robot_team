import json
from pathlib import Path
import time
import urllib.request

deadline = time.monotonic() + 120
while time.monotonic() < deadline:
    try:
        with urllib.request.urlopen('http://127.0.0.1:8765/api/status', timeout=3) as response:
            state = json.load(response)
        if all(state.get('supervisors', {}).get(r, {}).get('nav_ready') and
               state['supervisors'][r].get('map_valid')
               for r in ('robot_01', 'robot_02')):
            print('Both robots have active navigation and map TF.', flush=True)
            break
    except (OSError, ValueError):
        pass
    time.sleep(1)
else:
    raise SystemExit('Robot readiness timed out; no mission sent.')
