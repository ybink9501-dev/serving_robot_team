import json
from pathlib import Path
import numpy as np
import torch
from ultralytics import YOLO

root = Path('/mnt/f/ROS2/serving_robot_team/team_project')
device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
model = YOLO(str(root / '_local_only/models/yolo11n.pt'))
result = model.predict(np.zeros((240, 320, 3), dtype=np.uint8), device=device,
                       classes=[0], verbose=False)
report = {'torch': torch.__version__, 'device': device,
          'gpu': torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
          'empty_image_detections': len(result[0].boxes)}
(root / '_local_only/perception_environment.json').write_text(json.dumps(report, indent=2))
print(json.dumps(report, indent=2), flush=True)
