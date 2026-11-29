"""Capture the robot camera and run the existing COCO person detector once."""
import json
import os
from pathlib import Path
import sys

import cv2
import numpy as np
from controller import Robot

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'camera'))
from models.human_detection import HumanDetector


robot = Robot()
step_ms = int(robot.getBasicTimeStep())
camera = robot.getDevice('person_camera')
camera.enable(step_ms)

# Allow the camera to receive a rendered frame before inference.
for _ in range(5):
    if robot.step(step_ms) == -1:
        raise RuntimeError('Simulation ended before camera capture')

height, width = camera.getHeight(), camera.getWidth()
frame = np.frombuffer(camera.getImage(), dtype=np.uint8).reshape(height, width, 4)[:, :, :3].copy()
output = ROOT / 'webots' / 'results' / 'person_yolo' / os.environ.get('G18_PERSON_TEST_CASE', 'single')
output.mkdir(parents=True, exist_ok=True)
cv2.imwrite(str(output / 'camera.png'), frame)

detections = HumanDetector().detect(frame)
for detection in detections:
    x1, y1, x2, y2 = map(int, detection.box)
    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
    cv2.putText(frame, f'person {detection.confidence:.2f}', (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
cv2.imwrite(str(output / 'detections.png'), frame)
(output / 'detections.json').write_text(json.dumps([
    {'box_xyxy': detection.box, 'confidence': detection.confidence}
    for detection in detections
], indent=2), encoding='utf-8')
print(f'Person detections: {len(detections)}. Results: {output}', flush=True)
