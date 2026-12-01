"""Run the robot-camera person test at several distances and viewing angles."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'worlds' / 'person_yolo_test.wbt'
TEMP_WORLD = ROOT / 'worlds' / '.person_yolo_sweep.wbt'
OUTPUT = ROOT / 'results' / 'person_yolo'
WEBOTS = Path(os.environ.get('WEBOTS_EXE', r'C:\Program Files\Webots\msys64\mingw64\bin\webots.exe'))

CASES = (
    ('near_2m', 2, 0, 0),
    ('middle_3_5m', 3.5, 0, 0),
    ('far_5m', 5, 0, 0),
    ('front_facing', 3.5, 0, 3.14159265),
    ('side_facing', 3.5, 0, 1.57079633),
    ('off_axis', 3.5, 1.5, 0),
)


def main():
    template = WORLD.read_text(encoding='utf-8')
    original = 'DEF TEST_PERSON Robot {\n  translation 3.5 0 0\n'
    if template.count(original) != 1:
        raise RuntimeError('Test person placement changed in the source world')
    if not WEBOTS.is_file():
        raise FileNotFoundError(WEBOTS)

    previews = []
    for index, (name, x, y, yaw) in enumerate(CASES):
        folder = OUTPUT / name
        folder.mkdir(parents=True, exist_ok=True)
        result = folder / 'detections.json'
        result.unlink(missing_ok=True)
        placement = f'DEF TEST_PERSON Robot {{\n  translation {x} {y} 0\n  rotation 0 0 1 {yaw}\n'
        TEMP_WORLD.write_text(template.replace(original, placement), encoding='utf-8')
        environment = os.environ.copy()
        environment['G18_PERSON_TEST_CASE'] = name
        log = folder / 'webots.log'
        with log.open('w', encoding='utf-8') as output:
            process = subprocess.Popen(
                [str(WEBOTS), '--batch', '--minimize', '--mode=fast', '--stdout', '--stderr',
                 f'--port={1300 + index}', str(TEMP_WORLD)],
                stdout=output, stderr=subprocess.STDOUT, env=environment,
            )
            try:
                deadline = time.monotonic() + 90
                while not result.exists() and time.monotonic() < deadline:
                    if process.poll() is not None:
                        break
                    time.sleep(0.5)
            finally:
                process.terminate()
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        if not result.exists():
            raise RuntimeError(f'{name} failed. See {log}')
        detections = json.loads(result.read_text(encoding='utf-8'))
        print(name, len(detections), [round(item['confidence'], 3) for item in detections], flush=True)
        preview = cv2.imread(str(folder / 'detections.png'))
        preview = cv2.resize(preview, (480, 360))
        label = name.replace('_', ' ')
        cv2.putText(preview, label, (12, 340), cv2.FONT_HERSHEY_SIMPLEX,
                    0.75, (255, 255, 255), 2)
        previews.append(preview)

    contact_sheet = np.vstack((np.hstack(previews[:3]), np.hstack(previews[3:])))
    sheet_name = 'close_contact_sheet.png' if CASES[0][0].startswith('close_') else 'contact_sheet.png'
    cv2.imwrite(str(OUTPUT / sheet_name), contact_sheet)

    TEMP_WORLD.unlink(missing_ok=True)


if __name__ == '__main__':
    try:
        main()
    finally:
        TEMP_WORLD.unlink(missing_ok=True)
