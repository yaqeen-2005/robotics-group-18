"""Train a small temporal CNN on recent camera and LiDAR observations."""
import io
import json
import random
import zipfile
from pathlib import Path

import numpy as np
import torch
from torch import nn

ROOT = Path(__file__).parent
ARCHIVE = ROOT / 'training_data' / 'human_risk_v1.zip'
MODEL = ROOT / 'weights' / 'human_risk.pt'
REPORT = ROOT / 'weights' / 'human_risk_training.json'
WINDOW = 8


class HumanRiskCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.network = nn.Sequential(
            nn.Conv1d(4, 16, 3, padding=1), nn.ReLU(),
            nn.Conv1d(16, 16, 3, padding=1), nn.ReLU(),
            nn.Flatten(), nn.Linear(16 * WINDOW, 1), nn.Sigmoid(),
        )

    def forward(self, observations):
        return self.network(observations).flatten()


def generate(count=6000, seed=18, output=ARCHIVE):
    """Create labelled mock windows with an occluded close-range person class."""
    rng = random.Random(seed)
    samples = np.zeros((count, 4, WINDOW), dtype=np.float32)
    labels = np.zeros(count, dtype=np.float32)
    for index in range(count):
        person = index % 2 == 0
        labels[index] = float(person)
        distance = rng.uniform(0.7, 7.0) if person else rng.uniform(0.7, 7.0)
        for tick in range(WINDOW):
            current_distance = max(0.5, distance + (WINDOW - 1 - tick) * rng.uniform(-0.12, 0.12))
            visible = current_distance >= 1.5 and current_distance <= 7.0
            camera = person and visible and rng.random() < 0.88
            lidar = (person or rng.random() < 0.40) and rng.random() < 0.93
            samples[index, :, tick] = (
                float(camera), float(lidar),
                min(current_distance / 7.0, 1.0) if lidar else 1.0,
                float(visible),
            )
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    buffer = io.BytesIO()
    np.savez_compressed(buffer, samples=samples, labels=labels)
    with zipfile.ZipFile(output, 'w', zipfile.ZIP_DEFLATED) as archive:
        archive.writestr('observations.npz', buffer.getvalue())
        archive.writestr('metadata.json', json.dumps({
            'samples': count, 'window_ticks': WINDOW, 'seed': seed,
            'channels': ['camera_person', 'lidar_occupied', 'lidar_range_over_7m', 'camera_range_valid'],
            'camera_valid_range_m': [1.5, 7.0], 'synthetic': True,
        }))
    return output


def train(archive=ARCHIVE, model_path=MODEL, epochs=12, seed=18):
    torch.manual_seed(seed)
    with zipfile.ZipFile(archive) as source:
        data = np.load(io.BytesIO(source.read('observations.npz')))
        samples = torch.from_numpy(data['samples'])
        labels = torch.from_numpy(data['labels'])
    split = int(len(samples) * 0.8)
    model = HumanRiskCNN()
    optimizer = torch.optim.Adam(model.parameters(), lr=0.001)
    for _ in range(epochs):
        model.train()
        for offset in range(0, split, 128):
            prediction = model(samples[offset:offset + 128])
            loss = nn.functional.binary_cross_entropy(prediction, labels[offset:offset + 128])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
    model.eval()
    with torch.no_grad():
        probability = model(samples[split:])
        accuracy = ((probability >= 0.5) == labels[split:].bool()).float().mean().item()
    model_path = Path(model_path)
    model_path.parent.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), model_path)
    report = {'archive': Path(archive).name, 'samples': len(samples),
              'training_samples': split, 'validation_samples': len(samples) - split,
              'epochs': epochs, 'seed': seed, 'validation_accuracy': round(accuracy, 4),
              'synthetic': True}
    REPORT.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return report


class HumanRiskPredictor:
    def __init__(self, model_path=MODEL):
        self.model = HumanRiskCNN()
        self.model.load_state_dict(torch.load(model_path, map_location='cpu', weights_only=True))
        self.model.eval()

    def predict(self, observations):
        values = np.asarray(observations, dtype=np.float32)
        if values.shape != (4, WINDOW):
            raise ValueError('expected four channels over eight ticks')
        with torch.no_grad():
            return float(self.model(torch.from_numpy(values)[None])[0])


if __name__ == '__main__':
    generate()
    print(json.dumps(train(), indent=2))
