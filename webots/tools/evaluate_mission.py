"""Compare a private Webots trial's onboard estimates against its evaluation trace."""
import argparse
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path


def evaluate(folder):
    def rows(pattern):
        path, = folder.glob(pattern)
        with path.open(newline='') as stream:
            return list(csv.DictReader(stream))

    motion = rows('results/missions/*/motion.csv')
    truth = [r for r in rows('results/final/*/ground_truth.csv') if r['id']=='TRANSPORT_ROBOT']
    events_path, = folder.glob('results/final/*/events.jsonl')
    events = [json.loads(line) for line in events_path.read_text().splitlines()]
    recoveries = [e['time'] for e in events if e['event'] in ('spill_rescued','robot_stuck_reset')]
    autonomous = [r for r in motion if r['phase']!='Manual']
    stamps = [float(r['time_s']) for r in autonomous]
    err, angles, previous = [], [], None
    travelled = 0.
    for row in truth:
        t = float(row['time_s'])
        if not stamps or not stamps[0]<=t<=stamps[-1]:
            continue
        i = bisect_left(stamps,t)
        sample = min(autonomous[max(0,i-1):i+1],key=lambda s:abs(float(s['time_s'])-t))
        xy = float(row['x_m']),float(row['y_m'])
        if previous and not any(previous[0]<r<=t for r in recoveries):
            travelled += math.dist(xy,previous[1])
        previous = t,xy
        if abs(t-float(sample['time_s']))<=.15:
            err.append(math.dist(xy,(float(sample['x_est_m']),float(sample['y_est_m'])))**2)
            angles.append(math.remainder(float(row['yaw_rad'])-float(sample['yaw_est_rad']),math.tau)**2)
    rms = lambda values: math.sqrt(sum(values)/len(values)) if values else None
    loaded = [r for r in autonomous if r['phase']=='Travel to delivery' and r['cargo']!='empty']
    accel = sorted(abs(float(r['encoder_accel_m_s2'])) for r in loaded)
    by_order = {}
    for order in sorted({r['order'] for r in loaded}):
        samples = [r for r in loaded if r['order']==order]
        accelerations = sorted(abs(float(r['encoder_accel_m_s2'])) for r in samples)
        by_order[order] = dict(profile=samples[0]['cargo'], samples=len(samples),
            travel_phase_span_s=float(samples[-1]['time_s'])-float(samples[0]['time_s']),
            peak_speed_m_s=max(abs(float(r['encoder_m_s'])) for r in samples),
            peak_turn_rad_s=max(abs(float(r['encoder_rad_s'])) for r in samples),
            p95_accel_m_s2=accelerations[math.ceil(.95*len(samples))-1])
    return dict(loaded_orders=by_order,trial=json.loads((folder/'trial.json').read_text()),travel_m=travelled,
                loaded_samples=len(loaded),loaded_peak_accel_m_s2=max(accel,default=None),
                loaded_p95_accel_m_s2=accel[math.ceil(.95*len(accel))-1] if accel else None,
                loaded_peak_turn_rad_s=max((abs(float(r['encoder_rad_s'])) for r in loaded),default=None),
                aligned_samples=len(err),position_rmse_m=rms(err),heading_rmse_rad=rms(angles),
                peak_encoder_accel_m_s2=max((abs(float(r['encoder_accel_m_s2'])) for r in autonomous),default=None))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials',nargs='+',type=Path)
    for trial in parser.parse_args().trials:
        print(json.dumps(dict(folder=str(trial),**evaluate(trial)),indent=2))
