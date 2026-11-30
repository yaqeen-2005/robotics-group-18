"""Run the production AMR against seeded final-warehouse traffic in a private Webots instance."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots',default=shutil.which('webots') or r'C:\Program Files\Webots\msys64\mingw64\bin\webots.exe')
    parser.add_argument('--seed',type=int,default=18000)
    parser.add_argument('--deliveries',type=int,default=1)
    parser.add_argument('--seconds',type=int,default=1200,help='Simulation time limit')
    parser.add_argument('--spill',action='store_true')
    parser.add_argument('--first-ready',action='store_true',help='Start when the first outfeed becomes ready')
    parser.add_argument('--mode',choices=('full','geometry','fixed'),default='full')
    parser.add_argument('--port',type=int,default=1287)
    args = parser.parse_args()
    dest = ROOT.parent/'.runtime'/('mission-'+datetime.now(timezone.utc).strftime('%m%d-%H%M%S-%f'))
    for folder in ('config','controllers','protos','textures','localization'):
        shutil.copytree(ROOT/folder,dest/folder,ignore=shutil.ignore_patterns('__pycache__'))
    (dest/'tools').mkdir()
    shutil.copy2(ROOT/'tools/build_integration_world.py',dest/'tools')
    (dest/'worlds').mkdir()
    world = dest/'worlds/final_warehouse.wbt'
    world.write_text((ROOT/'worlds'/world.name).read_text(encoding='utf-8').replace(
        'controller "final_warehouse"','controller "autonomy_observer"'),encoding='utf-8')
    (dest/'controllers/autonomy_observer').mkdir()
    shutil.copy2(ROOT/'tests/autonomy_observer.py',dest/'controllers/autonomy_observer')
    env = dict(os.environ,G18_REPO=str(ROOT.parent),G18_WAREHOUSE_SEED=str(args.seed),
        G18_TRIAL_COUNT=str(args.deliveries),G18_TRIAL_SECONDS=str(args.seconds),
        G18_TRIAL_SPILL=str(int(args.spill)),G18_FIRST_READY=str(int(args.first_ready)),
        G18_COMPARISON=args.mode,PYTHONIOENCODING='utf-8')
    print('Trial:',dest,flush=True)
    with (dest/'webots.log').open('w',encoding='utf-8') as log:
        proc = subprocess.run([args.webots,'--batch','--minimize','--mode=fast','--no-rendering',
            '--stdout','--stderr',f'--port={args.port}',str(world)],env=env,stdout=log,stderr=subprocess.STDOUT)
    if not (dest/'trial.json').exists():
        raise SystemExit(f'No trial result. See {dest / "webots.log"}')
    result = json.loads((dest/'trial.json').read_text())
    print(result)
    return 0 if result['passed'] and proc.returncode==0 else 1


if __name__=='__main__':
    sys.exit(main())
