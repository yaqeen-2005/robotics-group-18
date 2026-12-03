"""Run the production AMR against seeded final-warehouse traffic in a private Webots instance."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots',default=shutil.which('webots') or r'C:\Program Files\Webots\msys64\mingw64\bin\webots.exe')
    parser.add_argument('--seed',type=int,default=18000)
    parser.add_argument('--deliveries',type=int)
    demos = json.loads((ROOT/'config/demonstrations.json').read_text())
    parser.add_argument('--world',choices=list(demos),help='Run a dedicated demonstration from a fresh start')
    parser.add_argument('--seconds',type=int,help='Simulation time limit (default 1200 per staged demonstration order)')
    parser.add_argument('--spill',action='store_true')
    parser.add_argument('--first-ready',action='store_true',help='Start when the first outfeed becomes ready')
    parser.add_argument('--operator', action='store_true', help='Observe a survey and deliveries dispatched through the operator console')
    parser.add_argument('--mode',choices=('full','geometry','fixed','uniform'),default='full')
    parser.add_argument('--compact',choices=('clearance','handling','gate','spill','no-route'),
                        help='Run a controlled experiment in the compact world')
    parser.add_argument('--profile',choices=('standard','wide','long','fragile','heavy'))
    parser.add_argument('--dock',choices=('D01','D02'),default='D01')
    parser.add_argument('--port',type=int,default=1287)
    parser.add_argument('--record',type=Path,help='Write the private trial folder path for batch evaluation')
    args = parser.parse_args()
    if args.world and (args.compact or args.spill):
        parser.error('Choose a dedicated world or an isolated control trial')
    count = len(demos.get(args.world,{}).get('sequence',[None]))
    if args.seconds is None:
        args.seconds = 1200*count
    if args.deliveries is None:
        args.deliveries = count
    short_adaptive_trial = args.world == 'demo_adaptive_traffic' and 1 <= args.deliveries <= count
    if args.world and 'sequence' in demos[args.world] and args.deliveries!=count and not short_adaptive_trial:
        parser.error('A dedicated sequence must run through its final order')
    if args.profile and not args.compact:
        parser.error('--profile requires --compact')
    if args.compact and (args.spill or args.deliveries != 1):
        parser.error('Compact trials run one job. Select --compact spill for spill recovery.')
    profile = args.profile or ('fragile' if args.compact=='handling' else 'wide' if args.compact=='clearance' else 'standard')
    runtime = ROOT.parent/'.runtime'
    runtime.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime('%m%d-%H%M%S-%f')
    dest = Path(tempfile.mkdtemp(prefix=f'mission-{stamp}-', dir=runtime))
    for folder in ('config','controllers','protos','textures','localization'):
        shutil.copytree(ROOT/folder,dest/folder,ignore=shutil.ignore_patterns('__pycache__'))
    if args.record:
        args.record.write_text(str(dest),encoding='utf-8')
    (dest/'tools').mkdir()
    shutil.copy2(ROOT/'tools/build_integration_world.py',dest/'tools')
    (dest/'worlds').mkdir()
    world = dest/'worlds'/((args.world or ('compact_control' if args.compact else 'final_warehouse'))+'.wbt')
    world.write_text((ROOT/'worlds'/world.name).read_text(encoding='utf-8').replace(
        'controller "final_warehouse"','controller "autonomy_observer"'),encoding='utf-8')
    (dest/'controllers/autonomy_observer').mkdir()
    shutil.copy2(ROOT/'tests/autonomy_observer.py',dest/'controllers/autonomy_observer')
    env = dict(os.environ,G18_REPO=str(ROOT.parent),G18_WAREHOUSE_SEED=str(args.seed),
        G18_TRIAL_COUNT=str(args.deliveries),G18_TRIAL_SECONDS=str(args.seconds),
        G18_TRIAL_SPILL=str(int(args.spill)),G18_FIRST_READY=str(int(args.first_ready)),
        G18_COMPARISON=args.mode,G18_TRIAL_OPERATOR=str(int(args.operator)),PYTHONIOENCODING='utf-8')
    if args.compact:
        env.update(G18_COMPACT_CASE=args.compact,G18_TRIAL_PROFILE=profile,G18_TRIAL_DOCK=args.dock)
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
