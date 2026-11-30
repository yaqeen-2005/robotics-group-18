"""List or run matched native Webots experiments, retaining every outcome."""
import argparse
import json
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys

from evaluate_mission import evaluate

TOOLS = Path(__file__).resolve().parent


def cases(suite):
    if suite in ('all','clearance'):
        for profile in ('standard','wide','long','heavy','fragile'):
            for mode in ('fixed','geometry','full'):
                yield 'clearance',profile,mode
    if suite in ('all','handling'):
        for profile in ('fragile','heavy'):
            for mode in ('uniform','full'):
                yield 'handling',profile,mode
    if suite in ('all','blockage'):
        for variant in ('clearance','gate','spill','no-route'):
            yield variant,'standard','full'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite',choices=('all','clearance','handling','blockage'),default='all')
    parser.add_argument('--seeds',nargs='+',type=int,default=[18000])
    parser.add_argument('--dock',choices=('D01','D02'),default='D01')
    parser.add_argument('--run',action='store_true',help='Execute the listed trials')
    args = parser.parse_args()
    plan = [(s,p,m,seed) for seed in dict.fromkeys(args.seeds) for s,p,m in dict.fromkeys(cases(args.suite))]
    if not args.run:
        for item in plan:
            print(*item,args.dock)
        return 0
    batch = TOOLS.parents[1]/'.runtime'/('compact-'+datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S-%f'))
    batch.mkdir(parents=True)
    print('Evidence:',batch,flush=True)
    failures = 0
    with (batch/'results.jsonl').open('w',encoding='utf8') as stream:
        for i,(scenario,profile,mode,seed) in enumerate(plan):
            pointer = batch/f'trial-{i}.txt'
            args_list = ['--compact',scenario,'--profile',profile,'--mode',mode,'--seed',str(seed),'--dock',args.dock]
            proc = subprocess.run([sys.executable,str(TOOLS/'smoke_autonomy.py'),*args_list,'--record',str(pointer)])
            record = dict(arguments=args_list,exit_code=proc.returncode)
            try:
                folder = Path(pointer.read_text(encoding='utf8'))
                record.update(folder=str(folder),**evaluate(folder))
            except (OSError,ValueError) as error:
                record['evidence_error'] = str(error)
            failures += bool(proc.returncode or 'evidence_error' in record)
            stream.write(json.dumps(record)+'\n')
            stream.flush()
    return int(failures>0)


if __name__=='__main__':
    sys.exit(main())
