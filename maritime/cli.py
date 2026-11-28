import argparse
import json
from pathlib import Path
from .benchmark import run, scenarios


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scenario', choices=['all',*scenarios()],default='all')
    parser.add_argument('--planner',choices=['sampling','cpa','waypoint','all'],default='sampling')
    parser.add_argument('--output',default='results/benchmark.json')
    parser.add_argument('--sweep',action='store_true')
    parser.add_argument('--trace',action='store_true')
    parser.add_argument('--html',help='Write an offline interactive replay HTML file')
    parser.add_argument('--config',help='JSON scenario; use --scenario to select monitor expectations')
    args=parser.parse_args()
    if args.config and args.scenario == 'all':
        parser.error('--config requires a specific --scenario')
    results=[]
    for name in scenarios() if args.scenario=='all' else [args.scenario]:
        for mode in ['sampling','cpa','waypoint'] if args.planner=='all' else [args.planner]:
            for variant in [-.3,0,.3] if args.sweep else [0]:
                result=run(name,mode,variant=variant,config=json.loads(Path(args.config).read_text()) if args.config else None)
                if not args.trace and not args.html:
                    result.pop('trace')
                results.append(result)
                print(name,mode,variant,'collision=',result['collision'],'reached=',result['reached'],result['rule_checks'])
    path=Path(args.output)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
    if args.html:
        from .replay import write_replay
        write_replay(results, args.html)


if __name__=='__main__':
    main()
