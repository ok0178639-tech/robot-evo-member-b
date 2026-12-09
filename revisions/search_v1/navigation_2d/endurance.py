"""Periodic seeded regressions. Use --rounds 1 for smoke, --hours 5 for endurance."""
import argparse
import hashlib
import json
import math
import random
import time
from datetime import datetime, timezone
from pathlib import Path
from evaluate import BASE
from simulator import Simulator, ROOT


def run_round(index):
    digest=hashlib.sha256()
    steps=0
    for seed in range(index*12, index*12+12):
        rng=random.Random(seed)
        config=dict(BASE,seed=seed,robot={'radius_m':rng.uniform(.12,.35)},
                    task_id=f'stress_{seed}',grasp_failures=rng.randrange(3))
        # The classroom floor has alternate corridors. Add a single interior wall.
        grid=[list(r) for r in BASE['map']]
        occupied={tuple(o['position']) for o in config['objects']} | {tuple(config['start']), tuple(config['destination'])}
        choices=[(x,y) for y,row in enumerate(grid) for x,v in enumerate(row) if v=='.' and (x,y) not in occupied]
        x,y=rng.choice(choices)
        grid[y][x]='#'
        config['map']=[''.join(row) for row in grid]
        config['faults']=[dict(type='lidar_dropout',step=rng.randrange(1,5),duration=rng.randrange(1,3))]
        sim=Simulator(config)
        sim.run()
        assert sim.collisions==0 and sim.failure in (None,'unreachable'), (seed,sim.failure)
        assert any(e['event']=='sensor_missing' for e in sim.events) or sim.failure=='unreachable'
        twin=Simulator(config)
        twin.run()
        assert sim.events==twin.events and sim.evaluate()==twin.evaluate(), seed
        digest.update(json.dumps(sim.events,sort_keys=True).encode())
        steps+=sim.steps
    return dict(round=index,seeds=12,runs=24,steps_first_pass=steps,sha256=digest.hexdigest())


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--hours',type=float,default=0)
    parser.add_argument('--interval',type=int,default=240)
    parser.add_argument('--log',type=Path,default=ROOT/'results'/'endurance.jsonl')
    args=parser.parse_args()
    if args.hours<0 or args.interval<1:
        parser.error('invalid duration or interval')
    args.log.parent.mkdir(parents=True,exist_ok=True)
    begin=time.monotonic()
    index=0
    with args.log.open('x',encoding='utf-8',buffering=1) as f:
        while True:
            result=run_round(index)
            elapsed=time.monotonic()-begin
            result.update(utc=datetime.now(timezone.utc).isoformat(),elapsed_s=round(elapsed,3))
            f.write(json.dumps(result)+'\n')
            if elapsed>=args.hours*3600:
                print(f'{index+1} rounds passed in {elapsed:.1f}s',flush=True)
                return
            index+=1
            time.sleep(min(args.interval,max(0,args.hours*3600-elapsed)))


if __name__=='__main__':
    main()

