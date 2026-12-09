"""Enumerate relocation observability on the delivered floor plan."""
import csv
import json
from collections import Counter
from pathlib import Path
from sensors import scan
from simulator import ROOT, Simulator


def run(out, directions=None):
    config=json.loads((ROOT/'scenarios'/'baseline.json').read_text(encoding='utf-8-sig'))
    if directions is not None:
        config['scan_directions'] = directions
    directions = config.get('scan_directions',4)
    grid=config['map']
    cells=[(x,y) for y,row in enumerate(grid) for x,v in enumerate(row) if v=='.']
    signatures={p:scan(grid,p,directions) for p in cells}
    counts=Counter(signatures.values())
    results=Counter(relocalized=0,safe_stop=0,unobservable=0)
    examples={}
    out.mkdir(parents=True,exist_ok=True)
    with (out/'pairs.csv').open('w',encoding='utf-8',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(['start_x','start_y','moved_x','moved_y','observation_class','behavior'])
        for start in cells:
            sim=Simulator(dict(config,start=list(start)))
            for target in cells:
                if start==target:
                    continue
                sim.reset()
                sim.pos=target
                valid=sim.sample_and_diagnose()
                if signatures[start]==signatures[target]:
                    kind='identical_scan'
                    assert valid and sim.estimated==start and sim.estimated!=sim.pos
                    behavior='unobservable'
                elif counts[signatures[target]]!=1:
                    kind='ambiguous'
                    assert not valid and sim.stopped and sim.failure=='localization_ambiguous'
                    behavior='safe_stop'
                else:
                    kind='unique'
                    assert valid and sim.estimated==target
                    behavior='relocalized'
                results[behavior]+=1
                examples.setdefault(behavior,[start,target])
                writer.writerow([*start,*target,kind,behavior])
    report=dict(map='baseline',scan_directions=directions,free_cells=len(cells),distinct_ordered_pairs=sum(results.values()),
                results=dict(results),examples=examples)
    (out/'summary.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    return report


if __name__=='__main__':
    root = ROOT/'results'/'localization_study'
    print(run(root/'four_beam_reference',4))
    print(run(root))

