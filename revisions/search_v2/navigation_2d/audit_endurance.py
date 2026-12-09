"""Re-run the recorded seeds against the release source and verify time coverage."""
import argparse
import hashlib
import json
from pathlib import Path
from endurance import run_round
from simulator import ROOT


def check(path, hours=5):
    rows=[json.loads(s) for s in path.read_text(encoding='utf-8').splitlines()]
    if not rows or rows[-1]['elapsed_s'] < hours*3600:
        raise RuntimeError('requested wall-time coverage is still in progress')
    for index,row in enumerate(rows):
        assert row['round']==index
        if index:
            assert row['elapsed_s']>rows[index-1]['elapsed_s']
        current=run_round(index)
        for key in ('sha256','runs','seeds','steps_first_pass'):
            assert row[key]==current[key], (index,key)
    return dict(first_utc=rows[0]['utc'],last_utc=rows[-1]['utc'],elapsed_s=rows[-1]['elapsed_s'],
                rounds=len(rows),seeds=sum(r['seeds'] for r in rows),
                timed_runs=sum(r['runs'] for r in rows),release_source_rechecks=sum(r['runs'] for r in rows),
                log_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--min-hours',type=float,default=0,
                        help='optional minimum wall time for an explicitly timed acceptance')
    args=parser.parse_args()
    result=check(ROOT/'results'/'endurance_release.jsonl',args.min_hours)
    (ROOT/'results'/'endurance_check.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(result)

