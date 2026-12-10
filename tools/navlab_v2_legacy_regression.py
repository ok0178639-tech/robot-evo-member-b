"""Recheck previously published worlds: regression evidence, not unseen validation."""
import argparse
import hashlib
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from navigation_2d.navlab_agent.runtime import task as old_task
from navigation_2d.navlab_agent_v2.runtime import METHODS, episode
from navigation_2d.navlab_agent_v2.benchmark import hashes, persisted_digest
from navigation_2d.navlab_agent_v2.evaluator import evaluate_batch
from search_benchmark import load, save
from adaptive_search import digest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--audit', action='store_true')
    args = parser.parse_args()
    bundle = load(args.bundle)
    manifest = dict(scope='Previously published v1 worlds; regression only', budget=6,
        source_hashes=hashes(), tool_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        bundle_sha256=digest(bundle), tasks=[old_task(f,118000+i*10+j,f'legacy/{f}/{j}')
            for i,f in enumerate(('delivery','detour','sensors','localization')) for j in range(2)],
        seeds=[187900,187901,187902], methods=list(METHODS))
    if args.audit:
        assert load(args.out/'manifest.json') == manifest
    else:
        args.out.mkdir(parents=True,exist_ok=False)
        save(args.out/'manifest.json',manifest)
    rows=[]
    for t in manifest['tasks']:
        development=dict(design=t['development']['design'],validation=t['development']['validation'])
        for seed in manifest['seeds']:
            for method in METHODS:
                trace=episode(development,method,seed,6,bundle['memory'],bundle['search_model'])
                assessed=evaluate_batch(t['test'],trace['selected_policy'])
                rows.append(dict(task_id=t['task_id'],seed=seed,method=method,
                    selected_policy=trace['selected_policy'],trace_sha256=persisted_digest(trace),assessment=assessed))
        print('Legacy replay' if args.audit else 'Legacy execution',t['task_id'],flush=True)
    agent=[r for r in rows if r['method']=='navlab_agent']
    summary=dict(agent_test_cases=sum(len(r['assessment']['cases']) for r in agent),
        agent_unsafe_cases=sum(r['assessment']['unsafe_cases'] for r in agent),
        agent_misses=sum(r['assessment']['misses'] for r in agent),
        research_simulations=len(rows)*35,test_simulations=len(rows)*4,
        note='Old scenes were already public; not independent confirmation or a direct same-workload comparison to v1.')
    if args.audit:
        assert load(args.out/'assessments.json')==rows
        assert load(args.out/'summary.json')==summary
        save(args.out/'independent_replay_audit.json',dict(all_research_trace_digests_and_test_assessments_match=True,
            replayed_simulations=len(rows)*39,agent_safety_and_completion_checked=True))
    else:
        save(args.out/'assessments.json',rows)
        save(args.out/'summary.json',summary)
    print(summary,flush=True)


if __name__=='__main__':
    main()
