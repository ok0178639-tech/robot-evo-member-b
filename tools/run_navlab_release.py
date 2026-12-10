"""Run only the independently confirmed six-action research profile."""
import argparse
import hashlib
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from navigation_2d.navlab_agent_v2.benchmark import GOAL, hashes, paired_results
from navigation_2d.navlab_agent_v2.runtime import episode
from search_benchmark import load, save


def validate_release():
    certificate=load(ROOT/'navigation_2d/navlab_agent_v2/release.json')
    if not certificate['promoted'] or certificate['approved_action_budget']!=6:
        raise ValueError('No approved six-action profile')
    if certificate['runtime_hashes']!=hashes():
        raise ValueError('Runtime changed after independent confirmation')
    for name,sha in certificate['evidence_files_sha256'].items():
        p=(ROOT/name).resolve()
        if not p.is_relative_to(ROOT.resolve()) or hashlib.sha256(p.read_bytes()).hexdigest()!=sha:
            raise ValueError('Release evidence changed: '+name)
    for field in ('candidate_manifest','confirmation_manifest'):
        p=ROOT/certificate[field]
        m=load(p)
        if m['source_hashes']!=hashes() or m['action_budget']!=6:
            raise ValueError('Unconfirmed operating profile')
        if not paired_results(load(p.parent/'test_assessments.json'),m)['promotion']['promoted']:
            raise ValueError('Release gate does not pass on original assessments')
    return certificate


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    parser.add_argument('--task',type=Path)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--seed',type=int,default=42)
    args=parser.parse_args()
    certificate=validate_release()
    if args.check:
        print('Confirmed release: navlab_agent, 6 actions, finite 2D workload.')
        return
    if args.task is None or args.out is None:
        parser.error('--task and --out are required for a research run')
    if args.out.exists():
        raise FileExistsError('Use a fresh output directory')
    bundle=load(ROOT/certificate['source_experience_bundle'])
    development=load(args.task)
    result=episode(development,'navlab_agent',args.seed,6,bundle['memory'],bundle['search_model'])
    save(args.out/'goal.json',GOAL)
    save(args.out/'source_hashes.json',hashes())
    save(args.out/'development.json',development)
    save(args.out/'research_trace.json',result)
    save(args.out/'selected_policy.json',result['selected_policy'])
    save(args.out/'experience_bundle.json',dict(memory=result['final_memory'],search_model=result['final_search_model'],
        provenance={'evidence_split':'development'}))
    save(args.out/'release_reference.json',dict(approved_action_budget=6,
        source_experience_bundle=certificate['source_experience_bundle'],
        note='This new development task is not itself independent release validation.'))
    print('Completed six-action research; selected policy:',result['selected_policy'])


if __name__=='__main__':
    main()
