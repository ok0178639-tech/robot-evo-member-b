"""python -m navigation_2d.navlab_agent_v2 {benchmark,audit,research}"""
import argparse
from pathlib import Path

from search_benchmark import load, save
from .audit import audit, negative_checks, audit_research
from .benchmark import GOAL, hashes, run
from .controller import empty_memory, validate_memory
from .runtime import episode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    bench = commands.add_parser('benchmark', help='Source learning, paired controls, sealed tests')
    bench.add_argument('--out', type=Path, required=True)
    bench.add_argument('--seed-base', type=int, default=117300)
    bench.add_argument('--budget', type=int, default=12)
    bench.add_argument('--repeats', type=int, default=3)
    bench.add_argument('--source-budget', type=int, default=18)
    bench.add_argument('--cycles', type=int, default=2)
    check = commands.add_parser('audit', help='Fresh simulator replay of every research decision')
    check.add_argument('folder', type=Path)
    check.add_argument('--negative-checks', action='store_true')
    single_check = commands.add_parser('audit-research', help='Replay a standalone development research run')
    single_check.add_argument('folder', type=Path)
    research = commands.add_parser('research', help='Research a supplied development-only task')
    research.add_argument('--task', type=Path, required=True,
                          help='JSON with exactly design (7 cases) and validation (4 cases)')
    research.add_argument('--out', type=Path, required=True)
    research.add_argument('--experience-in', type=Path)
    research.add_argument('--seed', type=int, default=42)
    research.add_argument('--budget', type=int, default=18)
    args = parser.parse_args()
    if args.command == 'benchmark':
        run(args.out, args.seed_base, args.budget, args.repeats, args.source_budget, args.cycles)
    elif args.command == 'audit':
        result = audit(args.folder)
        save(args.folder / 'independent_replay_audit.json', result)
        print(result, flush=True)
        if args.negative_checks:
            negatives = negative_checks(args.folder)
            save(args.folder / 'negative_evidence_checks.json', negatives)
            print(negatives, flush=True)
    elif args.command == 'audit-research':
        result = audit_research(args.folder)
        save(args.folder / 'independent_research_audit.json', result)
        print(result, flush=True)
    else:
        if args.out.exists():
            raise FileExistsError('Use a fresh output directory')
        bundle = load(args.experience_in) if args.experience_in else {'memory': empty_memory(), 'search_model': None}
        validate_memory(bundle['memory'])
        development = load(args.task)
        args.out.mkdir(parents=True)
        save(args.out / 'source_hashes.json', hashes())
        result = episode(development, 'navlab_agent', args.seed, args.budget,
                         bundle['memory'], bundle['search_model'])
        save(args.out / 'goal.json', GOAL)
        save(args.out / 'development.json', development)
        save(args.out / 'research_trace.json', result)
        save(args.out / 'selected_policy.json', result['selected_policy'])
        save(args.out / 'experience_bundle.json', dict(memory=result['final_memory'],
            search_model=result['final_search_model'], provenance={'evidence_split': 'development'}))
        print('Research completed; development validation only, not a held-out release approval.', flush=True)


if __name__ == '__main__':
    main()
