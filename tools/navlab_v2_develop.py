"""Development-only comparisons: never query a held-out test case."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from navigation_2d.navlab_agent_v2.runtime import task, episode
from navigation_2d.navlab_agent_v2.controller import empty_memory
from navigation_2d.navlab_agent_v2.policy_search import fresh_model
from search_benchmark import save


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seed', type=int, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    memory, model = empty_memory(), fresh_model()
    families = ('delivery', 'detour', 'sensors', 'localization')
    for cycle in range(2):
        for i, family in enumerate(families):
            t = task(family, args.seed + i, 'development/source/' + family)
            r = episode(t['development'], 'navlab_agent', args.seed + 100 * cycle + i, 18, memory, model)
            memory, model = r['final_memory'], r['final_search_model']
            save(args.out / f'source_{cycle}_{family}.json', r)
            print('source', cycle, family, r['final_validation']['cost'], r['final_validation']['misses'], flush=True)
    save(args.out / 'bundle.json', dict(memory=memory, search_model=model))
    rows = []
    for i, family in enumerate(families):
        t = task(family, args.seed + 1000 + i, 'development/target/' + family)
        for method in ('fixed_global', 'learned_search', 'navlab_no_diagnosis', 'navlab_agent'):
            r = episode(t['development'], method, args.seed + 1000, 12, memory, model)
            save(args.out / f'{family}_{method}.json', r)
            row = dict(family=family, method=method, cost=r['final_validation']['cost'],
                       misses=r['final_validation']['misses'], policy=r['selected_policy'])
            rows.append(row)
            print(row, flush=True)
    save(args.out / 'development_only_comparisons.json', rows)


if __name__ == '__main__':
    main()
