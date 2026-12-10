"""Verify saved experience was actually loaded, without copying a task-best policy."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'navigation_2d/results/navlab_agent_continuation_v1_1'


def load(p):
    return json.loads(p.read_text(encoding='utf-8'))


def main():
    first = load(BASE / 'first/research_trace.json')
    second = load(BASE / 'second/research_trace.json')
    source = load(ROOT / 'navigation_2d/results/navlab_agent_v1_1_budget12/source_experience_bundle.json')
    assert first['initial']['memory'] == source['memory']
    assert first['initial']['search_model'] == source['search_model']
    assert second['initial']['memory'] == first['final_memory']
    assert second['initial']['search_model'] == first['final_search_model']
    assert first['initial']['policy'] == second['initial']['policy']
    assert load(BASE / 'first/development.json') != load(BASE / 'second/development.json')
    replayed_simulations = 0
    for name in ('first', 'second'):
        audit = load(BASE / name / 'independent_research_audit.json')
        assert audit['decisions_match'] and audit['experience_updates_match']
        assert not audit['held_out_release_verified']
        replayed_simulations += audit['replayed_simulations']
    result = dict(source_experiences_loaded=len(first['initial']['memory']['experiences']),
        first_output_experiences=len(first['final_memory']['experiences']),
        second_input_experiences=len(second['initial']['memory']['experiences']),
        second_output_experiences=len(second['final_memory']['experiences']),
        memory_and_search_statistics_chain_match=True,
        tasks_are_different=True, common_initial_policy=True,
        replayed_simulations=replayed_simulations, held_out_release_verified=False)
    (BASE / 'chain_verification.json').write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
