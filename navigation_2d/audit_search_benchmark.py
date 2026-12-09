"""Replay every search decision and every recorded simulator assessment."""
from copy import deepcopy
import argparse
import hashlib
from pathlib import Path

from adaptive_search import METHODS, INITIAL, Searcher, acceptable, digest, fresh_model
from search_benchmark import (CONTRACT, evaluate_batch, load, make_manifest, save, summarize)


def equal(actual, expected, label):
    if actual != expected:
        raise ValueError('Replay mismatch: ' + label)


def audit(folder):
    folder = Path(folder)
    manifest = load(folder / 'manifest.json')
    expected = make_manifest(manifest['seed_base'], manifest['source_cycles'],
                             manifest['budget'], manifest['repeats'])
    equal(manifest, expected, 'manifest, fixed contract or source hashes')
    metadata = load(folder / 'run_metadata.json')
    equal(metadata['manifest_sha256'], digest(manifest), 'manifest checksum')
    equal(metadata['experiment_sha256'], hashlib.sha256((folder / 'experiment.jsonl').read_bytes()).hexdigest(), 'experiment checksum')
    initial_model = load(folder / 'initial_search_model.json')
    meta_model = deepcopy(initial_model)
    budget = manifest['budget']
    expected_episodes = []
    for cycle in range(manifest['source_cycles']):
        for i, task in enumerate(manifest['source_tasks']):
            expected_episodes.append(('source', cycle, task, 'learned_online', manifest['seed_base'] + cycle * 1000 + i))
    for task in manifest['target_tasks']:
        for repeat in range(manifest['repeats']):
            for method in METHODS:
                expected_episodes.append(('target', None, task, method, manifest['seed_base'] + 10000 + repeat))
    records = (folder / 'experiment.jsonl').read_text(encoding='utf-8').splitlines()
    import json
    records = iter(json.loads(line) for line in records)
    selected = {}
    candidate_count = simulator_runs = 0
    for episode_number, (phase, cycle, task, method, seed) in enumerate(expected_episodes):
        start = next(records)
        episode_id = f'{phase}/{cycle}/{task["task_id"]}/{seed}/{method}'
        equal(start['kind'], 'episode_start', episode_id)
        equal(start['episode_id'], episode_id, 'episode identity')
        equal((start['phase'], start['cycle'], start['task_id'], start['method'], start['seed'], start['budget']),
              (phase, cycle, task['task_id'], method, seed, budget), 'episode settings')
        model = meta_model if phase == 'source' or method.startswith('learned_') else fresh_model()
        equal(start['initial_model'], model, 'method initialization / no task-best transfer')
        equal(start['initial_policy'], INITIAL, 'common initial policy')
        searcher = Searcher(method, seed, budget, model)
        current = dict(INITIAL)
        best = evaluate_batch(task['train'], current)
        simulator_runs += len(task['train'])
        equal(start['initial_train'], best, 'initial simulator observations')
        checkpoints = {'0': dict(current)}
        for i in range(budget):
            row = next(records)
            equal((row['kind'], row['episode_id'], row['index']), ('candidate', episode_id, i), 'candidate order/budget')
            equal(row['incumbent_before'], current, 'incumbent before search')
            proposal_policy, proposal = searcher.propose(current, i)
            equal(row['candidate'], proposal_policy, 'feedback-driven proposal')
            equal(row['proposal'], proposal, 'operator / dimension distributions')
            trial = evaluate_batch(task['train'], proposal_policy)
            simulator_runs += len(task['train'])
            equal(row['train_assessment'], trial, 'candidate raw observations and metrics')
            accepted = acceptable(trial, best)
            equal(row['accepted'], accepted, 'fixed safety and improvement gate')
            reward = searcher.feedback(proposal, best, trial, accepted)
            equal(row['reward'], reward, 'measured reward')
            equal(row['method_after_sha256'], digest(searcher.model), 'learned method update')
            if accepted:
                current, best = proposal_policy, trial
            equal(row['incumbent_after'], current, 'incumbent selection')
            checkpoints[str(i + 1)] = dict(current)
            candidate_count += 1
        end = next(records)
        equal((end['kind'], end['episode_id']), ('episode_end', episode_id), 'episode termination')
        equal(end['selected_policy'], current, 'final policy selected before test access')
        equal(end['final_model'], searcher.model, 'final search model')
        equal(end['final_train'], best, 'final training score')
        equal(end['checkpoints'], checkpoints, 'search checkpoints')
        if phase == 'source':
            meta_model = deepcopy(searcher.model)
        else:
            selected[(task['task_id'], seed, method)] = checkpoints
        if (episode_number + 1) % 20 == 0:
            print(f'Audited {episode_number + 1}/{len(expected_episodes)} search episodes', flush=True)
    if next(records, None) is not None:
        raise ValueError('Unexpected additional experiment records')
    equal(load(folder / 'learned_search_model.json'), meta_model, 'persisted search method')
    tests = load(folder / 'test_assessments.json')
    expected_test_rows = len(selected) * len(manifest['test_checkpoints'])
    equal(len(tests), expected_test_rows, 'test coverage')
    seen = set()
    tasks = {t['task_id']: t for t in manifest['target_tasks']}
    for row in tests:
        identity = (row['task_id'], row['seed'], row['method'], row['checkpoint'])
        if identity in seen:
            raise ValueError('Duplicate test assessment')
        seen.add(identity)
        if row['checkpoint'] not in manifest['test_checkpoints']:
            raise ValueError('Unexpected test checkpoint')
        policy = selected[identity[:3]][str(row['checkpoint'])]
        equal(row['policy'], policy, 'test policy fixed by training-only log')
        assessment = evaluate_batch(tasks[row['task_id']]['test'], policy)
        simulator_runs += len(tasks[row['task_id']]['test'])
        equal(row['assessment'], assessment, 'independent test simulator replay')
    recomputed = summarize(tests, manifest, initial_model, meta_model)
    equal(load(folder / 'summary.json'), recomputed, 'summary recomputed from replay')
    import csv
    from verify import audit as audit_saved_trajectory
    examples = 0
    for task in manifest['target_tasks']:
        for method in ('fixed_mixture', 'learned_online'):
            directory = folder / 'demonstrations' / task['task_id'].replace('/', '_') / method
            policy = selected[(task['task_id'], manifest['seed_base'] + 10000, method)][str(budget)]
            config = deepcopy(task['test'][0]['config'])
            from adaptive_search import simulator_settings
            config.update(simulator_settings(policy))
            equal(load(directory / 'map.json'), config, 'exported example configuration')
            with (directory / 'trajectory' / 'base_path.csv').open(encoding='utf-8-sig', newline='') as handle:
                path = [[int(row['x']), int(row['y'])] for row in csv.DictReader(handle)]
            raw = dict(events=load(directory / 'logs' / 'execution.json'),
                       observations=load(directory / 'observations.json'),
                       timeline=load(directory / 'trajectory' / 'timeline.json'), path=path,
                       operations=load(directory / 'trajectory' / 'manipulation.json'))
            test_row = next(r for r in tests if (r['task_id'], r['seed'], r['method'], r['checkpoint']) ==
                            (task['task_id'], manifest['seed_base'] + 10000, method, budget))
            equal(digest(raw), test_row['assessment']['cases'][0]['raw_observation_sha256'], 'exported original states')
            equal(load(directory / 'result.json')['metrics'], test_row['assessment']['cases'][0]['metrics'], 'exported metrics')
            audit_saved_trajectory(directory)
            examples += 1
    comparisons = [recomputed['comparisons']['learned_online_vs_' + b] for b in METHODS[:2]]
    promoted = all(r['no_safety_regression'] and r['no_failure_regression'] and
                   r['paired_mean_test_loss_reduction'] > 0 for r in comparisons)
    decision = load(folder / 'promotion_decision.json')
    equal(decision['promoted'], promoted, 'release gate')
    equal(decision['active_method'], 'learned_online' if promoted else 'fixed_mixture', 'fallback method')
    result = dict(replayed_candidate_evaluations=candidate_count, replayed_simulator_runs=simulator_runs,
                  search_episodes=len(expected_episodes), target_test_assessments=len(tests),
                  original_state_and_trajectory_exports_checked=examples,
                  search_updates_replayed=True, fixed_contract_unchanged=True,
                  test_data_not_used_in_decisions=True, all_raw_observation_hashes_match=True,
                  promotion_matches_replayed_evidence=True)
    save(folder / 'independent_replay_audit.json', result)
    print(result, flush=True)
    return result


def negative_checks(folder):
    """Reject self-consistent forged checksums using fresh simulator replay."""
    import json
    import tempfile
    folder = Path(folder)
    original_lines = (folder / 'experiment.jsonl').read_text(encoding='utf-8').splitlines()
    cases = ('forged_method_distribution', 'forged_observed_cost', 'weakened_safety_contract')
    results = []
    for kind in cases:
        with tempfile.TemporaryDirectory(prefix='search-evidence-negative-') as tmp:
            dest = Path(tmp)
            for name in ('manifest.json', 'initial_search_model.json', 'run_metadata.json'):
                (dest / name).write_bytes((folder / name).read_bytes())
            lines = list(original_lines)
            expected_label = ''
            if kind == 'weakened_safety_contract':
                value = load(dest / 'manifest.json')
                value['contract']['collision_limit'] = 100
                save(dest / 'manifest.json', value)
                expected_label = 'manifest, fixed contract or source hashes'
            else:
                row = json.loads(lines[1])
                if kind == 'forged_method_distribution':
                    row['proposal']['operator_probabilities']['global'] = .999
                    expected_label = 'operator / dimension distributions'
                else:
                    row['train_assessment']['cost'] = -123.0
                    expected_label = 'candidate raw observations and metrics'
                lines[1] = json.dumps(row, sort_keys=True, separators=(',', ':'))
            (dest / 'experiment.jsonl').write_text('\n'.join(lines) + '\n', encoding='utf-8')
            metadata = load(dest / 'run_metadata.json')
            metadata['experiment_sha256'] = hashlib.sha256((dest / 'experiment.jsonl').read_bytes()).hexdigest()
            metadata['manifest_sha256'] = digest(load(dest / 'manifest.json'))
            save(dest / 'run_metadata.json', metadata)
            try:
                audit(dest)
            except ValueError as error:
                if expected_label not in str(error):
                    raise
                results.append(dict(case=kind, rejected=True, reason=str(error)))
            else:
                raise ValueError('Forged evidence was accepted: ' + kind)
    save(folder / 'negative_evidence_checks.json', results)
    print('Rejected all three forged-evidence cases, even with recomputed file hashes.', flush=True)
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--negative-checks', action='store_true')
    args = parser.parse_args()
    audit(args.folder)
    if args.negative_checks:
        negative_checks(args.folder)
