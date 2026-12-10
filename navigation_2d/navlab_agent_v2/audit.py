"""Re-execute the research agent, raw simulator results and promotion logic."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile

from .policy_search import digest, fresh_model
from search_benchmark import load, save
from .evaluator import evaluate_batch
from .geometric_audit import audit as geometric_audit
from .benchmark import (GOAL, expected_episodes, hashes, identity, manifest, paired_results)
from .controller import empty_memory
from .runtime import episode


def equal(actual, expected, name):
    if actual != expected:
        raise ValueError('Research replay mismatch: ' + name)


def audit(folder):
    folder = Path(folder)
    m = load(folder / 'manifest.json')
    equal(m, manifest(m['seed_base'], m['action_budget'], m['repeats'],
                      m['source_budget'], m['source_cycles']), 'fixed manifest, goal, contract or source bytes')
    metadata = load(folder / 'run_metadata.json')
    equal(metadata['manifest_sha256'], digest(m), 'manifest checksum')
    equal(metadata['decisions_saved_before_tests'], True, 'test isolation declaration')
    specs = list(expected_episodes(m))
    index = load(folder / 'episode_index.json')
    equal(len(index), len(specs), 'episode count')
    memory, model = empty_memory(), fresh_model()
    source_bundle = None
    targets = []
    source_sims = target_sims = actions = 0
    behaviors = dict(pilots=0, coverage_checks=0, independent_validations=0,
                     confirmed_hypotheses=0, rejected_hypotheses=0,
                     inconclusive_hypotheses=0, memory_informed_pilots=0,
                     distinct_context_diagnoses=[], source_experiences=0)
    for number, (spec, entry) in enumerate(zip(specs, index)):
        equal(entry['identity'], identity(spec), 'episode order / task identity')
        equal(entry['path'], f'episodes/{number:04d}.json', 'episode path')
        stored = load(folder / entry['path'])
        equal(digest(stored), entry['sha256'], 'episode checksum')
        if spec['phase'] == 'target' and source_bundle is None:
            source_bundle = dict(memory=deepcopy(memory), search_model=deepcopy(model),
                                 provenance=dict(manifest_sha256=digest(m), evidence_split='development'))
            equal(load(folder / 'source_experience_bundle.json'), source_bundle, 'source experience provenance')
            behaviors['source_experiences'] = len(memory['experiences'])
        replay = episode(spec['task']['development'], spec['method'], spec['seed'], spec['budget'],
            memory if spec['phase'] == 'source' else source_bundle['memory'],
            model if spec['phase'] == 'source' else source_bundle['search_model'])
        equal(stored, json.loads(json.dumps(replay)), 'diagnosis / retrieval / actions / raw observations / validated policy')
        actions += len(replay['records'])
        if spec['phase'] == 'source':
            source_sims += replay['simulator_runs']
            memory, model = replay['final_memory'], replay['final_search_model']
        else:
            target_sims += replay['simulator_runs']
            targets.append((spec, replay))
            if spec['method'] == 'navlab_agent':
                for row in replay['records']:
                    key = {'pilot': 'pilots', 'coverage': 'coverage_checks', 'validate': 'independent_validations'}[row['action']]
                    behaviors[key] += 1
                    h = row.get('hypothesis')
                    if h:
                        behaviors['memory_informed_pilots'] += int(any(v['matches'] for v in h['retrieval'].values()))
                        behaviors['distinct_context_diagnoses'].append(h['diagnosis']['leading'])
                for h in replay['hypotheses']:
                    key = ('confirmed_hypotheses' if h['status'] == 'confirmed' else
                           'rejected_hypotheses' if h['status'] == 'rejected' else 'inconclusive_hypotheses')
                    behaviors[key] += 1
        if (number + 1) % 24 == 0:
            print(f'Replayed research episodes: {number + 1}', flush=True)
    behaviors['distinct_context_diagnoses'] = sorted(set(behaviors['distinct_context_diagnoses']))
    equal(load(folder / 'agent_behavior.json'), behaviors, 'observed agent behavior')
    tests = []
    for spec, result in targets:
        for checkpoint in m['checkpoints']:
            policy = result['checkpoints'][checkpoint]
            tests.append(dict(task_id=spec['task']['task_id'], method=spec['method'], seed=spec['seed'],
                checkpoint=checkpoint, policy=policy, assessment=evaluate_batch(spec['task']['test'], policy)))
    equal(load(folder / 'test_assessments.json'), tests, 'all sealed test observations')
    equal(load(folder / 'summary.json'), paired_results(tests, m), 'paired results and release gate')
    exports = []
    for spec, _ in targets:
        if spec['seed'] == m['seed_base'] + 20000 and spec['method'] in ('fixed_global', 'navlab_agent'):
            exports.append('demonstrations/' + spec['task']['task_id'].replace('/', '_') + '/' + spec['method'])
    equal(load(folder / 'demonstrations.json'), exports, 'trajectory export coverage')
    for name in exports:
        geometric_audit(folder / name)
    accounting = dict(source_simulations_extra=source_sims, target_research_simulations=target_sims,
        target_simulations_per_episode=11 + 4 * m['action_budget'], test_simulations=len(tests) * 4,
        demonstration_simulations=len(exports), target_episodes=len(targets),
        source_episodes=len(specs) - len(targets))
    equal(load(folder / 'accounting.json'), accounting, 'actual simulation budget')
    return dict(replayed_episodes=len(specs), replayed_research_actions=actions,
        replayed_simulator_assessments=source_sims + target_sims + len(tests) * 4,
        geometric_trajectory_exports_checked=len(exports),
        every_diagnosis_retrieval_and_decision_matches=True,
        every_raw_observation_digest_matches=True,
        full_coverage_required_before_validation=True,
        test_observations_excluded_from_learning=True,
        no_unvalidated_candidate_promoted=True,
        source_memory_reconstructed_from_actual_experiments=True,
        release_gate_recomputed=True)


def negative_checks(folder):
    folder = Path(folder)
    results = []
    for name in ('forged_diagnosis', 'forged_observed_cost', 'unvalidated_policy'):
        with tempfile.TemporaryDirectory(prefix='navlab_negative_') as temporary:
            root = Path(temporary)
            for file in ('manifest.json', 'run_metadata.json', 'episode_index.json'):
                save(root / file, load(folder / file))
            index = load(root / 'episode_index.json')
            result = load(folder / index[0]['path'])
            if name == 'forged_diagnosis':
                result['records'][0]['hypothesis']['diagnosis']['scores']['route_efficiency'] += 99
            elif name == 'forged_observed_cost':
                result['records'][0]['assessment']['cost'] = 0
            else:
                result['selected_policy']['route_mode'] = 1 if result['selected_policy']['route_mode'] != 1 else 0
            save(root / index[0]['path'], result)
            index[0]['sha256'] = digest(result)  # Recalculate checksums: semantic replay must reject it.
            save(root / 'episode_index.json', index)
            try:
                audit(root)
            except ValueError as error:
                if 'diagnosis / retrieval / actions / raw observations / validated policy' not in str(error):
                    raise
                results.append(dict(case=name, rejected=True, reason=str(error)))
            else:
                raise AssertionError('Forged research evidence accepted: ' + name)
    return results


def audit_research(folder):
    folder = Path(folder)
    equal(load(folder / 'source_hashes.json'), hashes(), 'standalone research source bytes')
    equal(load(folder / 'goal.json'), GOAL, 'standalone research goal')
    trace = load(folder / 'research_trace.json')
    replay = episode(load(folder / 'development.json'), trace['method'], trace['seed'], trace['action_budget'],
                     trace['initial']['memory'], trace['initial']['search_model'])
    equal(trace, json.loads(json.dumps(replay)), 'standalone decisions, memory and simulator observations')
    equal(load(folder / 'selected_policy.json'), replay['selected_policy'], 'standalone selected policy')
    equal(load(folder / 'experience_bundle.json'), dict(memory=replay['final_memory'],
        search_model=replay['final_search_model'], provenance={'evidence_split': 'development'}), 'standalone output experience')
    return dict(replayed_simulations=replay['simulator_runs'], decisions_match=True,
                experience_updates_match=True, held_out_release_verified=False)
