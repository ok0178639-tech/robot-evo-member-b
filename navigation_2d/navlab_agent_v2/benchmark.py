"""Matched simulator budgets; sealed testing begins after every research decision."""
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import random
import statistics
import sys
import time

from .policy_search import INITIAL, SPACE, assessment_loss, digest, fresh_model, simulator_settings
from search_benchmark import CONTRACT, save, load, source_hashes
from .evaluator import MissionSimulator as Simulator, evaluate_batch
from .controller import SKILLS, empty_memory, validate_memory
from .runtime import METHODS, episode, task

FAMILIES = ('delivery', 'detour', 'sensors', 'localization')
GOAL = dict(objective='Reduce fixed navigation composite cost without safety or per-case failure regression',
            collision_limit=0, allow_evaluator_changes=False,
            hypothesis_library='Explicit finite library plus bounded adaptive exploration',
            llm_required=False)


def hashes():
    return dict(core=source_hashes(), legacy={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted((Path(__file__).parent.parent/'navlab_agent').glob('*.py'))}, agent={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(Path(__file__).parent.glob('*.py'))})


def manifest(seed_base, budget, repeats, source_budget=18, cycles=2):
    sources = [task(f, seed_base + 100 + i * 10 + j, f'source/{f}/{j}')
               for i, f in enumerate(FAMILIES) for j in range(2)]
    targets = [task(f, seed_base + 700 + i * 10 + j, f'target/{f}/{j}')
               for i, f in enumerate(FAMILIES) for j in range(2)]
    # No source test is needed or exposed to the learning process.
    for t in sources:
        t.pop('test')
    development = {digest(c['config']) for t in sources + targets
                   for cases in t['development'].values() for c in cases}
    tests = {digest(c['config']) for t in targets for c in t['test']}
    if development & tests:
        raise ValueError('Development/test overlap')
    return dict(schema_version=1, seed_base=seed_base, action_budget=budget,
                source_budget=source_budget, source_cycles=cycles, repeats=repeats,
                methods=list(METHODS), contract=CONTRACT, goal=GOAL, skills=SKILLS,
                initial_policy=INITIAL, space={k:list(v) for k,v in SPACE.items()}, source_tasks=sources, target_tasks=targets,
                checkpoints=sorted(set((0, budget // 2, budget))), source_hashes=hashes(),
                accounting='11 initial simulations + 4 per action for every method; extra source learning reported separately')


def paired_results(tests, manifest):
    final = [r for r in tests if r['checkpoint'] == manifest['action_budget']]
    methods = {}
    for method in METHODS:
        rows = [r for r in final if r['method'] == method]
        methods[method] = dict(mean_test_loss=statistics.fmean(assessment_loss(r['assessment']) for r in rows),
            unsafe_cases=sum(r['assessment']['unsafe_cases'] for r in rows),
            misses=sum(r['assessment']['misses'] for r in rows), episodes=len(rows))
    comparisons = {}
    for baseline in METHODS[:-1]:
        pairs = []
        for row in final:
            if row['method'] != 'navlab_agent':
                continue
            other = next(r for r in final if r['task_id'] == row['task_id']
                         and r['seed'] == row['seed'] and r['method'] == baseline)
            a, b = row['assessment'], other['assessment']
            pairs.append(dict(task_id=row['task_id'], seed=row['seed'],
                reduction=assessment_loss(b) - assessment_loss(a),
                no_safety_regression=all(not x['unsafe_reasons'] or bool(y['unsafe_reasons'])
                                         for x, y in zip(a['cases'], b['cases'])),
                no_failure_regression=all(x['miss'] <= y['miss'] for x, y in zip(a['cases'], b['cases']))))
        means = [statistics.fmean(p['reduction'] for p in pairs if p['task_id'] == task_id)
                 for task_id in sorted({p['task_id'] for p in pairs})]
        rng = random.Random(66219)
        samples = sorted(statistics.fmean(rng.choices(means, k=len(means))) for _ in range(2000))
        comparisons[baseline] = dict(mean_reduction=statistics.fmean(p['reduction'] for p in pairs),
            wins=sum(p['reduction'] > 1e-8 for p in pairs), ties=sum(abs(p['reduction']) <= 1e-8 for p in pairs),
            losses=sum(p['reduction'] < -1e-8 for p in pairs),
            task_cluster_95_interval=[samples[49], samples[1949]],
            no_safety_regression=all(p['no_safety_regression'] for p in pairs),
            no_failure_regression=all(p['no_failure_regression'] for p in pairs), pairs=pairs)
    # A positive mean alone is insufficient for promotion.
    required = ('fixed_global', 'learned_search', 'navlab_no_diagnosis')
    promoted = (methods['navlab_agent']['unsafe_cases'] == 0 and methods['navlab_agent']['misses'] == 0
        and all(comparisons[m]['no_safety_regression'] and comparisons[m]['no_failure_regression']
                and comparisons[m]['task_cluster_95_interval'][0] > 0 for m in required))
    return dict(methods=methods, comparisons=comparisons, promotion=dict(promoted=promoted,
        active_method='navlab_agent' if promoted else 'fixed_global',
        rule='Zero unsafe/misses and positive lower task-cluster interval against global search, learned search AND diagnostic ablation',
        note='Finite benchmark gate; no claim of open-world validity.'))


def expected_episodes(m):
    for cycle in range(m['source_cycles']):
        for i, t in enumerate(m['source_tasks']):
            yield dict(phase='source', task=t, method='navlab_agent', cycle=cycle,
                       seed=m['seed_base'] + cycle * 1000 + i, budget=m['source_budget'])
    for t in m['target_tasks']:
        for repeat in range(m['repeats']):
            for method in METHODS:
                yield dict(phase='target', task=t, method=method, cycle=None,
                           seed=m['seed_base'] + 20000 + repeat, budget=m['action_budget'])


def identity(spec):
    return f"{spec['phase']}/{spec['cycle']}/{spec['task']['task_id']}/{spec['seed']}/{spec['method']}"


def persisted_digest(value):
    """JSON converts integer object keys to strings; bind the saved representation."""
    return digest(json.loads(json.dumps(value, allow_nan=False)))


def write_report(out, summary, accounting, behavior):
    lines = ['# Stella NavLab Agent: actual simulator experiment', '',
        'Bounded rule-based experiment agent; explicit hypotheses, simulator tools, staged validation and episodic memory. No LLM or source rewriting.', '',
        '|Method|Final held-out composite loss|Unsafe cases|Contract misses|', '|---|---:|---:|---:|']
    for name, r in summary['methods'].items():
        lines.append(f"|{name}|{r['mean_test_loss']:.6f}|{r['unsafe_cases']}|{r['misses']}|")
    lines += ['', '## Paired comparisons: full agent versus each control', '',
        '|Control|Mean loss reduction|Wins/ties/losses|Task-cluster 95% interval|', '|---|---:|---|---|']
    for name, r in summary['comparisons'].items():
        lines.append(f"|{name}|{r['mean_reduction']:.6f}|{r['wins']}/{r['ties']}/{r['losses']}|{r['task_cluster_95_interval']}|")
    lines += ['', '## Actual behavior and budget', '', '```json', json.dumps(behavior, indent=2), '```',
        '```json', json.dumps(accounting, indent=2), '```', '',
        'Source learning is extra cost. Target tasks reset to INITIAL; targets do not learn from each other. Learned-search and all agent controls receive the same source search statistics; no-memory removes episodic memory only.',
        'Every action uses four fresh simulations, including repeated guards. All candidates require a diagnostic pilot, complementary six-case development coverage and separate development validation before acceptance. ALL groups use the same gate and identical rotating pilot selection; diagnostic-ablation differences concern cost priors and state/context-conditioned retrieval only.',
        'Source test cases are absent. Target held-out tests run only after all target decisions finish; neither test scores nor release decisions feed memory or proposal generation.',
        'Expected blackout safe stops are correct guard outcomes, not completed deliveries. Zero final failures does not imply all rejected experiments were safe.',
        'A fixed finite hypothesis library, cost-calibrated priors and state-conditioned experimental effects are used. Every group can select mission-level ordering, and every group pays for the same public-map route diagnostic in expanded-node cost. The agent does not invent arbitrary algorithms, understand arbitrary natural-language goals or modify its evaluator.',
        'Mirrored seeded layouts are a limited 2D distribution, not evidence of physical robot or open-world generalization. Intervals cluster eight tasks and condition on the fixed search seeds.', '',
        '## Release decision', '', '```json', json.dumps(summary['promotion'], indent=2), '```', '']
    (out / 'REPORT.md').write_text('\n'.join(lines), encoding='utf-8')


def run(out, seed_base=117300, budget=12, repeats=3, source_budget=18, cycles=2):
    out = Path(out)
    if out.exists():
        raise FileExistsError('Fresh output required; never overwrite experimental evidence')
    if min(budget, repeats, source_budget, cycles) < 1:
        raise ValueError('Budgets, repeats and cycles must be positive')
    m = manifest(seed_base, budget, repeats, source_budget, cycles)
    out.mkdir(parents=True)
    save(out / 'manifest.json', m)
    memory, model = empty_memory(), fresh_model()
    source_bundle = None
    index, targets = [], []
    source_sims = target_sims = 0
    behaviors = dict(pilots=0, coverage_checks=0, independent_validations=0,
                     confirmed_hypotheses=0, rejected_hypotheses=0,
                     inconclusive_hypotheses=0, memory_informed_pilots=0,
                     distinct_context_diagnoses=[], source_experiences=0)
    started = time.perf_counter()
    for number, spec in enumerate(expected_episodes(m)):
        if spec['phase'] == 'target' and source_bundle is None:
            source_bundle = dict(memory=deepcopy(memory), search_model=deepcopy(model),
                                 provenance=dict(manifest_sha256=digest(m), evidence_split='development'))
            validate_memory(source_bundle['memory'])
            save(out / 'source_experience_bundle.json', source_bundle)
            behaviors['source_experiences'] = len(memory['experiences'])
        result = episode(spec['task']['development'], spec['method'], spec['seed'], spec['budget'],
            memory if spec['phase'] == 'source' else source_bundle['memory'],
            model if spec['phase'] == 'source' else source_bundle['search_model'])
        name = f'episodes/{number:04d}.json'
        save(out / name, result)
        index.append(dict(identity=identity(spec), path=name, sha256=persisted_digest(result)))
        if spec['phase'] == 'source':
            memory, model = result['final_memory'], result['final_search_model']
            source_sims += result['simulator_runs']
        else:
            targets.append((spec, result))
            target_sims += result['simulator_runs']
            if spec['method'] == 'navlab_agent':
                for r in result['records']:
                    key = {'pilot': 'pilots', 'coverage': 'coverage_checks', 'validate': 'independent_validations'}[r['action']]
                    behaviors[key] += 1
                    h = r.get('hypothesis')
                    if h:
                        behaviors['memory_informed_pilots'] += int(any(v['matches'] for v in h['retrieval'].values()))
                        behaviors['distinct_context_diagnoses'].append(h['diagnosis']['leading'])
                for h in result['hypotheses']:
                    status = h['status']
                    key = 'confirmed_hypotheses' if status == 'confirmed' else 'rejected_hypotheses' if status == 'rejected' else 'inconclusive_hypotheses'
                    behaviors[key] += 1
        if (number + 1) % 12 == 0:
            print(f'Research episodes completed: {number + 1}', flush=True)
    save(out / 'episode_index.json', index)
    behaviors['distinct_context_diagnoses'] = sorted(set(behaviors['distinct_context_diagnoses']))
    # All research episodes and memory updates are saved before the first held-out query.
    tests = []
    for spec, result in targets:
        for checkpoint in m['checkpoints']:
            policy = result['checkpoints'][checkpoint]
            tests.append(dict(task_id=spec['task']['task_id'], method=spec['method'], seed=spec['seed'],
                checkpoint=checkpoint, policy=policy, assessment=evaluate_batch(spec['task']['test'], policy)))
    save(out / 'test_assessments.json', tests)
    demonstrations = []
    for spec, result in targets:
        if spec['seed'] != seed_base + 20000 or spec['method'] not in ('fixed_global', 'navlab_agent'):
            continue
        config = deepcopy(spec['task']['test'][0]['config'])
        config.update(simulator_settings(result['selected_policy']))
        sim = Simulator(config)
        sim.run()
        folder = 'demonstrations/' + spec['task']['task_id'].replace('/', '_') + '/' + spec['method']
        sim.export_result(out / folder)
        demonstrations.append(folder)
    save(out / 'demonstrations.json', demonstrations)
    summary = paired_results(tests, m)
    accounting = dict(source_simulations_extra=source_sims, target_research_simulations=target_sims,
        target_simulations_per_episode=11 + 4 * budget, test_simulations=len(tests) * 4,
        demonstration_simulations=len(demonstrations), target_episodes=len(targets),
        source_episodes=len(index) - len(targets))
    save(out / 'summary.json', summary)
    save(out / 'accounting.json', accounting)
    save(out / 'agent_behavior.json', behaviors)
    write_report(out, summary, accounting, behaviors)
    save(out / 'environment.json', dict(python_version=platform.python_version(), platform=platform.platform(),
        executable=sys.executable, simulation='Project-native deterministic 2D Simulator, not ROS/Gazebo'))
    save(out / 'run_metadata.json', dict(utc_completed=datetime.now(timezone.utc).isoformat(),
        wall_seconds=time.perf_counter() - started, manifest_sha256=digest(m),
        decisions_saved_before_tests=True, new_simulation_run=True))
    print(json.dumps(summary['methods'], indent=2), flush=True)
    print('Promoted:', summary['promotion']['promoted'], flush=True)
    return summary
