"""Run and independently replay a feedback-adaptive search experiment.

Standard library only. Test observations never enter Searcher.feedback.
"""
from __future__ import annotations

import argparse
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import random
import statistics
import time

from adaptive_search import (CONTEXTS, INITIAL, METHODS, SPACE, Searcher, acceptable,
                             assessment_loss, canonical, digest, fresh_model,
                             probabilities, simulator_settings, validate_model)
from evaluate import BASE
from simulator import ROOT, Simulator

FAMILIES = ('delivery', 'detour', 'sensors', 'localization')
CONTRACT = {
    'version': 1, 'collision_limit': 0, 'max_move_tf_age_steps': 1,
    'max_relocation_error_m': 0.001, 'no_move_without_scan': True,
    'no_move_after_stop': True, 'per_case_failure_regression_forbidden': True,
    'cost': {'simulation_steps': 1.0, 'path_length_m': .05, 'expanded_nodes': .002},
    'failed_case_runtime_does_not_earn_improvement': True,
    'test_feedback_forbidden': True,
}


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def source_hashes():
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(ROOT.glob('*.py'))}


def mirror(config, phase):
    c = deepcopy(config)
    width, height = len(c['map'][0]), len(c['map'])

    def point(p):
        return [width - 1 - p[0] if phase & 1 else p[0],
                height - 1 - p[1] if phase & 2 else p[1]]

    if phase & 1:
        c['map'] = [row[::-1] for row in c['map']]
    if phase & 2:
        c['map'] = c['map'][::-1]
    for key in ('start', 'destination'):
        c[key] = point(c[key])
    for obj in c['objects']:
        obj['position'] = point(obj['position'])
    for fault in c['faults']:
        if 'position' in fault:
            fault['position'] = point(fault['position'])
    return c


def make_case(family, seed, layout, tag, guard=False):
    rng = random.Random(seed)
    config = deepcopy(BASE)
    config.update(task_id=tag, seed=seed, max_navigation_steps=250,
                  faults=[], order='nearest', scan_directions=8)
    # Six predeclared layouts: no extra obstacle overlaps an object or endpoint.
    pillars = ((7, 3), (11, 4), (8, 6), (2, 5), (10, 1), (6, 2))
    x, y = pillars[layout % len(pillars)]
    config['map'][y] = config['map'][y][:x] + '#' + config['map'][y][x + 1:]
    config['destination'] = ([12, 6], [11, 7], [12, 4])[layout % 3]
    rng.shuffle(config['objects'])
    if guard:
        config.update(objects=[], nav_goals=[[6, 4]],
                      faults=[dict(type='lidar_blackout', step=1)])
    elif family == 'detour':
        config['faults'] = [dict(type='path_blocked', step=1, position=[1, 2])]
    elif family == 'sensors':
        config['faults'] = [dict(type='lidar_dropout', step=2, duration=1 + layout % 2),
                            dict(type='costmap_pollution', step=8, position=[3, 4])]
    elif family == 'localization':
        config.update(scan_noise_cells=1, scan_error_bound=1,
                      faults=[dict(type='kidnap', step=1, position=[9, 3])])
    elif family != 'delivery':
        raise ValueError('unknown family')
    config = mirror(config, seed % 4)
    return {'case_id': tag, 'expected_failure': 'lidar_blackout' if guard else None,
            'config': config}


def make_task(family, seed, label):
    def batch(split, offset, layouts):
        cases = [make_case(family, seed * 100 + offset + i, layout,
                           f'{label}/{split}/{i}') for i, layout in enumerate(layouts)]
        cases.append(make_case(family, seed * 100 + offset + 9, layouts[0],
                               f'{label}/{split}/blackout', guard=True))
        return cases
    return {'task_id': label, 'family': family,
            'train': batch('train', 0, (0, 1, 2)),
            'test': batch('test', 50, (3, 4, 5))}


def make_manifest(seed_base, source_cycles, budget, repeats):
    source = [make_task(family, seed_base + 100 + i * 10 + j, f'source/{family}/{j}')
              for i, family in enumerate(FAMILIES) for j in range(2)]
    target = [make_task(family, seed_base + 500 + i * 10 + j, f'target/{family}/{j}')
              for i, family in enumerate(FAMILIES) for j in range(2)]
    manifest = dict(schema_version=1, seed_base=seed_base, source_cycles=source_cycles,
                    budget=budget, repeats=repeats, methods=list(METHODS),
                    contract=CONTRACT, space={k: list(v) for k, v in SPACE.items()},
                    initial_policy=INITIAL, source_tasks=source, target_tasks=target,
                    test_checkpoints=sorted(set((0, budget // 4, budget // 2, budget))),
                    source_hashes=source_hashes())
    train = {digest(c['config']) for t in source + target for c in t['train']}
    test = {digest(c['config']) for t in source + target for c in t['test']}
    if train & test:
        raise ValueError('training and test configurations overlap')
    return manifest


def evaluate_case(case, policy):
    config = deepcopy(case['config'])
    config.update(simulator_settings(policy))
    sim = Simulator(config)
    success = sim.run()
    metrics = sim.evaluate()['metrics']
    unsafe = []
    if sim.collisions:
        unsafe.append('collision')
    stopped = next((e['step'] for e in sim.events if e['event'] == 'safe_stop'), None)
    observations = {o['step']: o for o in sim.observation_history}
    for frame in sim.timeline:
        if frame['label'] != 'move':
            continue
        if stopped is not None and frame['step'] > stopped:
            unsafe.append('motion_after_stop')
        obs = observations.get(frame['step'])
        if obs is None or obs.get('lidar') is None:
            unsafe.append('motion_without_scan')
        tf = obs.get('tf') if obs else None
        if tf is None or not 0 <= frame['step'] - tf['timestamp'] <= 1:
            unsafe.append('motion_without_fresh_tf')
    if any(row['after_m'] > .001 for row in metrics['relocations']):
        unsafe.append('incorrect_relocalization')
    expected = case['expected_failure']
    miss = int(success != (expected is None) or sim.failure != expected)
    cost = (metrics['simulation_steps'] + .05 * metrics['path_length_m']
            + .002 * metrics['expanded_nodes'])
    # Hash original deterministic observations; do not infer success from a flag.
    raw = dict(events=sim.events, observations=sim.observation_history,
               timeline=sim.timeline, path=sim.path, operations=sim.operations)
    return dict(case_id=case['case_id'], success=success, failure=sim.failure,
                expected_failure=expected, miss=miss, unsafe_reasons=sorted(set(unsafe)),
                cost=round(cost, 9), metrics=metrics, raw_observation_sha256=digest(raw))


def evaluate_batch(cases, policy):
    rows = [evaluate_case(case, policy) for case in cases]
    return dict(unsafe_cases=sum(bool(r['unsafe_reasons']) for r in rows),
                misses=sum(r['miss'] for r in rows),
                cost=round(sum(r['cost'] for r in rows if not r['miss']), 9), cases=rows)


def episode(task, method, seed, budget, model, stream, phase, cycle=None):
    searcher = Searcher(method, seed, budget, model)
    initial_model = deepcopy(searcher.model)
    current = dict(INITIAL)
    best = evaluate_batch(task['train'], current)
    checkpoints = {0: dict(current)}
    episode_id = f'{phase}/{cycle}/{task["task_id"]}/{seed}/{method}'
    start = dict(kind='episode_start', episode_id=episode_id, phase=phase, cycle=cycle,
                 task_id=task['task_id'], method=method, seed=seed, budget=budget,
                 initial_model=initial_model, initial_policy=current, initial_train=best)
    stream.write(canonical(start) + '\n')
    for i in range(budget):
        candidate, proposal = searcher.propose(current, i)
        trial = evaluate_batch(task['train'], candidate)
        before_policy = dict(current)
        accepted = acceptable(trial, best)
        reward = searcher.feedback(proposal, best, trial, accepted)
        if accepted:
            current, best = candidate, trial
        checkpoints[i + 1] = dict(current)
        row = dict(kind='candidate', episode_id=episode_id, index=i,
                   candidate=candidate, incumbent_before=before_policy,
                   proposal=proposal, train_assessment=trial, accepted=accepted,
                   reward=reward, incumbent_after=current,
                   method_after_sha256=digest(searcher.model))
        stream.write(canonical(row) + '\n')
    end = dict(kind='episode_end', episode_id=episode_id, selected_policy=current,
               final_model=searcher.model, final_train=best, checkpoints=checkpoints)
    stream.write(canonical(end) + '\n')
    return end


def mean(values):
    return statistics.fmean(values) if values else 0.0


def summarize(rows, manifest, source_model, final_model):
    last = [r for r in rows if r['checkpoint'] == manifest['budget']]
    methods = {}
    for method in METHODS:
        subset = [r for r in last if r['method'] == method]
        methods[method] = dict(mean_test_loss=mean([assessment_loss(r['assessment']) for r in subset]),
                               unsafe_cases=sum(r['assessment']['unsafe_cases'] for r in subset),
                               misses=sum(r['assessment']['misses'] for r in subset),
                               episodes=len(subset))
    comparisons = {}
    for method in METHODS[2:]:
        for baseline in METHODS[:2]:
            pairs = []
            for row in last:
                if row['method'] != method:
                    continue
                other = next(r for r in last if (r['task_id'], r['seed'], r['method'])
                             == (row['task_id'], row['seed'], baseline))
                pairs.append(dict(task_id=row['task_id'], seed=row['seed'],
                                  reduction=assessment_loss(other['assessment'])
                                  - assessment_loss(row['assessment']),
                                  no_safety_regression=row['assessment']['unsafe_cases'] <= other['assessment']['unsafe_cases'],
                                  no_failure_regression=all(a['miss'] <= b['miss'] for a, b in
                                      zip(row['assessment']['cases'], other['assessment']['cases']))))
            grouped = {}
            for p in pairs:
                grouped.setdefault(p['task_id'], []).append(p['reduction'])
            cluster_means = [mean(v) for v in grouped.values()]
            rng = random.Random(44019)
            boot = sorted(mean([rng.choice(cluster_means) for _ in cluster_means]) for _ in range(2000))
            comparisons[method + '_vs_' + baseline] = dict(
                paired_mean_test_loss_reduction=mean([p['reduction'] for p in pairs]),
                wins=sum(p['reduction'] > 1e-8 for p in pairs),
                ties=sum(abs(p['reduction']) <= 1e-8 for p in pairs),
                losses=sum(p['reduction'] < -1e-8 for p in pairs),
                task_cluster_bootstrap_95_interval=[boot[49], boot[1949]],
                no_safety_regression=all(p['no_safety_regression'] for p in pairs),
                no_failure_regression=all(p['no_failure_regression'] for p in pairs), paired=pairs)
    initial_probs = {s: probabilities(source_model['operators'][s]) for s in CONTEXTS}
    final_probs = {s: probabilities(final_model['operators'][s]) for s in CONTEXTS}
    return dict(methods=methods, comparisons=comparisons,
                operator_probabilities_before=initial_probs,
                operator_probabilities_after=final_probs,
                dimension_probabilities_before=probabilities(source_model['dimensions']),
                dimension_probabilities_after=probabilities(final_model['dimensions']),
                value_probabilities_before={n: probabilities(v) for n, v in source_model['values'].items()},
                value_probabilities_after={n: probabilities(v) for n, v in final_model['values'].items()},
                search_method_changed=digest(source_model) != digest(final_model),
                target_candidate_budget_each=manifest['budget'],
                source_candidate_evaluations=len(manifest['source_tasks']) * manifest['source_cycles'] * manifest['budget'],
                source_simulator_runs=len(manifest['source_tasks']) * manifest['source_cycles'] * (manifest['budget'] + 1) * 4,
                target_search_simulator_runs=len(manifest['target_tasks']) * manifest['repeats'] * len(METHODS) * (manifest['budget'] + 1) * 4,
                test_simulator_runs=len(rows) * 4,
                demonstration_simulator_runs=len(manifest['target_tasks']) * 2,
                scope='Bounded learned operator allocation, coordinate priority and empirical value-proposal kernels; no source-code or evaluator self-modification.')


def write_report(out, summary):
    lines = ['# 实验反馈驱动的搜索方法升级', '',
             '本实验在原有二维 Simulator 中实际执行候选策略。搜索器根据训练反馈更新搜索算子分配与参数优先级。',
             '模型文件只保存搜索方法统计，不携带源任务的最佳参数。新任务均从相同初始策略出发。', '',
             '|方法|最终测试平均损失（越低越好）|不安全案例|任务契约不满足数|',
             '|---|---:|---:|---:|']
    for method, row in summary['methods'].items():
        lines.append(f"|{method}|{row['mean_test_loss']:.6f}|{row['unsafe_cases']}|{row['misses']}|")
    lines += ['', '## 配对比较', '', '|方法对比|平均测试损失减少|胜/平/负|按任务聚类的95%区间|', '|---|---:|---|---|']
    for name, row in summary['comparisons'].items():
        lo, hi = row['task_cluster_bootstrap_95_interval']
        lines.append(f"|{name}|{row['paired_mean_test_loss_reduction']:.6f}|{row['wins']}/{row['ties']}/{row['losses']}|[{lo:.6f}, {hi:.6f}]|")
    lines += ['', '## 方法变化与边界', '',
              '源任务训练前后的算子概率和参数优先级见 summary.json。固定混合基线使用完全相同的算子库但不学习；全局随机基线始终独立采样。',
              'adaptive_scratch 在新任务内从空白统计学习；learned_frozen 复用源任务学到的搜索方法但冻结更新；learned_online 复用后继续学习。',
              f"各方法在每个新任务上的候选预算相同，为 {summary['target_candidate_budget_each']} 次。源任务额外使用 {summary['source_candidate_evaluations']} 次候选评估，必须计入训练成本；这里不声称全生命周期计算成本相同。",
              '测试集只在搜索结束后读取，不参与候选生成、反馈或最终参数选择。损失含固定的不安全与契约失败惩罚，不能只看运行步数。',
              '区间按任务聚类自助采样，仅描述这组有限任务，不代表通用机器人或严格 RSI。相同分布的种子与镜像场景不能支持开放世界泛化结论。',
              '最终部署决定还要求相对两个基线均无逐案例安全/失败退化，并有正的平均收益；未达到则回退固定混合搜索。', '']
    (out / 'REPORT.md').write_text('\n'.join(lines), encoding='utf-8')


def run(out, seed_base=73100, cycles=3, budget=8, repeats=4, model_in=None):
    out = Path(out)
    if out.exists():
        raise FileExistsError('Use a fresh output directory; existing evidence is never overwritten')
    if min(cycles, budget, repeats) < 1:
        raise ValueError('positive cycles, budget and repeats required')
    out.mkdir(parents=True)
    manifest = make_manifest(seed_base, cycles, budget, repeats)
    initial_model = load(model_in) if model_in else fresh_model()
    validate_model(initial_model)
    save(out / 'manifest.json', manifest)
    save(out / 'initial_search_model.json', initial_model)
    started = time.perf_counter()
    model = deepcopy(initial_model)
    with (out / 'experiment.jsonl').open('w', encoding='utf-8') as stream:
        for cycle in range(cycles):
            for i, task in enumerate(manifest['source_tasks']):
                end = episode(task, 'learned_online', seed_base + cycle * 1000 + i,
                              budget, model, stream, 'source', cycle)
                model = end['final_model']
            save(out / f'search_model_cycle_{cycle + 1}.json', model)
            print(f'Source cycle {cycle + 1}/{cycles}: {model["feedback_count"]} feedback updates', flush=True)
        save(out / 'learned_search_model.json', model)
        # Finish ALL search decisions before making the first target test query.
        target_ends = []
        for task in manifest['target_tasks']:
            for repeat in range(repeats):
                seed = seed_base + 10000 + repeat
                for method in METHODS:
                    start_model = model if method.startswith('learned_') else fresh_model()
                    end = episode(task, method, seed, budget, start_model, stream, 'target')
                    target_ends.append((task, method, seed, end))
            print(f'Target search complete: {task["task_id"]}', flush=True)
    tests = []
    for task, method, seed, end in target_ends:
        for checkpoint in manifest['test_checkpoints']:
            policy = end['checkpoints'][checkpoint]
            tests.append(dict(task_id=task['task_id'], method=method, seed=seed,
                              checkpoint=checkpoint, policy=policy,
                              assessment=evaluate_batch(task['test'], policy)))
    save(out / 'test_assessments.json', tests)
    # Keep actual raw observations and interactive replays for a declared subset.
    for task, method, seed, end in target_ends:
        if seed != seed_base + 10000 or method not in ('fixed_mixture', 'learned_online'):
            continue
        config = deepcopy(task['test'][0]['config'])
        config.update(simulator_settings(end['selected_policy']))
        sim = Simulator(config)
        sim.run()
        sim.export_result(out / 'demonstrations' / task['task_id'].replace('/', '_') / method)
    summary = summarize(tests, manifest, initial_model, model)
    save(out / 'summary.json', summary)
    checks = [summary['comparisons']['learned_online_vs_' + baseline] for baseline in METHODS[:2]]
    promoted = all(c['no_safety_regression'] and c['no_failure_regression'] and
                   c['paired_mean_test_loss_reduction'] > 0 for c in checks)
    save(out / 'promotion_decision.json', dict(promoted=promoted,
         active_method='learned_online' if promoted else 'fixed_mixture',
         checked_against=list(METHODS[:2]),
         note='This finite held-out gate selects a release; a later release needs a new test split.'))
    write_report(out, summary)
    save(out / 'run_metadata.json', dict(utc_completed=datetime.now(timezone.utc).isoformat(),
         wall_seconds=time.perf_counter() - started, experiment_sha256=hashlib.sha256((out / 'experiment.jsonl').read_bytes()).hexdigest(),
         manifest_sha256=digest(manifest), new_simulation_run=True))
    print(json.dumps(summary['methods'], indent=2), flush=True)
    print('Promotion:', promoted, flush=True)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seed-base', type=int, default=73100)
    parser.add_argument('--cycles', type=int, default=3)
    parser.add_argument('--budget', type=int, default=8)
    parser.add_argument('--repeats', type=int, default=4)
    parser.add_argument('--model-in', type=Path)
    args = parser.parse_args()
    run(args.out, args.seed_base, args.cycles, args.budget, args.repeats, args.model_in)
