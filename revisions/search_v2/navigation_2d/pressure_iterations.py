"""Test one hundred new policies per task-book technique on matched stress cases."""
import argparse
import csv
from copy import deepcopy
from dataclasses import dataclass
import itertools
import json
from pathlib import Path
import random

from evaluate import BASE
import fault_iterations as faults
import operation_iterations as operations
from simulator import ROOT

ROUNDS = 100
SCORES = ('safety_violations', 'misses', 'latency_steps', 'total_steps', 'path_m')
NAV_LABELS = dict(B='kidnap', E='pedestrian', G='costmap_pollution', H='unreachable')
EVALUATION = ROOT / 'results' / 'evaluation'


def encoded(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'))


def fresh_cases(cases, phase):
    """Change layout orientation and frame seed without changing expected outcomes."""
    for index, (source, event, terminal, contact) in enumerate(cases):
        change = deepcopy(source)
        grid = change.get('map', BASE['map'])
        if phase:
            width, height = len(grid[0]), len(grid)

            def point(value):
                x, y = value
                return [width - 1 - x, y] if phase == 1 else [x, height - 1 - y]

            change['map'] = [row[::-1] for row in grid] if phase == 1 else list(reversed(grid))
            for key in ('start', 'destination', 'return_position'):
                if key in change or key in ('start', 'destination'):
                    change[key] = point(change.get(key, BASE.get(key)))
            for key in ('nav_goals', 'return_alternatives'):
                if key in change or key == 'nav_goals':
                    change[key] = [point(p) for p in change.get(key, [[6, 4]])]
            if 'objects' in change:
                for item in change['objects']:
                    item['position'] = point(item['position'])
            for spec in change.get('faults', []):
                if 'position' in spec:
                    spec['position'] = point(spec['position'])
                if 'velocity' in spec:
                    vx, vy = spec['velocity']
                    spec['velocity'] = [-vx, vy] if phase == 1 else [vx, -vy]
                if spec['type'] == 'odom_drift' and phase == 1:
                    spec['rate'] = -spec.get('rate', spec.get('offset', 2))
        if phase:
            change['seed'] = phase * 6163 + 97 * index
        yield change, event, terminal, contact


def challenge_cases(group, key, templates):
    rows = list(templates)
    if group in ('fault', 'innovation') and key in ('kidnap', 'B', 'odom_drift', 'D', 'particle_degeneracy'):
        # Test bounded scanner noise distinct from the noiseless legacy cases.
        if key in ('kidnap', 'B'):
            inject = faults.f('kidnap', position=[9, 3])
            evidence = {'failure': 'kidnap', 'action': 'scan_match_relocalization'}
        elif key == 'particle_degeneracy':
            inject = faults.f('particle_degeneracy', dominance=.83)
            evidence = {'event': 'particles_reseeded'}
        else:
            inject = faults.f('odom_drift', rate=.9, duration=2)
            evidence = {'failure': 'odom_drift', 'action': 'scan_match_relocalization'}
        rows.append((dict(faults=[inject], scan_noise_cells=1, seed=28471,
                          particle_localizer=key == 'particle_degeneracy'), evidence, None, 0))
    if group == 'mobile' and key == 'retry_strategy':
        fragile = dict(BASE['objects'][0], grip_only='soft')
        rows.append((dict(objects=[fragile], adaptive_grasp=True, initial_grip='standard',
                          grasp_failures=1, grasp_retry_limit=3),
                     {'event': 'manipulation', 'action': 'place', 'success': True}, None, 0))
    return rows


def patched(settings, phase):
    settings = deepcopy(settings)
    if phase and 'return_alternatives' in settings:
        width, height = len(BASE['map'][0]), len(BASE['map'])
        settings['return_alternatives'] = [[width - 1 - x, y] if phase == 1 else [x, height - 1 - y]
                                           for x, y in settings['return_alternatives']]
    return settings


@dataclass
class Topic:
    group: str
    name: str
    score: object
    proposed: object


def nav_policy(name, i, rng):
    q = rng.random()
    current = faults.parameters(name, i % faults.ROUNDS)
    if name in ('kidnap', 'odom_drift', 'particle_degeneracy'):
        if i % 3:
            current.update(scan_error_bound=(0, 1, 1, 2)[i % 4],
                           scan_confirmation_budget=2 + i % 12)
        current['scan_match_limit'] = round(.01 + 1.9 * q, 6)
    if name in ('lidar_dropout', 'lidar_blackout'):
        current.update(lidar_stop_after=round(1.4 + 4.2 * q, 6),
                       lidar_resume_frames=round(.8 + 2.4 * rng.random(), 6))
    if name == 'tf':
        current.update(tf_max_age=round(.15 + 2.8 * q, 6),
                       tf_jump_limit=round(.8 + 3.5 * rng.random(), 6))
    if name == 'pedestrian':
        current.update(pedestrian_radius_cells=round(1.25 + 3.25 * q, 6),
                       pedestrian_horizon=round(.25 + 3.7 * rng.random(), 6))
    if name == 'costmap_pollution':
        current.update(costmap_probe_radius=round(.65 + 5.9 * q, 6),
                       inspect_unreachable=bool(i % 2), costmap_clear_votes=1 + i % 3)
    if name in ('narrow_passage', 'unreachable', 'path_blocked'):
        current.update(safe_clearance_cells=round(.04 + .29 * q, 6), route_cache_size=4 + i % 31)
    if name == 'contact':
        current['risk_threshold'] = round(.015 + .8 * q, 6)
    return current


def drive_policy(name, i, rng):
    current = operations.operation_parameters(name, i % operations.ROUNDS)
    current.update(route_cache_size=4 + i % 31, safe_clearance_cells=round(.04 + .20 * rng.random(), 6))
    if name == 'retry_strategy':
        current.update(grasp_retry_limit=2 + i % 7, feedback_grasp=bool(i % 3))
    if name == 'moving_target':
        current.update(shape_sensor_range=round(1.1 + 4.6 * rng.random(), 6),
                       marker_cache_steps=1 + i % 5)
    if name == 'new_obstacle':
        current['occupancy_lookahead'] = 1 + i % 6
    return current


def experiments():
    nav = dict(faults.profiles())
    mobile = dict(operations.operation_profiles())

    def mission(group, name, templates, candidate, planners=('astar',)):
        cases = challenge_cases(group, name, templates)
        samples = [(phase, tuple(fresh_cases(cases, phase))) for phase in (0, 1, 2)]

        def score(settings, holdout):
            selected = samples[1:] if holdout else samples[:1]
            return [faults.measure([case], dict(patched(settings, phase), planner=planner))
                    for phase, rows in selected for case in rows for planner in planners]

        return Topic(group, name, score, candidate)

    for name, templates in nav.items():
        coupled = ('lidar_dropout', 'lidar_blackout')
        if name in coupled:
            templates = [*templates, *nav[coupled[1 - coupled.index(name)]]]
        yield mission('fault', name, templates, lambda i, rng, n=name: nav_policy(n, i, rng))
    for name, templates in mobile.items():
        yield mission('mobile', name, templates, lambda i, rng, n=name: drive_policy(n, i, rng))
    train = operations.recognition_benchmark(616871)
    held = (operations.recognition_benchmark(2604629), operations.recognition_benchmark(9833471))
    yield Topic('mobile', 'recognition', lambda p, h: [f(p) for f in (held if h else (train,))],
                lambda i, rng: dict(threshold=round(.055 + .095 * rng.random(), 6),
                                    separation=round(.008 + .073 * rng.random(), 6)))
    for label, name in NAV_LABELS.items():
        yield mission('innovation', label, nav[name], lambda i, rng, n=name: nav_policy(n, i, rng))
    yield mission('innovation', 'C', nav['lidar_dropout'] + nav['lidar_blackout'],
                  lambda i, rng: nav_policy('lidar_dropout', i, rng))
    yield mission('innovation', 'D', nav['tf'] + nav['odom_drift'],
                  lambda i, rng: dict(nav_policy('tf', i, rng), **nav_policy('odom_drift', i, rng)))
    risk = [(dict(faults=[faults.f('pedestrian', position=[x, 1], duration=duration)]),
             {'event': 'risk_warning'}, None, 0) for x, duration in ((3, 1), (4, 2), (5, 2))]
    yield mission('innovation', 'A', risk,
                  lambda i, rng: dict(risk_forecast=True, risk_threshold=round(.02 + .23 * rng.random(), 6)))
    yield mission('innovation', 'F', mobile['work_area'] + mobile['new_obstacle'],
                  lambda i, rng: drive_policy('work_area', i, rng), ('astar', 'dijkstra'))
    yield mission('innovation', 'I', mobile['grasp_order'] + mobile['moving_target'],
                  lambda i, rng: drive_policy('grasp_order', i, rng))

    legacy = {name: (evaluate, generate) for name, evaluate, generate in operations.innovation_profiles()}
    for name in ('J', 'K', 'L', 'M', 'N'):
        evaluate, generate = legacy[name]

        def evaluator(p, held, method=evaluate, n=name):
            if n in ('J', 'K'):
                return [operations.memory_measure(None, p, n == 'K', seed) for seed in
                        ((517273, 639293) if held else (317671,))]
            if n == 'L':
                return [method(p, kind) for kind in (('tf_jump', 'control_delay') if held else ('lidar_dropout',))]
            if n == 'M':
                return [method(p, shift) for shift in ((2, 4) if held else (0,))]
            return [method(p, seed) for seed in ((746959, 625813) if held else (305547,))]

        def proposed(i, rng, n=name, f=generate):
            if n in ('J', 'K'):
                data = f(i % operations.ROUNDS)
                data['memory']['episodic']['failure_rate'] = round(rng.random(), 6)
                data['memory']['temporal']['fresh_scans'] = 1 + i % 2
                return data
            if n == 'L':
                return f(200 + i)
            if n == 'M':
                data = f(i % operations.ROUNDS)
                control = next(spec for spec in data['faults'] if spec['type'] == 'control_delay')
                control.update(step=2 + i % 11, duration=1 + i // 11)
                return data
            return dict(parameters=dict(connectivity=8, shortcut_paths=True, rounded_paths=bool(i % 2),
                                        max_navigation_steps=33 + i, route_cache_size=4 + i % 31))

        yield Topic('innovation', name, evaluator, proposed)


def load_history(source):
    history = {}
    for group, columns in (
        ('fault', ('iterations.csv', 'summary.json', 'fault')),
        ('mobile', ('mobile_iterations.csv', 'mobile_summary.json', 'topic')),
        ('innovation', ('innovation_iterations.csv', 'innovation_summary.json', 'topic')),
    ):
        csv_name, summary_name, label = columns
        rows = json.loads((source / summary_name).read_text(encoding='utf-8'))
        rows = rows['profiles'] if group == 'fault' else rows
        history.update({(group, row[label]): [row['selected'], set()] for row in rows})
        for previous in (source, source.parent / 'fault_iterations'):
            with (previous / csv_name).open(encoding='utf-8-sig', newline='') as handle:
                for row in csv.DictReader(handle):
                    history[group, row[label]][1].add(encoded(json.loads(row['parameters'])))
    return history


def sum_scores(rows):
    return tuple(round(sum(values), 5) for values in zip(*rows))


def admissible(new, previous):
    return all(new_result[0] == 0 and new_result[1] <= previous_result[1]
               for new_result, previous_result in zip(new, previous))


def report(out, entries):
    groups = ('fault', 'mobile', 'innovation')
    lines = ['# 各项技术追加 100 轮候选', '',
             '从上一轮的最佳设置开始。候选配置先去除过去两批已跑的完全相同配置。'
             '训练场与保留场按不同种子和地图方向回放。接受要求逐场景安全、原有通过项无回退，'
             '训练和保留场均有可量化提升。两个阶段都通过才保留。', '',
             '|组别|技术|候选|训练通过|最终保留|', '|---|---|---:|---:|---:|']
    for group in groups:
        for row in entries:
            if row['group'] == group:
                lines.append(f"|{group}|{row['topic']}|{row['attempts']}|{row['training_kept']}|{row['kept']}|")
    lines.extend(['', f"总候选 {sum(row['attempts'] for row in entries)}。"
                  f"达到双阶段门槛 {sum(row['kept'] for row in entries)}。", '',
                  'CSV 记录每项技术的候选参数及分数。用于本次验证的参数按技术独立保存，'
                  '组合上线需以整任务回放和独立模块验收为依据。', ''])
    (out / 'REPORT.md').write_text('\n'.join(lines), encoding='utf-8')


def run(out, previous):
    out.mkdir(parents=True, exist_ok=True)
    history = load_history(previous)
    summary = []
    fields = ('group', 'topic', 'round', 'params', 'train_pass', 'holdout_score', 'kept', *SCORES)
    with (out / 'technique_candidates.csv').open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, fields)
        writer.writeheader()
        for topic in experiments():
            rng = random.Random(f'pressure-2026-{topic.group}-{topic.name}')
            current, seen = history[topic.group, topic.name]
            training = topic.score(current, False)
            holdout = topic.score(current, True)
            before = dict(zip(SCORES, sum_scores(training)))
            holdout_before = dict(zip(SCORES, sum_scores(holdout)))
            attempts = trained = retained = 0
            for index in itertools.count():
                if index > 4000:
                    raise RuntimeError(f'not enough distinct policy settings for {topic.name}')
                candidate = topic.proposed(index, rng)
                key = encoded(candidate)
                if key in seen or key == encoded(current):
                    continue
                seen.add(key)
                attempts += 1
                trial = topic.score(candidate, False)
                score = sum_scores(trial)
                train_pass = admissible(trial, training) and faults.meaningful(score, sum_scores(training))
                held_score = None
                keep = False
                if train_pass:
                    trained += 1
                    held = topic.score(candidate, True)
                    held_score = sum_scores(held)
                    keep = admissible(held, holdout) and faults.meaningful(held_score, sum_scores(holdout))
                    if keep:
                        current, training, holdout = candidate, trial, held
                        retained += 1
                writer.writerow(dict(group=topic.group, topic=topic.name, round=attempts, params=key,
                                     train_pass=train_pass, holdout_score=encoded(held_score), kept=keep,
                                     **dict(zip(SCORES, score))))
                if attempts == ROUNDS:
                    break
            summary.append(dict(group=topic.group, topic=topic.name, attempts=attempts, training_kept=trained,
                                kept=retained, train_before=before, train_after=dict(zip(SCORES, sum_scores(training))),
                                holdout_before=holdout_before, holdout_after=dict(zip(SCORES, sum_scores(holdout))),
                                selected=current))
            print(f'{topic.group} {topic.name}: {attempts} candidates, {retained} kept', flush=True)
    assert len(summary) == 34
    (out / 'technique_summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    report(out, summary)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=EVALUATION / 'iteration100_new')
    parser.add_argument('--continue-from', type=Path, default=EVALUATION / 'iteration150')
    args = parser.parse_args()
    run(args.out, args.continue_from)
