"""Matched large-map workloads for actual perception and planning upgrades."""
import argparse
import csv
import json
import math
import random
from pathlib import Path

from evaluate import BASE
from perception_index import ObstacleCameraIndex, scan_index
from sensors import approximate_candidates
from simulator import ROOT, Simulator


def route_length(route):
    return sum(math.dist(a, b) for a, b in zip(route, route[1:]))


def checked_route(sim, start, goal):
    route = sim.plan(start, goal)
    if route is not None:
        assert route[0] == start and route[-1] == goal
        assert all(cell not in sim.known_blocked and sim.free(cell)
                   for a, b in zip(route, route[1:]) for cell in sim.segment_cells(a, b))
    return route


def match_camera(models, index, position, excluded):
    original = []
    for model in models:
        if model['id'] not in excluded:
            closest = min(map(tuple, model['cells']),
                          key=lambda cell: math.dist(position, cell))
            if math.dist(position, closest) <= index.radius:
                original.append((model, closest))
    assert original == list(index.nearby(position, excluded))
    x, y = position
    r, size = index.radius, index.bucket_size
    bucket_models = set().union(*(index.buckets.get((bx, by), ())
                                 for bx in range((x-r)//size, (x+r)//size+1)
                                 for by in range((y-r)//size, (y+r)//size+1)))
    return len(models) - len(excluded), sum(models[i]['id'] not in excluded for i in bucket_models)


def run(out):
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    total_matches = range(1, 11)
    for track in total_matches:
        scene = ROOT/'scenarios'/'large'/f'large_{track:02}.json'
        config = json.loads(scene.read_text(encoding='utf-8'))
        rng = random.Random(7467243 + track)
        models = config['obstacle_models']
        camera = ObstacleCameraIndex(models)
        index = scan_index(tuple(config['map']), config['scan_directions'])
        points = list(index.signatures)
        queries = [(start, index.signatures[start]) for start in rng.sample(points, 10)]
        baseline = Simulator(dict(config, route_cache_size=0, use_goal_index=False))
        candidate = Simulator(dict(config, route_cache_size=8, use_goal_index=False))
        for number, (start, true_reading) in enumerate(queries, 1):
            scan_position = start
            noise = number % 3
            readings = tuple(max(0, value + rng.randint(-noise, noise)) for value in true_reading)
            limit, separation = (.45, .125) if noise else (0, .125)
            expected = approximate_candidates(config['map'], readings, limit, separation)
            assert index.approximate(readings, limit, separation) == expected
            bounded = {p for p, nominal in index.signatures.items()
                       if all(abs(a-b) <= noise for a, b in zip(readings, nominal))}
            pool = index.pool(readings, noise)
            assert index.bounded(readings, noise) == bounded and start in bounded
            indexed = len(pool)
            excluded = {model['id'] for model in rng.sample(models, 4 * number)}
            original_models, nearby_models = match_camera(models, camera, start, excluded)
            goal = rng.choice([p for p in points if math.dist(p, start) >= 18])
            baseline.known_blocked.clear()
            candidate.known_blocked.clear()
            initial = checked_route(baseline, start, goal)
            if initial is None:
                # Some generated free pockets are outside the main navigation
                # graph. Repeat from a station with certified mesh connectivity.
                stations = list(map(tuple, config['layout_meta']['stations']))
                start, goal = rng.sample(stations, 2)
                initial = checked_route(baseline, start, goal)
            assert initial is not None
            assert checked_route(candidate, start, goal) == initial
            footprint = {cell for a, b in zip(initial, initial[1:]) for cell in baseline.segment_cells(a, b)}
            blocker = rng.choice([p for p in points if p not in footprint and p not in (start, goal)
                                  and math.dist(p, start) > 9])
            reference_nodes, candidate_nodes = baseline.expanded_nodes, candidate.expanded_nodes
            baseline.known_blocked.add(blocker)
            candidate.known_blocked.add(blocker)
            check, cached = checked_route(baseline, start, goal), checked_route(candidate, start, goal)
            assert check is not None and cached is not None
            assert route_length(cached) <= route_length(check) + 1e-8
            reference_nodes = baseline.expanded_nodes - reference_nodes
            candidate_nodes = candidate.expanded_nodes - candidate_nodes
            # Blocking the goal must invalidate a cache hit before use.
            before = candidate.route_cache.hits
            candidate.known_blocked.add(goal)
            assert checked_route(candidate, start, goal) is None
            assert candidate.route_cache.hits == before
            candidate.known_blocked.clear()
            assert checked_route(candidate, start, goal) == initial
            # Cache an independently planned path under occupied conditions.
            candidate.route_cache.entries.clear()
            candidate.known_blocked.add(blocker)
            assert checked_route(candidate, start, goal) == check
            candidate.known_blocked.clear()
            before = candidate.route_cache.hits
            assert checked_route(candidate, start, goal) == initial
            assert candidate.route_cache.hits == before
            rows.append(dict(track=track, query=number, scan_position=scan_position, scan_reading=readings,
                             route_start=start, route_goal=goal, new_blocker=blocker,
                             scan_before=len(points), scan_after=indexed,
                             camera_before=original_models, camera_after=nearby_models,
                             planner_before=reference_nodes, planner_after=candidate_nodes,
                             route_m_before=round(route_length(check)*baseline.cell_size, 5),
                             route_m_after=round(route_length(cached)*candidate.cell_size, 5)))

    with (out/'structural_probes.csv').open('w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.DictWriter(handle, rows[0])
        writer.writeheader()
        writer.writerows(rows)
    summary = dict(paired_per_algorithm=len(rows))
    for name in ('scan', 'camera', 'planner'):
        before = sum(row[name+'_before'] for row in rows)
        after = sum(row[name+'_after'] for row in rows)
        summary[name] = dict(before=before, after=after, relative_reduction=round(1-after/before, 6))
        assert summary[name]['relative_reduction'] > .2
    (out/'structural_summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print('Paired pressure probes:', summary, flush=True)
    return summary


def grasp_examples(out):
    fragile = dict(BASE['objects'][0], grip_only='soft')
    base = dict(BASE, objects=[fragile], adaptive_grasp=True, initial_grip='standard',
                grasp_failures=1, grasp_retry_limit=3)
    rows, directories = [], []
    for active in (False, True):
        name = 'grasp_feedback_on' if active else 'grasp_feedback_off'
        sim = Simulator(dict(base, task_id=name, feedback_grasp=active))
        assert sim.run() == active
        assert sim.collisions == 0
        assert bool([event for event in sim.events if event['event'] == 'grasp_feedback_retry']) == active
        rows.append(dict(task=name, success=active, terminal=sim.failure,
                         missed_picks=sum(item['action'] == 'pick' and not item['success']
                                          for item in sim.operations),
                         changed_grips=sum(event['event'] == 'grasp_strategy_changed' for event in sim.events)))
        directory = out/'structural_examples'/name
        sim.export_result(directory)
        directories.append(directory)
    (out/'grasp_feedback_comparison.json').write_text(json.dumps(rows, indent=2)+'\n', encoding='utf-8')
    return directories


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=ROOT/'results'/'evaluation'/'iteration100_new')
    run(parser.parse_args().out)
