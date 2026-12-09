import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simulator import Simulator

class SimulatorTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT/'scenarios'/'baseline.json').read_text(encoding='utf-8-sig'))

    def test_full_task_and_evidence(self):
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        self.assertEqual(sim.pos, tuple(self.config['start']))
        self.assertTrue(all(item['state'] == 'placed' for item in sim.items.values()))
        with tempfile.TemporaryDirectory() as d:
            sim.export_result(d)
            result = json.loads((Path(d)/'result.json').read_text(encoding='utf-8'))
            self.assertEqual(result['status'], 'success')
            for evidence in result['evidence']:
                self.assertTrue((Path(d)/evidence).is_file())

    def test_planners_avoid_walls(self):
        sim = Simulator(self.config)
        paths = [sim.plan((1,1), (12,6), name) for name in ('astar', 'dijkstra')]
        self.assertEqual(len(paths[0]), len(paths[1]))
        self.assertTrue(all(sim.free(p) for path in paths for p in path))

    def test_unreachable_safe_stop(self):
        sim = Simulator(self.config)
        self.assertFalse(sim.navigate((0,0)))
        self.assertTrue(sim.stopped)
        self.assertEqual(sim.failure, 'unreachable')

    def test_blackout_stops(self):
        self.config['faults'] = [{'type':'lidar_blackout','step':1}]
        sim = Simulator(self.config)
        self.assertFalse(sim.run())
        self.assertEqual(sim.failure, 'lidar_blackout')
        self.assertTrue(sim.stopped)

    def test_short_dropout_waits_then_resumes(self):
        self.config['faults'] = [{'type':'lidar_dropout','step':2,'duration':2}]
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        missing = [e for e in sim.events if e['event'] == 'sensor_missing']
        self.assertEqual(len(missing), 2)
        self.assertTrue(any(e.get('action') == 'wait_for_fresh_scan' for e in sim.events))
        self.assertFalse(any(e['event'] == 'safe_stop' for e in sim.events))

    def test_blackout_detected_after_three_missing_samples(self):
        self.config['faults'] = [{'type':'lidar_blackout','step':1,'duration':10}]
        sim = Simulator(self.config)
        self.assertFalse(sim.run())
        self.assertEqual(sim.steps, 3)
        self.assertEqual(len(sim.path), 1)
        self.assertEqual(sim.failure, 'lidar_blackout')

    def test_scan_matching_stops_on_ambiguous_observation(self):
        sim = Simulator(dict(self.config,scan_directions=4))
        # An impossible estimate causes a scan mismatch; ambiguous readings must not guess.
        from sensors import scan, candidates
        point = next((x, y) for y, row in enumerate(sim.grid) for x, c in enumerate(row)
                     if c != '#' and len(candidates(sim.grid, scan(sim.grid, (x, y)))) > 1)
        sim.pos = point
        sim.estimated = next((x, y) for y, row in enumerate(sim.grid) for x, c in enumerate(row)
                             if c != '#' and scan(sim.grid, (x, y)) != scan(sim.grid, point))
        self.assertFalse(sim.sample_and_diagnose())
        self.assertEqual(sim.failure, 'localization_ambiguous')

    def test_carried_object_moves_with_robot(self):
        sim = Simulator(self.config)
        self.assertTrue(sim.navigate([3, 2]))
        self.assertTrue(sim.manipulate({'action':'pick','object_id':'box_1'}))
        self.assertTrue(sim.navigate([4, 2]))
        self.assertEqual(sim.items['box_1']['position'], [4, 2])

    def test_blocked_route_replans_from_observation(self):
        self.config['faults'] = [{'type':'path_blocked','step':1,'position':[1,2]}]
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        self.assertGreater(sim.replans, 0)
        self.assertTrue(any(e.get('failure') == 'path_blocked' and e.get('action') == 'replan' for e in sim.events))
        self.assertEqual(sim.collisions, 0)

    def test_grasp_failure_retries(self):
        self.config['grasp_failures'] = 1
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        self.assertTrue(any(e['event'] == 'grasp_retry' for e in sim.events))
        self.assertTrue(any(not e['success'] for e in sim.operations))

    def test_tf_interruption_stops_before_motion(self):
        self.config['faults'] = [{'type':'tf_interrupt','step':1}]
        sim = Simulator(self.config)
        self.assertFalse(sim.run())
        self.assertEqual(sim.failure, 'tf_interrupt')
        self.assertEqual(sim.movement_steps, 0)

    def test_duplicate_object_rejected(self):
        self.config['objects'].append(dict(self.config['objects'][0]))
        with self.assertRaises(ValueError):
            Simulator(self.config)

    def test_experience_transfer_between_tasks(self):
        from experience import learn, load
        self.config['task_id'] = 'source'
        self.config['faults'] = [{'type':'pedestrian','step':1,'position':[2,1],'duration':2}]
        source = Simulator(self.config)
        self.assertTrue(source.run())
        with tempfile.TemporaryDirectory() as d:
            file = Path(d)/'memory.json'
            self.assertIsNotNone(learn(source, file))
            memory = load(file)
            next_config = dict(self.config, task_id='new_scene', experience=memory,
                               faults=[{'type':'pedestrian','step':1,'position':[4,1],'duration':1}])
            target = Simulator(next_config)
            self.assertTrue(target.run())
            self.assertEqual(target.pedestrian_radius, 3)
            self.assertTrue(any(e['event']=='experience_used' and e['source_task']=='source' for e in target.events))
            self.assertTrue(any(e['event']=='pedestrian_detected' for e in target.events))
            no_memory = dict(next_config); no_memory.pop('experience')
            control = Simulator(no_memory); self.assertTrue(control.run())
            self.assertFalse(any(e['event']=='pedestrian_detected' for e in control.events))

    def test_experience_cannot_weaken_safety(self):
        self.config['experience'] = {'kind':'pedestrian_clearance', 'radius_cells':0}
        with self.assertRaises(ValueError):
            Simulator(self.config)

    def test_moving_pedestrian_prediction_uses_observed_motion(self):
        self.config['faults'] = [{'type':'pedestrian','step':1,'position':[4,1], 'velocity':[-1,0], 'duration':3}]
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        alerts = [e for e in sim.events if e['event']=='pedestrian_detected']
        self.assertTrue(any(e['position'] == (3,1) and e['predicted'] == (2,1) for e in alerts))
        self.assertEqual(sim.collisions, 0)

    def test_moving_target_replans_and_is_placed(self):
        self.config['faults'] = [{'type':'move_object','step':1,'object_id':'box_1','position':[3,3]}]
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        self.assertTrue(any(e['event']=='grasp_retry' for e in sim.events))
        self.assertEqual(sim.items['box_1']['state'], 'placed')

    def test_observation_and_config_are_independent_copies(self):
        sim = Simulator(self.config)
        self.config['objects'][0]['position'][0] = 99
        view = sim.observe()
        view['objects'][0]['position'][0] = 99
        self.assertNotEqual(sim.items['box_1']['position'][0], 99)
        sim.reset()
        self.assertNotEqual(sim.items['box_1']['position'][0], 99)

    def test_reset_clears_state_after_task(self):
        sim = Simulator(self.config)
        self.assertTrue(sim.run())
        view = sim.reset()
        self.assertEqual(view['position'], self.config['start'])
        self.assertIsNone(view['carried'])
        self.assertTrue(all(obj['state']=='available' for obj in view['objects']))
        self.assertEqual(sim.steps, 0)

    def test_grasp_retries_are_bounded(self):
        self.config['grasp_failures'] = 4
        sim = Simulator(self.config)
        self.assertFalse(sim.run())
        self.assertEqual(sim.failure, 'manipulation_failed')
        self.assertEqual(len(sim.operations), 3)
        self.assertTrue(sim.stopped)

    def test_planners_on_seeded_random_maps(self):
        import random
        from collections import deque
        for seed in range(20):
            rng = random.Random(seed)
            rows = ['#########']
            for y in range(1, 8):
                rows.append('#' + ''.join('.' if (x,y) in ((1,1),(7,7)) or rng.random()>0.25 else '#' for x in range(1,8)) + '#')
            rows.append('#########')
            cfg = dict(self.config, map=rows, start=[1,1], objects=[], destination=[7,7])
            sim = Simulator(cfg)
            queue = deque([((1,1),0)]); seen={(1,1)}; expected=None
            while queue:
                point, distance = queue.popleft()
                if point == (7,7):
                    expected=distance; break
                for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
                    nxt=(point[0]+dx,point[1]+dy)
                    if sim.free(nxt) and nxt not in seen:
                        seen.add(nxt); queue.append((nxt,distance+1))
            for algorithm in ('astar','dijkstra'):
                path=sim.plan((1,1),(7,7),algorithm)
                self.assertEqual(None if path is None else len(path)-1, expected, (seed,algorithm))
                if path:
                    self.assertTrue(all(sim.free(point) for point in path))

    def test_kidnapping_with_unique_scan_recovers(self):
        self.config['faults']=[{'type':'kidnap','step':1,'position':[9,3]}]
        sim=Simulator(self.config)
        self.assertTrue(sim.run())
        self.assertTrue(any(e['event']=='localization_mismatch' for e in sim.events))
        self.assertTrue(any(e.get('action')=='scan_match_relocalization' for e in sim.events))

    def test_terminal_state_rejects_further_actions(self):
        sim=Simulator(self.config)
        sim.recover('lidar_blackout')
        before=sim.observe()
        self.assertFalse(sim.navigate([3,2]))
        self.assertFalse(sim.manipulate({'action':'pick','object_id':'box_1'}))
        self.assertFalse(sim.recover('lidar_dropout'))
        self.assertEqual(sim.observe(), before)

    def test_reproducible(self):
        a, b = Simulator(self.config), Simulator(self.config)
        a.run(); b.run()
        self.assertEqual(a.path, b.path)
        self.assertEqual(a.events, b.events)

if __name__ == '__main__':
    unittest.main()
