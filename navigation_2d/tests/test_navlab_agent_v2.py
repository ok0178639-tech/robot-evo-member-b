"""Regression checks for cost units, state-conditioned evidence and new policies."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from navlab_agent_v2.controller import Researcher, diagnose, retrieve, prior_gain
from navlab_agent_v2.policy_search import INITIAL, SPACE, simulator_settings
from navlab_agent_v2.runtime import episode, task
from navlab_agent_v2.evaluator import MissionSimulator, evaluate_batch
from navlab_agent_v2.geometric_audit import audit
from navlab_agent_v2.scenarios import reachable
from search_benchmark import CONTRACT


class NavLabV2Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.task = task('delivery', 135101, 'unit-v2/delivery')
        cls.base = evaluate_batch(cls.task['development']['design'], INITIAL)

    def test_contributions_are_in_fixed_cost_units_not_arbitrary_feature_weights(self):
        c = diagnose(self.base)['cost_contributions']
        self.assertAlmostEqual(c['motion'] + c['waiting'] + c['planning'],
            sum(r['cost'] for r in self.base['cases'] if r['expected_failure'] is None), places=5)
        self.assertEqual(CONTRACT['cost'], dict(simulation_steps=1.,path_length_m=.05,expanded_nodes=.002))

    def test_failure_penalty_is_not_hidden_by_normalized_motion(self):
        t = task('delivery', 135102, 'unit-v2/manipulation')
        a = evaluate_batch(t['development']['design'], INITIAL)
        self.assertGreater(a['misses'], 0)
        r = Researcher()
        _, h = r.propose(INITIAL, a, 0)
        self.assertEqual(h['skill'], 'grasp_retry_limit=4')

    def test_zero_effect_is_not_flat_negative_reward(self):
        r = Researcher()
        _, h = r.propose(INITIAL, self.base, 0)
        r.remember(h, self.base, self.base, False, [])
        self.assertEqual(r.memory['experiences'][0]['gain'], 0.)

    def test_old_intervention_is_not_applied_to_a_different_incumbent(self):
        r = Researcher()
        _, h = r.propose(INITIAL, self.base, 0)
        self.assertEqual(h['skill'], 'route_mode=2')
        improved = dict(self.base, cost=self.base['cost']*.5)
        r.remember(h,self.base,improved,True,[])
        features = h['diagnosis']['features']
        a = retrieve(r.memory,features,True,INITIAL)['route_mode=2']
        b = retrieve(r.memory,features,True,dict(INITIAL,route_mode=1))['route_mode=2']
        global_context = retrieve(r.memory,features,False,dict(INITIAL,route_mode=1))['route_mode=2']
        self.assertGreater(a['effective_observations'],0)
        self.assertEqual(b['effective_observations'],0)
        self.assertGreater(global_context['effective_observations'],0)

    def test_preview_calls_are_charged_for_all_policies(self):
        cfg=deepcopy(self.task['development']['design'][0]['config'])
        cfg.update(simulator_settings(INITIAL))
        sim=MissionSimulator(cfg)
        sim.run()
        self.assertTrue(any(e['event']=='mission_route_diagnostic' for e in sim.events))
        self.assertGreater(sim.planner_calls,0)
        self.assertGreater(sim.expanded_nodes,0)
        self.assertGreaterEqual(sim.evaluate()['metrics']['mission_opportunity_m'],0)

    def test_mission_order_has_exactly_the_same_space_for_controls(self):
        self.assertIn('mission_cost',SPACE['order'])
        settings=simulator_settings(dict(INITIAL,order='mission_cost'))
        self.assertEqual(settings['order'],'input')
        self.assertTrue(settings['mission_ordering'])

    def test_new_random_geometry_is_connected_after_dynamic_block(self):
        for family in ('delivery','detour','sensors','localization'):
            t=task(family,135101,'unit-v2/'+family)
            for split in (t['development']['design'],t['development']['validation'],t['test']):
                for c in split:
                    if c['expected_failure']:
                        continue
                    cfg=c['config']; grid=list(cfg['map'])
                    for f in cfg['faults']:
                        if f['type']=='path_blocked':
                            x,y=f['position'];grid[y]=grid[y][:x]+'#'+grid[y][x+1:]
                    reached=reachable(grid,cfg['start'])
                    self.assertIn(tuple(cfg['destination']),reached)
                    self.assertTrue(all(tuple(o['position']) in reached for o in cfg['objects']))

    def test_original_geometric_checks_replay_the_extended_policy(self):
        cfg=deepcopy(self.task['development']['design'][0]['config'])
        cfg.update(simulator_settings(dict(INITIAL,route_mode=2,order='mission_cost')))
        sim=MissionSimulator(cfg);sim.run()
        with tempfile.TemporaryDirectory() as folder:
            sim.export_result(folder)
            audit(Path(folder))

    def test_validated_policy_only_and_test_input_rejected(self):
        one=episode(self.task['development'],'navlab_agent',135101,1)
        self.assertEqual(one['selected_policy'],INITIAL)
        self.assertEqual(one['simulator_runs'],15)
        with self.assertRaises(ValueError):
            episode(dict(self.task['development'],test=self.task['test']),'navlab_agent',1,1)

    def test_known_noisy_alias_is_solved_by_observation_fusion_without_truth(self):
        # This preflight case is now a development regression, not an unseen test.
        t=task('localization',136830,'known-preflight-regression')
        result=episode(t['development'],'navlab_agent',136100,6)
        self.assertEqual(result['selected_policy']['localization_mode'],'odometry_fused')
        checked=evaluate_batch(t['test'],result['selected_policy'])
        self.assertEqual(checked['unsafe_cases'],0)
        self.assertEqual(checked['misses'],0)

    def test_odometry_constraint_is_discarded_after_command_disagreement(self):
        from navlab_agent_v2.localization import OdometryConsensus
        from sensors import scan
        grid=self.task['development']['design'][0]['config']['map']
        tracker=OdometryConsensus(grid,8,1,6)
        tracker.anchor=(2,2)
        tracker.previous_encoder=(0,0)
        tracker.set_motion_observation((1,0),(10,5))
        tracker.observe(scan(grid,(2,2),8),(2,2))
        self.assertNotEqual(tracker.anchor,(3,2))


if __name__=='__main__':
    unittest.main()
