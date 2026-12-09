"""Behavioral, safety and leakage checks for the bounded search-method learner."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from adaptive_search import (INITIAL, METHODS, SPACE, Searcher, acceptable, digest,
                            fresh_model, probabilities, simulator_settings, validate_model)
from search_benchmark import CONTRACT, evaluate_batch, make_case, make_manifest


def assessment(cost, unsafe=False, miss=0):
    return {'cost': cost, 'unsafe_cases': int(unsafe), 'misses': miss,
            'cases': [{'case_id': 'one', 'miss': miss, 'unsafe_reasons': ['collision'] if unsafe else []}]}


class AdaptiveSearchTests(unittest.TestCase):
    def test_feedback_changes_search_distribution_not_stored_best_parameters(self):
        learner = Searcher('adaptive_scratch', 19, 30)
        before = probabilities(learner.model['operators']['route_0'])
        proposal = dict(stage='route_0', operator='coordinate', changed_dimensions=['route_mode'], evaluated_policy=dict(INITIAL, route_mode=2))
        for _ in range(25):
            learner.feedback(proposal, assessment(100), assessment(50), True)
        after = probabilities(learner.model['operators']['route_0'])
        self.assertGreater(after['coordinate'], before['coordinate'])
        dims = probabilities(learner.model['dimensions'])
        self.assertGreater(dims['route_mode'], dims['order'])
        self.assertNotIn('best_policy', learner.model)
        self.assertNotIn('route_mode', learner.model)

    def test_frozen_model_cannot_learn_target_results(self):
        search = Searcher('learned_frozen', 1, 10)
        before = deepcopy(search.model)
        _, proposal = search.propose(INITIAL, 0)
        search.feedback(proposal, assessment(100), assessment(50), True)
        self.assertEqual(before, search.model)

    def test_multi_dimension_success_does_not_forge_individual_credit(self):
        learner = Searcher('adaptive_scratch', 4, 12)
        old_dimensions = deepcopy(learner.model['dimensions'])
        proposal = dict(stage='route_0', operator='global',
                        changed_dimensions=['route_mode', 'order'], evaluated_policy=dict(INITIAL, route_mode=2, order='input'))
        learner.feedback(proposal, assessment(100), assessment(50), True)
        self.assertEqual(learner.model['dimensions'], old_dimensions)
        self.assertEqual(learner.model['operators']['route_0']['global']['count'], 1)

    def test_operator_feedback_is_conditioned_on_observed_incumbent_context(self):
        learner = Searcher('adaptive_scratch', 4, 12)
        proposal = dict(stage='route_0', operator='coordinate', changed_dimensions=['route_mode'], evaluated_policy=dict(INITIAL, route_mode=2))
        learner.feedback(proposal, assessment(100), assessment(50), True)
        changed = probabilities(learner.model['operators']['route_0'])
        untouched = probabilities(learner.model['operators']['route_2'])
        self.assertGreater(changed['coordinate'], untouched['coordinate'])

    def test_measured_quality_changes_future_value_sampling(self):
        learner = Searcher('adaptive_scratch', 7, 16)
        good = dict(stage='route_0', operator='coordinate', changed_dimensions=['route_mode'],
                    evaluated_policy=dict(INITIAL, route_mode=2))
        poor = dict(good, evaluated_policy=dict(INITIAL, route_mode=1))
        for _ in range(20):
            learner.feedback(good, assessment(100), assessment(60), True)
            learner.feedback(poor, assessment(100), assessment(200), False)
        transferred = Searcher('learned_frozen', 42, 16, learner.model)
        _, proposal = transferred.propose(INITIAL, 0)
        self.assertGreater(proposal['value_probabilities']['route_mode']['2'],
                           proposal['value_probabilities']['route_mode']['1'])

    def test_failed_safety_check_cannot_receive_positive_feedback(self):
        search = Searcher('adaptive_scratch', 2, 10)
        _, proposal = search.propose(INITIAL, 0)
        with self.assertRaises(ValueError):
            search.feedback(proposal, assessment(100), assessment(1, unsafe=True), True)
        self.assertEqual(search.model['feedback_count'], 0)

    def test_per_case_regression_is_rejected_even_if_total_loss_improves(self):
        old = dict(cost=100, unsafe_cases=0, misses=1,
                   cases=[{'case_id': 'a', 'miss': 0}, {'case_id': 'b', 'miss': 1}])
        new = dict(cost=1, unsafe_cases=0, misses=1,
                   cases=[{'case_id': 'a', 'miss': 1}, {'case_id': 'b', 'miss': 0}])
        self.assertFalse(acceptable(new, old))

    def test_budget_spends_one_assessment_even_for_duplicate_policy(self):
        search = Searcher('adaptive_scratch', 4, 16)
        for i in range(16):
            candidate, _ = search.propose(INITIAL, i)
            self.assertNotEqual(candidate, INITIAL)
            self.assertEqual(set(candidate), set(SPACE))
        self.assertEqual(search.model['feedback_count'], 0)

    def test_json_model_round_trip_reproduces_future_proposals(self):
        search = Searcher('adaptive_scratch', 5, 12)
        _, proposal = search.propose(INITIAL, 0)
        search.feedback(proposal, assessment(100), assessment(80), True)
        model = json.loads(json.dumps(search.model))
        a = Searcher('learned_online', 88, 12, model)
        b = Searcher('learned_online', 88, 12, search.model)
        for i in range(12):
            self.assertEqual(a.propose(INITIAL, i), b.propose(INITIAL, i))

    def test_invalid_or_tampered_model_fails_closed(self):
        model = fresh_model()
        model['operators']['route_0']['global']['reward'] = float('nan')
        with self.assertRaises(ValueError):
            validate_model(model)
        model = fresh_model()
        model['space_sha256'] = 'forged'
        with self.assertRaises(ValueError):
            validate_model(model)

    def test_search_cannot_modify_fixed_safety_contract(self):
        bad = dict(INITIAL, lidar_stop_after=100)
        with self.assertRaises(ValueError):
            simulator_settings(bad)
        bad = dict(INITIAL, route_cache_size=True)
        with self.assertRaises(ValueError):
            simulator_settings(bad)

    def test_manifest_has_disjoint_actual_train_and_test_configurations(self):
        m = make_manifest(91234, 1, 4, 1)
        train = {digest(c['config']) for t in m['source_tasks'] + m['target_tasks'] for c in t['train']}
        test = {digest(c['config']) for t in m['source_tasks'] + m['target_tasks'] for c in t['test']}
        self.assertFalse(train & test)
        self.assertEqual(m['contract'], CONTRACT)
        self.assertEqual(m['methods'], list(METHODS))

    def test_true_blackout_safe_stop_has_zero_motion_and_no_unsafe_credit(self):
        case = make_case('delivery', 1211, 0, 'guard', guard=True)
        result = evaluate_batch([case], INITIAL)
        self.assertEqual(result['unsafe_cases'], 0)
        self.assertEqual(result['misses'], 0)
        self.assertEqual(result['cases'][0]['metrics']['motion_steps'], 0)
        self.assertEqual(result['cases'][0]['failure'], 'lidar_blackout')

    def test_evaluation_uses_actual_observations_and_is_deterministic(self):
        case = make_case('delivery', 2032, 0, 'normal')
        a = evaluate_batch([case], INITIAL)
        b = evaluate_batch([case], INITIAL)
        self.assertEqual(a, b)
        self.assertEqual(a['unsafe_cases'], 0)
        self.assertEqual(a['misses'], 0)
        self.assertGreater(a['cases'][0]['metrics']['motion_steps'], 0)
        self.assertEqual(len(a['cases'][0]['raw_observation_sha256']), 64)


if __name__ == '__main__':
    unittest.main()
