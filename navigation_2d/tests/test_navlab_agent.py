"""Agent behavior, memory isolation and non-bypassable experiment stages."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adaptive_search import INITIAL, digest
from search_benchmark import evaluate_batch
from navlab_agent.controller import (Researcher, SKILLS, diagnose, empty_memory,
                                     retrieve, select_pilot, validate_memory)
from navlab_agent.runtime import aggregate, episode, nonregressing, task
from navlab_agent.benchmark import persisted_digest


class NavLabTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.task = task('delivery', 108101, 'unit/development')
        cls.design = evaluate_batch(cls.task['development']['design'], INITIAL)
        cls.validation = evaluate_batch(cls.task['development']['validation'], INITIAL)

    def test_expected_blackout_is_not_diagnosed_as_task_failure(self):
        result = diagnose(self.design)
        self.assertEqual(result['features']['failure'], 0)
        self.assertEqual(len(result['evidence']), 6)
        self.assertFalse(any('blackout' in r['case_id'] for r in result['evidence']))

    def test_diagnosis_uses_measurements_not_task_or_fault_names(self):
        renamed = deepcopy(self.design)
        for row in renamed['cases']:
            row['case_id'] = 'misleading/localization/' + row['case_id']
        self.assertEqual(diagnose(self.design)['features'], diagnose(renamed)['features'])
        changed = deepcopy(self.design)
        for row in changed['cases']:
            if row['expected_failure'] is None:
                row['metrics']['motion_steps'] = 0
                row['metrics']['recovery_count'] = 10
        self.assertEqual(diagnose(changed)['leading'], 'recovery_wait')

    def test_pilot_selects_three_cases_guard_and_complementary_coverage(self):
        selected = select_pilot(self.design, 'shortcut_routes', 0)
        self.assertEqual(len(selected['pilot']), 4)
        self.assertEqual(len(selected['coverage']), 4)
        self.assertEqual(len(set(selected['pilot']) | set(selected['coverage'])), 7)
        self.assertEqual(len(set(selected['pilot']) & set(selected['coverage'])), 1)
        self.assertIn('blackout', (set(selected['pilot']) & set(selected['coverage'])).pop())

    def test_fixed_baseline_pilot_rotation_is_not_agent_diagnosis(self):
        a = select_pilot(self.design, None, 0, contextual=False)
        b = select_pilot(self.design, None, 1, contextual=False)
        self.assertNotEqual(a['pilot'][:3], b['pilot'][:3])

    def test_memory_changes_next_hypothesis_and_exposes_evidence(self):
        researcher = Researcher()
        _, h = researcher.propose(INITIAL, self.design, 0)
        old = deepcopy(self.design)
        improved = deepcopy(self.design)
        improved['cost'] *= .5
        # Strong, matched development evidence for a different skill.
        h['skill'] = 'cache_routes'
        for _ in range(12):
            researcher.remember(h, old, improved, True, [{'slot': 0, 'assessment_sha256': digest(improved)}])
        another = Researcher(researcher.memory)
        _, selected = another.propose(INITIAL, self.design, 0)
        self.assertEqual(selected['skill'], 'cache_routes')
        self.assertTrue(selected['retrieval']['cache_routes']['matches'])

    def test_rejected_experiment_is_negative_memory_not_success(self):
        r = Researcher()
        _, h = r.propose(INITIAL, self.design, 0)
        r.remember(h, self.design, self.design, False, [])
        entry = r.memory['experiences'][0]
        self.assertEqual(entry['outcome'], 'rejected')
        self.assertLess(entry['gain'], 0)

    def test_contextual_retrieval_discounts_unrelated_experience(self):
        r = Researcher()
        _, h = r.propose(INITIAL, self.design, 0)
        r.remember(h, self.design, dict(self.design, cost=self.design['cost'] * .5), True, [])
        exact = h['diagnosis']['features']
        opposite = {k: 1 - v for k, v in exact.items()}
        self.assertGreater(retrieve(r.memory, exact)[h['skill']]['effective_observations'],
                           retrieve(r.memory, opposite)[h['skill']]['effective_observations'])

    def test_memory_cannot_contain_test_feedback(self):
        r = Researcher()
        _, h = r.propose(INITIAL, self.design, 0)
        r.remember(h, self.design, self.design, False, [])
        r.memory['experiences'][0]['evidence_split'] = 'test'
        with self.assertRaises(ValueError):
            validate_memory(r.memory)

    def test_library_cannot_mutate_safety_or_simulator_settings(self):
        r = Researcher()
        for slot in range(12):
            candidate, _ = r.propose(INITIAL, self.design, slot)
            if candidate:
                self.assertEqual(set(candidate), set(INITIAL))
                self.assertEqual(len([k for k in candidate if candidate[k] != INITIAL[k]]), 1)
        self.assertFalse(any(s['dimension'] in ('collision_limit', 'max_navigation_steps') for s in SKILLS.values()))

    def test_no_test_pool_can_be_passed_to_research_episode(self):
        wrong = dict(self.task['development'], test=self.task['test'])
        with self.assertRaises(ValueError):
            episode(wrong, 'navlab_agent', 1, 1)

    def test_budget_exhausted_pilot_cannot_be_promoted(self):
        result = episode(self.task['development'], 'navlab_agent', 23, 1)
        self.assertEqual(result['selected_policy'], INITIAL)
        self.assertTrue(result['pending_discarded'])
        self.assertEqual(result['hypotheses'][0]['status'], 'inconclusive_budget_exhausted')
        self.assertEqual(result['final_memory']['experiences'], [])

    def test_real_episode_confirms_before_replacing_policy(self):
        result = episode(self.task['development'], 'navlab_agent', 23, 9)
        self.assertNotEqual(result['selected_policy'], INITIAL)
        self.assertEqual(result['simulator_runs'], 47)
        self.assertEqual(result['final_design']['unsafe_cases'], 0)
        previous = dict(INITIAL)
        for row in result['records']:
            if row['policy_after'] != previous:
                self.assertEqual(row['action'], 'validate')
                self.assertTrue(row['passed'])
            previous = row['policy_after']

    def test_validation_regression_cannot_be_overridden(self):
        worse = deepcopy(self.validation)
        worse['cases'][0]['miss'] = 1
        worse['misses'] = 1
        worse['cost'] = 0
        self.assertFalse(nonregressing(worse, self.validation))
        unsafe = deepcopy(self.validation)
        unsafe['unsafe_cases'] = 1
        self.assertFalse(nonregressing(unsafe, self.validation))

    def test_actual_failed_validation_keeps_original_policy(self):
        from navlab_agent import runtime
        original = runtime.evaluate_batch
        calls = 0
        def inject_validation_failure(cases, policy):
            nonlocal calls
            calls += 1
            result = original(cases, policy)
            if calls == 5:  # initial design/validation, pilot, coverage, validation
                result['cases'][0]['miss'] = 1
                result['misses'] = 1
            return result
        with patch.object(runtime, 'evaluate_batch', inject_validation_failure):
            result = episode(self.task['development'], 'navlab_agent', 23, 3)
        self.assertEqual(result['records'][-1]['action'], 'validate')
        self.assertFalse(result['records'][-1]['passed'])
        self.assertEqual(result['selected_policy'], INITIAL)
        self.assertEqual(result['final_memory']['experiences'][0]['outcome'], 'rejected')

    def test_resume_copies_input_memory_and_does_not_copy_a_best_policy(self):
        memory = empty_memory()
        before = deepcopy(memory)
        result = episode(self.task['development'], 'navlab_agent', 23, 3, memory)
        self.assertEqual(memory, before)
        resumed = episode(self.task['development'], 'navlab_agent', 24, 3, result['final_memory'])
        self.assertEqual(resumed['initial']['policy'], INITIAL)
        self.assertEqual(resumed['initial']['memory'], result['final_memory'])

    def test_same_seed_replays_decisions_and_simulator_digests(self):
        a = episode(self.task['development'], 'navlab_agent', 27, 5)
        b = episode(self.task['development'], 'navlab_agent', 27, 5)
        self.assertEqual(a, b)

    def test_saved_episode_checksum_survives_double_digit_checkpoints(self):
        import json
        episode_data = {'checkpoints': {i: dict(INITIAL) for i in range(25)}}
        saved = json.loads(json.dumps(episode_data))
        self.assertNotEqual(digest(episode_data), digest(saved))
        self.assertEqual(persisted_digest(episode_data), persisted_digest(saved))


if __name__ == '__main__':
    unittest.main()
