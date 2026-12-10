"""Observation-only diagnosis, hypothesis selection and experience retrieval."""
from copy import deepcopy
import math

from adaptive_search import INITIAL, SPACE, digest, validate_policy

FEATURES = ('motion', 'waiting', 'recovery', 'replanning', 'planning', 'failure',
            'localization_failure', 'manipulation_failure', 'navigation_failure')
SKILLS = {
    'shortcut_routes': dict(dimension='route_mode', value=2, diagnosis='route_efficiency',
        prediction='Eight-neighbour shortcut routes may reduce motion cost.'),
    'diagonal_routes': dict(dimension='route_mode', value=1, diagnosis='route_efficiency',
        prediction='Eight-neighbour routes may reduce detours without shortcutting.'),
    'route_visit_order': dict(dimension='order', value='route_cost', diagnosis='route_efficiency',
        prediction='Route-cost ordering may reduce the complete collection route.'),
    'cache_routes': dict(dimension='route_cache_size', value=32, diagnosis='planning_load',
        prediction='A larger route cache may reduce repeated node expansion.'),
    'look_ahead': dict(dimension='occupancy_lookahead', value=3, diagnosis='obstacle_replanning',
        prediction='Looking ahead may reduce repeated obstacle replanning.'),
    'lidar_confirmation': dict(dimension='lidar_resume_frames', value=2, diagnosis='recovery_wait',
        prediction='Two-frame resumption may improve recovery reliability; waiting can increase.'),
    'costmap_confirmation': dict(dimension='costmap_clear_votes', value=2, diagnosis='obstacle_replanning',
        prediction='A second clearing vote may improve reliability; cost can increase.'),
    'scan_confirmation': dict(dimension='scan_confirmation_budget', value=10, diagnosis='recovery_wait',
        prediction='A longer scan confirmation budget may recover ambiguous localization.'),
    'grasp_retry': dict(dimension='grasp_retry_limit', value=4, diagnosis='task_failure',
        prediction='An extra grasp retry may recover intermittent grasp failures.'),
}


def diagnose(assessment):
    """No task names, fault configurations or held-out observations are inspected."""
    rows = [r for r in assessment['cases'] if r['expected_failure'] is None]
    totals = {key: 0.0 for key in FEATURES}
    for row in rows:
        m = row['metrics']
        steps = max(1, m['simulation_steps'])
        totals['motion'] += min(1, m['motion_steps'] / steps)
        totals['waiting'] += max(0, 1 - m['motion_steps'] / steps)
        totals['recovery'] += m['recovery_count'] / (1 + m['recovery_count'])
        totals['replanning'] += m['replan_count'] / (1 + m['replan_count'])
        totals['planning'] += min(1, m['expanded_nodes'] / max(1, 40 * m['planner_calls']))
        totals['failure'] += row['miss']
        failure = row['failure'] or ''
        localization = row['miss'] and 'localization' in failure
        manipulation = row['miss'] and 'manipulation' in failure
        totals['localization_failure'] += int(localization)
        totals['manipulation_failure'] += int(manipulation)
        totals['navigation_failure'] += int(row['miss'] and not localization and not manipulation)
    features = {k: round(v / max(1, len(rows)), 9) for k, v in totals.items()}
    scores = {
        'route_efficiency': .15 + .8 * features['motion'] + features['navigation_failure'],
        'planning_load': .1 + .65 * features['planning'],
        'recovery_wait': .1 + 1.1 * features['recovery'] + .7 * features['waiting'] + 2 * features['localization_failure'],
        'obstacle_replanning': .1 + .8 * features['replanning'],
        'task_failure': .05 + 1.5 * features['manipulation_failure'],
    }
    return dict(features=features, scores=scores,
                leading=max(scores, key=scores.get),
                evidence=[dict(case_id=r['case_id'], observation_sha256=r['raw_observation_sha256'])
                          for r in rows],
                scope='Heuristic diagnosis, not causal attribution; expected stops excluded.')


def empty_memory():
    return dict(schema_version=1, skill_library_sha256=digest(SKILLS), experiences=[])


def validate_memory(memory):
    if set(memory) != {'schema_version', 'skill_library_sha256', 'experiences'}:
        raise ValueError('Invalid memory structure')
    if memory['schema_version'] != 1 or memory['skill_library_sha256'] != digest(SKILLS):
        raise ValueError('Memory belongs to a different hypothesis library')
    for entry in memory['experiences']:
        if entry['skill'] not in SKILLS or entry['outcome'] not in ('rejected', 'confirmed'):
            raise ValueError('Unknown memory skill or outcome')
        if set(entry['features']) != set(FEATURES):
            raise ValueError('Invalid memory context')
        if not all(isinstance(v, (int, float)) and math.isfinite(v) and 0 <= v <= 1
                   for v in entry['features'].values()):
            raise ValueError('Invalid memory feature')
        if not math.isfinite(entry['gain']) or not -1 <= entry['gain'] <= 1:
            raise ValueError('Invalid memory gain')
        if entry['evidence_split'] != 'development':
            raise ValueError('Only development observations may enter memory')


def retrieve(memory, features, contextual=True):
    validate_memory(memory)
    result = {}
    for skill in SKILLS:
        weighted_gain = weight_sum = 0.0
        matching = []
        for i, entry in enumerate(memory['experiences']):
            if entry['skill'] != skill:
                continue
            distance = sum(abs(features[k] - entry['features'][k]) for k in FEATURES)
            weight = math.exp(-3 * distance) if contextual else 1.0
            weighted_gain += weight * entry['gain']
            weight_sum += weight
            matching.append(dict(index=i, weight=round(weight, 9), outcome=entry['outcome']))
        result[skill] = dict(utility=weighted_gain / (1 + weight_sum),
                             effective_observations=weight_sum,
                             matches=sorted(matching, key=lambda r: -r['weight'])[:5])
    return result


class Researcher:
    def __init__(self, memory=None, contextual=True):
        self.memory = deepcopy(memory if memory is not None else empty_memory())
        validate_memory(self.memory)
        self.contextual = contextual
        self.tried = set()
        self.hypotheses = []

    def propose(self, current, assessment, slot):
        diagnosis = diagnose(assessment)
        retrieval = retrieve(self.memory, diagnosis['features'], self.contextual)
        ranked = []
        for skill, spec in SKILLS.items():
            signature = digest([current, skill])
            if signature in self.tried or current[spec['dimension']] == spec['value']:
                continue
            prior = diagnosis['scores'][spec['diagnosis']] if self.contextual else .5
            learned = retrieval[skill]
            score = prior + 2.5 * learned['utility'] + .08 / (1 + learned['effective_observations'])
            ranked.append(dict(skill=skill, score=score, diagnosis_prior=prior,
                               memory_utility=learned['utility']))
        ranked.sort(key=lambda row: (-row['score'], row['skill']))
        # Fixed exploration opportunities prevent the hypothesis library monopolizing search.
        explore = slot % 5 == 4 or not ranked
        skill = None if explore else ranked[0]['skill']
        policy = None
        if skill:
            spec = SKILLS[skill]
            policy = dict(current, **{spec['dimension']: spec['value']})
            validate_policy(policy)
            self.tried.add(digest([current, skill]))
        hypothesis = dict(id=f'h{len(self.hypotheses):03d}', skill=skill,
            prediction=SKILLS[skill]['prediction'] if skill else 'Broad exploration may find an unmodelled improvement.',
            diagnosis=diagnosis, ranked_skills=ranked, retrieval=retrieval,
            memory_before_sha256=digest(self.memory), status='proposed')
        self.hypotheses.append(hypothesis)
        return policy, hypothesis

    def remember(self, hypothesis, before, after, confirmed, evidence):
        hypothesis['status'] = 'confirmed' if confirmed else 'rejected'
        if hypothesis['skill'] is None:
            return
        # Failed and non-generalizing experiments stay in memory as negative evidence.
        from adaptive_search import assessment_loss
        old, new = assessment_loss(before), assessment_loss(after)
        gain = min(1.0, max(0.0, (old - new) / max(1, abs(old)))) if confirmed else -.2
        self.memory['experiences'].append(dict(skill=hypothesis['skill'],
            features=hypothesis['diagnosis']['features'], gain=gain,
            outcome=hypothesis['status'], evidence_split='development', evidence=evidence))
        validate_memory(self.memory)


def select_pilot(assessment, skill, index, contextual=True):
    """Choose three diagnostic cases plus the mandatory blackout guard.

    The complementary cases must still be run before a policy can be accepted.
    """
    normal = [r for r in assessment['cases'] if r['expected_failure'] is None]
    guards = [r for r in assessment['cases'] if r['expected_failure'] is not None]
    if len(normal) != 6 or len(guards) != 1:
        raise ValueError('Expected six development cases and one mandatory guard')
    scores = {}
    for j, row in enumerate(normal):
        m = row['metrics']
        if not contextual:
            score = float((j - index * 3) % 6 < 3)
        else:
            category = SKILLS[skill]['diagnosis'] if skill else 'task_failure'
            score = {'route_efficiency': m['motion_steps'],
                     'planning_load': m['expanded_nodes'],
                     'recovery_wait': m['simulation_steps'] - m['motion_steps'] + 10 * m['recovery_count'],
                     'obstacle_replanning': 10 * m['replan_count'] + m['expanded_nodes'] / 100,
                     'task_failure': row['miss'] * 1000 + row['cost']}[category]
        scores[row['case_id']] = score
    ranked = sorted(normal, key=lambda r: (-scores[r['case_id']], r['case_id']))
    chosen = [r['case_id'] for r in ranked[:3]] + [guards[0]['case_id']]
    remaining = [r['case_id'] for r in normal if r['case_id'] not in chosen] + [guards[0]['case_id']]
    return dict(pilot=chosen, coverage=remaining, scores=scores,
                reason='Diagnostic pilot; complementary development coverage and validation remain mandatory.')
