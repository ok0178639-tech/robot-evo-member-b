"""Cost-calibrated diagnosis with incumbent-conditioned experimental effects."""
from copy import deepcopy
import math

from .policy_search import SPACE, assessment_loss, digest, validate_policy
from navlab_agent.controller import FEATURES as LEGACY_FEATURES, diagnose as legacy_diagnose, select_pilot
FEATURES = LEGACY_FEATURES + ('mission_size','station_separation','mission_opportunity','localization_present')

CATEGORIES = {'localization_mode':'recovery_wait','route_mode': 'route_efficiency', 'order': 'route_efficiency',
    'route_cache_size': 'planning_load', 'occupancy_lookahead': 'obstacle_replanning',
    'lidar_resume_frames': 'recovery_wait', 'costmap_clear_votes': 'obstacle_replanning',
    'scan_confirmation_budget': 'recovery_wait', 'grasp_retry_limit': 'task_failure'}
SKILLS = {f'{name}={value}': dict(dimension=name, value=value, diagnosis=CATEGORIES[name],
    prediction=f'Changing only {name} to {value} may reduce measured fixed loss.')
    for name, values in SPACE.items() for value in values}
for route in (1,2):
    SKILLS[f'guarded_route={route}'] = dict(dimension='route_mode',value=route,diagnosis='route_efficiency',
        guard_dimension='localization_mode',guard_value='odometry_fused',
        prediction='Joint route change and observation/odometry fusion under observed localization uncertainty; not individual causal credit.')


def diagnose(assessment):
    result = legacy_diagnose(assessment)
    rows = [r for r in assessment['cases'] if r['expected_failure'] is None]
    total = max(1., assessment_loss(assessment))
    motion = sum(r['metrics']['motion_steps'] + .05 * r['metrics']['path_length_m'] for r in rows)
    waiting = sum(max(0, r['metrics']['simulation_steps'] - r['metrics']['motion_steps']) for r in rows)
    planning = sum(.002 * r['metrics']['expanded_nodes'] for r in rows)
    result['features']['localization_present'] = sum(bool(r['metrics']['relocations']) or 'localization' in (r['failure'] or '') for r in rows)/max(1,len(rows))
    result['features']['mission_opportunity'] = min(1.,sum(r['metrics']['mission_opportunity_m'] for r in rows)/max(1.,sum(r['cost'] for r in rows)))
    result['features'].update({k:sum(r['metrics'][k] for r in rows)/max(1,len(rows)) for k in ('mission_size','station_separation')})
    result['cost_contributions'] = dict(motion=motion, waiting=waiting, planning=planning,
        total=total, motion_fraction=motion/total, waiting_fraction=waiting/total, planning_fraction=planning/total)
    result['scores'] = dict(route_efficiency=motion, recovery_wait=waiting,
        planning_load=planning, obstacle_replanning=0., task_failure=assessment['misses'] * 1e6)
    result['leading'] = max(result['scores'], key=result['scores'].get)
    result['scope'] = 'Fixed metric units; experimentally measured effects remain separate from heuristic priors.'
    return result


def empty_memory():
    return dict(schema_version=2, skill_library_sha256=digest(SKILLS), experiences=[])


def validate_memory(memory):
    if set(memory) != {'schema_version', 'skill_library_sha256', 'experiences'}:
        raise ValueError('Invalid memory structure')
    if memory['schema_version'] != 2 or memory['skill_library_sha256'] != digest(SKILLS):
        raise ValueError('Wrong hypothesis-memory version')
    for e in memory['experiences']:
        if e['skill'] not in SKILLS or e['evidence_split'] != 'development':
            raise ValueError('Unknown hypothesis or non-development memory')
        validate_policy(e['incumbent'])
        validate_policy(e['candidate'])
        changed = [k for k in SPACE if e['incumbent'][k] != e['candidate'][k]]
        spec=SKILLS[e['skill']]
        allowed={spec['dimension']} | ({spec['guard_dimension']} if 'guard_dimension' in spec else set())
        if not changed or not set(changed) <= allowed:
            raise ValueError('Credit must match the declared single or joint intervention')
        if e['candidate'][spec['dimension']] != spec['value']:
            raise ValueError('Skill differs from measured candidate')
        if set(e['features']) != set(FEATURES) or not all(math.isfinite(v) and 0 <= v <= 1 for v in e['features'].values()):
            raise ValueError('Invalid diagnostic features')
        if not math.isfinite(e['gain']) or not -1 <= e['gain'] <= 1:
            raise ValueError('Invalid measured effect')
        if e['outcome'] not in ('confirmed', 'rejected'):
            raise ValueError('Unconfirmed experiments cannot enter memory')


def prior_gain(skill, current, diagnosis):
    spec = SKILLS[skill]
    dimension, value = spec['dimension'], spec['value']
    f, c = diagnosis['features'], diagnosis['cost_contributions']
    motion = c['motion_fraction']
    if dimension == 'localization_mode':
        return (.92 if f['localization_failure'] else .15*f['waiting'] if f['localization_present'] else -.001) if value=='odometry_fused' else -.15*f['waiting']
    if dimension == 'route_mode':
        efficiency = (0., .18, .4)
        base=motion * (efficiency[value] - efficiency[current[dimension]])
        if 'guard_dimension' in spec:
            base += (.98 if f['localization_failure'] else .006) if f['localization_present'] else -.002
        elif f['localization_present']:
            base -= .006
        return base
    if dimension == 'order':
        if value == 'mission_cost':
            return .8 * f['mission_opportunity'] if f['mission_size'] > 1/6 else -.005
        return .025 * motion if value in ('input', 'route_cost') else .005 * motion
    if dimension == 'route_cache_size':
        return c['planning_fraction'] * (.55 if value > current[dimension] else -.3)
    if dimension == 'occupancy_lookahead':
        return .025 * f['replanning'] if value > current[dimension] else .005 * f['replanning']
    if dimension == 'scan_confirmation_budget':
        return (.8 if f['localization_failure'] else 0.) if value > current[dimension] else -.8 * f['localization_failure']
    if dimension == 'grasp_retry_limit':
        return (.95 if f['manipulation_failure'] else 0.) if value > current[dimension] else -.95 * f['manipulation_failure']
    if dimension == 'lidar_resume_frames':
        return -.025 * c['waiting_fraction'] * (value - current[dimension])
    return -.005 * max(0, value - current[dimension])


def retrieve(memory, features, contextual=True, current=None):
    validate_memory(memory)
    result = {}
    for skill, spec in SKILLS.items():
        gains = weight_sum = 0.
        matches = []
        for i, e in enumerate(memory['experiences']):
            if e['skill'] != skill:
                continue
            weight = 1.
            if contextual:
                if current is None:
                    raise ValueError('Contextual retrieval requires current policy')
                # A beneficial 0->2 intervention is not evidence for applying it after state changes.
                dim = spec['dimension']
                if current[dim] != e['incumbent'][dim]:
                    continue
                distance = sum(abs(features[k]-e['features'][k]) for k in FEATURES)
                state_distance = sum((3. if k in ('route_mode','order') else .4)
                    for k in SPACE if k != dim and current[k] != e['incumbent'][k])
                weight = math.exp(-2*distance-state_distance)
            gains += weight * e['gain']
            weight_sum += weight
            matches.append(dict(index=i, weight=round(weight,9), outcome=e['outcome']))
        result[skill] = dict(utility=gains / max(1e-12,weight_sum),
            effective_observations=weight_sum, matches=sorted(matches,key=lambda r:-r['weight'])[:5])
    return result


class Researcher:
    def __init__(self, memory=None, contextual=True):
        self.memory = deepcopy(memory if memory is not None else empty_memory())
        validate_memory(self.memory)
        self.contextual, self.tried, self.hypotheses = contextual, set(), []

    def propose(self, current, assessment, slot):
        diagnosis = diagnose(assessment)
        retrieval = retrieve(self.memory, diagnosis['features'], self.contextual, current)
        ranked = []
        for skill, spec in SKILLS.items():
            signature = digest([current,skill])
            if signature in self.tried or current[spec['dimension']] == spec['value']:
                continue
            learned = retrieval[skill]
            prior = prior_gain(skill,current,diagnosis) if self.contextual else 0.
            n = learned['effective_observations']
            score = (n * learned['utility'] + prior) / (n+1) + .00005 / math.sqrt(n+1)
            ranked.append(dict(skill=skill,score=score,diagnosis_prior=prior,memory_utility=learned['utility']))
        ranked.sort(key=lambda r:(-r['score'],r['skill']))
        explore = len(self.hypotheses) % 7 == 6 or not ranked
        skill = None if explore else ranked[0]['skill']
        candidate = None
        if skill:
            spec = SKILLS[skill]
            candidate = dict(current,**{spec['dimension']:spec['value']})
            if 'guard_dimension' in spec:
                candidate[spec['guard_dimension']]=spec['guard_value']
            validate_policy(candidate)
            self.tried.add(digest([current,skill]))
        h = dict(id=f'h{len(self.hypotheses):03d}',skill=skill,
            prediction=SKILLS[skill]['prediction'] if skill else 'Broad adaptive exploration.',
            incumbent=dict(current), candidate=deepcopy(candidate),
            diagnosis=diagnosis,ranked_skills=ranked,retrieval=retrieval,
            memory_before_sha256=digest(self.memory),status='proposed')
        self.hypotheses.append(h)
        return candidate,h

    def remember(self,hypothesis,before,after,confirmed,evidence):
        hypothesis['status'] = 'confirmed' if confirmed else 'rejected'
        if hypothesis['skill'] is None:
            return
        old,new = assessment_loss(before),assessment_loss(after)
        gain = max(-1.,min(1.,(old-new)/max(1.,abs(old))))
        if after['unsafe_cases'] or any(a['miss']>b['miss'] for a,b in zip(after['cases'],before['cases'])):
            gain = -1.
        elif not confirmed and gain > 0:
            # Full-development or independent validation rejected the transfer.
            gain = -min(.2,gain)
        self.memory['experiences'].append(dict(skill=hypothesis['skill'],
            incumbent=hypothesis['incumbent'],candidate=hypothesis['candidate'],
            features=hypothesis['diagnosis']['features'],gain=gain,
            outcome=hypothesis['status'],evidence_split='development',evidence=evidence))
        validate_memory(self.memory)
