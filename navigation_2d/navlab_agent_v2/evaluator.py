"""Same fixed safety/cost evaluator; optional mission-level route-order policy."""
from copy import deepcopy
import math
from simulator import Simulator
from adapter import RobotAdapter as BaseAdapter
from .policy_search import simulator_settings, digest
from .localization import OdometryConsensus

class MissionSimulator(Simulator):
    def reset(self):
        super().reset()
        if self.config.get('localization_mode')=='odometry_fused' and self.scan_consensus:
            self.scan_consensus=OdometryConsensus(self.grid,self.scan_directions,
                self.config['scan_error_bound'],self.config.get('scan_confirmation_budget',6))

    def diagnose_bounded_scan(self,reading,sample):
        if isinstance(self.scan_consensus,OdometryConsensus):
            self.scan_consensus.set_motion_observation(sample['encoder'],sample['command_prediction'])
        return super().diagnose_bounded_scan(reading,sample)

    def run(self):
        # This public-map diagnostic is executed and charged for EVERY method.
        # It does not use hidden test outcomes, injected-fault configuration or future poses.
        self.mission_opportunity = 0.
        if self.items:
            previous_cache = deepcopy(self.route_cache)
            scores = []
            destination = tuple(self.config['destination'])
            def length(path):
                return sum(math.dist(a,b) for a,b in zip(path,path[1:])) if path else math.inf
            for oid in self.items:
                pickup = self.hints[oid]
                incoming = length(self.plan(self.estimated,pickup,self.config.get('planner','astar')))
                outgoing = length(self.plan(pickup,destination,self.config.get('planner','astar')))
                if math.isfinite(incoming) and math.isfinite(outgoing):
                    scores.append(dict(object_id=oid, incoming=incoming, outgoing=outgoing,
                                       delta=incoming-outgoing))
            self.route_cache = previous_cache  # Diagnostic must not silently warm the execution cache.
            if scores:
                optimal = min(scores,key=lambda r:(r['delta'],r['object_id']))
                if self.config.get('order')=='input':
                    current = next(r for r in scores if r['object_id']==next(iter(self.items)))
                elif self.config.get('order')=='route_cost':
                    current = min(scores,key=lambda r:r['incoming']+r['outgoing'])
                else:
                    current = min(scores,key=lambda r:sum(abs(a-b) for a,b in zip(self.estimated,self.hints[r['object_id']])))
                self.mission_opportunity = max(0.,current['delta']-optimal['delta'])
                self.log('mission_route_diagnostic',candidates=scores,estimated_savings_m=self.mission_opportunity,
                         scope='Public estimated map and hints; all planner expansions charged.')
                if self.config.get('mission_ordering') and len(self.items)>1:
                    first=optimal['object_id']
                    self.items={key:self.items[key] for key in [first]+[k for k in self.items if k!=first]}
                    self.log('mission_order_selected',first_object=first)
        return super().run()

    def evaluate(self):
        result = super().evaluate()
        result['metrics']['mission_opportunity_m'] = getattr(self,'mission_opportunity',0.)
        result['metrics']['mission_size'] = min(1.,len(self.items)/6)
        w,h = len(self.grid[0]),len(self.grid)
        result['metrics']['station_separation'] = math.dist(self.config['start'],self.config['destination'])/math.hypot(w,h)
        return result

class MissionAdapter(BaseAdapter,MissionSimulator):
    pass

def evaluate_case(case, policy):
    config = deepcopy(case['config'])
    config.update(simulator_settings(policy))
    sim = MissionSimulator(config)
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
