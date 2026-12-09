"""Explainable runtime forecasting, experience retrieval and skill contracts."""
from dataclasses import dataclass
import hashlib
import json
import math


def map_signature(grid):
    return hashlib.sha256('\n'.join(grid).encode()).hexdigest()[:16]


@dataclass(frozen=True)
class StrategyAdvice:
    safety_radius: int = 2
    fresh_scans: int = 1
    replan_first: bool = False
    history_failure_rate: float = 0.
    sources: tuple = ()


def learn_memory(sim):
    stops=[e for e in sim.events if e['event']=='pedestrian_detected']
    gaps=[e['step'] for e in sim.events if e['event']=='sensor_missing']
    replans=[e['position'] for e in sim.events if e.get('failure')=='path_blocked' and e.get('action')=='replan']
    result=sim.evaluate()
    return {
        'version':1,
        'spatial':{'map':map_signature(sim.grid),'blocked_hint_cells':replans,
                   'recommended_radius':min(4,sim.pedestrian_radius+int(bool(stops)))},
        'temporal':{'missing_scan_steps':gaps,'fresh_scans':2 if gaps else 1},
        'semantic':{'actions':{e['failure']:e['action'] for e in sim.events
                               if e['event']=='recovery' and 'failure' in e}},
        'episodic':{'task':sim.config['task_id'],'kind':'carry' if sim.items else 'navigation',
                    'completed':result['metrics']['success'],'failure_rate':float(not result['metrics']['success'])},
    }


def advise(memory):
    if memory is None:
        return StrategyAdvice()
    if memory.get('version')!=1:
        raise ValueError('unsupported memory format')
    spatial,temporal,semantic,episode=(memory[key] for key in ('spatial','temporal','semantic','episodic'))
    return StrategyAdvice(
        safety_radius=max(2,min(4,int(spatial['recommended_radius']))),
        fresh_scans=max(1,min(2,int(temporal['fresh_scans']))),
        replan_first=semantic['actions'].get('path_blocked')=='replan',
        history_failure_rate=max(0.,min(1.,float(episode['failure_rate']))),
        sources=('spatial','temporal','semantic','episodic'),
    )


def forecast(observations, estimated, expected, obstacle_distance, historical):
    recent=observations[-5:]
    quality=sum(frame.get('lidar') is not None and frame.get('tf') is not None for frame in recent)/max(len(recent),1)
    deviation=min(1.,math.dist(estimated,expected)/2)
    disagreement=any(frame.get('localization_disagreement',False) for frame in recent)
    confidence=max(0.,quality-.5*deviation-.25*disagreement)
    proximity=max(0.,min(1.,(4-obstacle_distance)/4))
    score=.23*(1-confidence)+.22*(1-quality)+.2*deviation+.25*proximity+.1*historical
    return dict(score=round(score,4),confidence=round(confidence,4),sensor_quality=round(quality,4),
                path_deviation=round(deviation,4),obstacle_distance_cells=round(obstacle_distance,4),
                historical_failure_rate=historical)


class SkillRegistry:
    """Small versioned registry with explicit add, invocation and cloning."""
    def __init__(self, entries=()):
        self._entries=dict(entries)

    def clone(self):
        return SkillRegistry(self._entries.items())

    def add(self,name,handler):
        if not isinstance(name,str) or not name or name in self._entries or not callable(handler):
            raise ValueError(f'invalid or duplicate skill {name}')
        self._entries[name]=handler

    def invoke(self,name,robot,*args):
        return self._entries[name](robot,*args)

    def names(self):
        return sorted(self._entries)


def default_skills():
    return SkillRegistry((
        ('navigate',lambda robot,goal: robot.navigate(goal)),
        ('relocalize',lambda robot,point,cause: robot.apply_localization(point,cause)),
        ('emergency_stop',lambda robot,failure: robot.recover(failure)),
        ('replan',lambda robot,goal,algorithm: robot.plan(robot.estimated,goal,algorithm)),
        ('grasp',lambda robot,oid: robot.manipulate({'action':'pick','object_id':oid,'mode':robot.grip_mode})),
        ('place',lambda robot,oid,destination: robot.manipulate({'action':'place','object_id':oid,'destination':destination})),
        ('safe_return',lambda robot,home: robot.navigate(home)),
    ))

