"""Transfer a conservative stopping radius between compatible grid missions."""
import json
from pathlib import Path


def learn(sim,path):
    alerts=[event for event in sim.events if event['event']=='pedestrian_detected']
    if not alerts or not sim.evaluate()['metrics']['success'] or sim.collisions:
        return None
    minimum=min(e['distance'] for e in alerts)
    # If an encounter came inside the current threshold, add a cell of warning.
    radius=min(4,sim.pedestrian_radius+int(minimum<sim.pedestrian_radius))
    memory=dict(version=1,source_task=sim.config['task_id'],kind='pedestrian_clearance',
                cell_size_m=sim.cell_size,robot_radius_m=sim.radius,radius_cells=radius,
                evidence=dict(alert_frames=len(alerts),minimum_predicted_distance_cells=minimum,
                              previous_radius_cells=sim.pedestrian_radius))
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(memory,indent=2),encoding='utf-8')
    return memory


def load(path):
    memory=json.loads(Path(path).read_text(encoding='utf-8'))
    if memory.get('version')!=1 or memory.get('kind')!='pedestrian_clearance':
        raise ValueError('unsupported experience')
    if type(memory.get('radius_cells'))!=int or not 2<=memory['radius_cells']<=4:
        raise ValueError('invalid safety radius')
    return memory

