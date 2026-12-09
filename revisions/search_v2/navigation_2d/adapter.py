"""Public file-based integration contract for the 2D simulator."""
import copy
import json
from pathlib import Path
from simulator import Simulator


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8-sig'))


class RobotAdapter(Simulator):
    """Resolve referenced models relative to the manifest, then run locally."""
    def __init__(self, manifest):
        path = Path(manifest).resolve()
        config = read_json(path)
        if not isinstance(config,dict):
            raise ValueError('scenario manifest must be a JSON object')
        for key, field in [('map_file','map'), ('robot_file','robot')]:
            if key in config:
                config[field] = read_json(path.parent/config.pop(key))
        source = config.pop('data_source', {'mode':'simulation'})
        if not isinstance(source,dict) or source.get('mode') not in ('simulation','recorded'):
            raise ValueError('data_source.mode must be simulation or recorded')
        self.input_frames = None
        if source['mode'] == 'recorded':
            frames = read_json(path.parent/source['file'])
            if not isinstance(frames,list):
                raise ValueError('recorded sensor file must contain an array')
            directions = config.get('scan_directions',4)
            self.input_frames = {}
            for row in frames:
                if not isinstance(row,dict) or not {'step','lidar','tf'} <= row.keys():
                    raise ValueError('sensor packet requires step, lidar and tf')
                tick = row['step']
                if type(tick)!=int or tick < 1 or tick in self.input_frames:
                    raise ValueError('sensor ticks must be distinct positive integers')
                scan = row['lidar']
                if scan is not None and (not isinstance(scan,list) or len(scan)!=directions
                                         or any(type(v)!=int or v<0 for v in scan)):
                    raise ValueError(f'expected {directions} nonnegative integer ranges or null')
                tf = row['tf']
                if tf is not None:
                    if not isinstance(tf,dict) or type(tf.get('timestamp'))!=int:
                        raise ValueError('TF requires an integer timestamp')
                    translation = tf.get('translation')
                    if not isinstance(translation,list) or len(translation)!=2 or any(type(v)!=int for v in translation):
                        raise ValueError('TF requires an integer translation pair')
                self.input_frames[tick] = (scan,tf)
        config['sensor_mode'] = source['mode']
        super().__init__(config)

    def sensor_packet(self):
        if self.input_frames is None:
            return super().sensor_packet()
        # Missing ticks, including EOF, invalidate both sensor streams.
        return copy.deepcopy(self.input_frames.get(self.steps,(None,None)))


    def evaluate(self):
        result = super().evaluate()
        if self.input_frames is not None:
            result['evidence'].append('sensor_input.json')
        return result

    def export_result(self,directory):
        out=super().export_result(directory)
        if self.input_frames is not None:
            export=read_json(out/'map.json')
            export['data_source']={'mode':'recorded','file':'sensor_input.json'}
            frames=[dict(step=t,lidar=packet[0],tf=packet[1])
                    for t,packet in sorted(self.input_frames.items())]
            (out/'sensor_input.json').write_text(json.dumps(frames,indent=2),encoding='utf-8')
            (out/'map.json').write_text(json.dumps(export,indent=2),encoding='utf-8')
        return out
