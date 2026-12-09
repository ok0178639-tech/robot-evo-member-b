"""Export a self-contained replay of actual simulator events."""
import json
from pathlib import Path


def make_replay(sim, path):
    data = dict(task=sim.config['task_id'], title=sim.config.get('display_name'), grid=sim.grid, home=sim.config['start'],
                drop=sim.config['destination'], shortcut=sim.shortcut, rounded=sim.curving, features=sim.config.get('obstacle_models',[]), frames=sim.timeline, result=sim.evaluate())
    payload = json.dumps(data, ensure_ascii=True, separators=(',', ':')).replace('<', '\\u003c')
    template = Path(__file__).with_name('replay_template.html').read_text(encoding='utf-8-sig')
    Path(path).write_text(template.replace('__RECORDING__', payload), encoding='utf-8')

