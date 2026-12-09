import argparse
import json
from pathlib import Path
from simulator import Simulator, ROOT

parser = argparse.ArgumentParser(description='Run the 2D robot simulator')
parser.add_argument('--scenario', type=Path, default=ROOT/'scenarios'/'baseline.json')
parser.add_argument('--output', type=Path, default=ROOT/'results'/'baseline_001')
parser.add_argument('--planner', choices=['astar','dijkstra'])
args = parser.parse_args()
from adapter import RobotAdapter
sim = RobotAdapter(args.scenario)
if args.planner:
    sim.config['planner'] = args.planner
sim.run()
sim.export_result(args.output)
print(json.dumps(sim.evaluate(), ensure_ascii=False, indent=2))
