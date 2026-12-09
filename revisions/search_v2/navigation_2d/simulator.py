"""Small, deterministic grid-world mobile manipulation simulator."""
import csv
import copy
import heapq
import hashlib
import json
import math
import random
from pathlib import Path
from sensors import scan
from perception_index import scan_index, ObstacleCameraIndex
from visualize import render
from replay import make_replay
import curves
from innovation import advise, default_skills, forecast
from route_index import CertifiedRoutes, collect as load_goal_fields, estimate as indexed_distance
from route_index import make_graph as make_route_graph
from particles import ParticleBank
from pixel_vision import TARGETS, VALIDATED, camera, recognize as recognize_pixels
from temporal_localization import ScanConsensus
from vision_refinement import recognize_with_refinement
from catalog import CATALOG
from model import WallIndex, clearance, point_segment_distance, read_markers, swept_cells

ROOT = Path(__file__).resolve().parent
CARDINAL = ((1, 0), (-1, 0), (0, 1), (0, -1))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))
SQRT2 = math.sqrt(2)


def crossing_cells(start, end):
    """Cells that must be free, including both sides of a diagonal corner."""
    if start[0] != end[0] and start[1] != end[1]:
        return (end, (start[0], end[1]), (end[0], start[1]))
    return (end,)


class Simulator:
    def __init__(self, config):
        self.config = copy.deepcopy(config)
        self.skills = default_skills()
        self.reset()

    def reset(self):
        c = self.config
        self.grid = list(c['map'])
        if any(not isinstance(row,str) or set(row)-set('#.') for row in self.grid):
            raise ValueError('map permits only # and . cells')
        if not self.grid or not self.grid[0]:
            raise ValueError('map cannot be empty')
        if c.get('order','nearest') not in ('nearest','input','route_cost'):
            raise ValueError('unknown visit order')
        if not math.isfinite(c.get('step_seconds',1)) or c.get('step_seconds',1)<=0:
            raise ValueError('step_seconds must be finite and positive')
        if not self.grid or any(len(r) != len(self.grid[0]) for r in self.grid):
            raise ValueError('map must be rectangular')
        self.connectivity = c.get('connectivity', 4)
        if self.connectivity not in (4, 8):
            raise ValueError('connectivity must be 4 or 8')
        self.shortcut = c.get('shortcut_paths',False)
        if not isinstance(self.shortcut,bool) or (self.shortcut and self.connectivity != 8):
            raise ValueError('shortcut_paths requires connectivity=8')
        self.curving = c.get('rounded_paths',False)
        if not isinstance(self.curving,bool) or (self.curving and not self.shortcut):
            raise ValueError('rounded_paths requires shortcut_paths')
        self.scan_directions = c.get('scan_directions', 4)
        if type(self.scan_directions) is not int or self.scan_directions not in (4,8):
            raise ValueError('scan_directions must be 4 or 8')
        budget = c.get('max_navigation_steps',500)
        if type(budget) is not int or budget < 1:
            raise ValueError('max_navigation_steps must be a positive integer')
        self.random = random.Random(c.get('seed', 0))
        self.pos = tuple(c['start'])
        self.estimated = self.pos
        self.particles = ParticleBank(self.pos) if c.get('particle_localizer') else None
        if len({i['id'] for i in c['objects']}) != len(c['objects']):
            raise ValueError('object ids must be unique')
        def in_free_cell(p):
            x, y = p
            return 0 <= y < len(self.grid) and 0 <= x < len(self.grid[0]) and self.grid[y][x] != '#'
        if not in_free_cell(self.pos):
            raise ValueError('start must be in a free cell')
        if any(i.get('category') not in ('box','bottle','tool') and i.get('category') not in CATALOG
               for i in c['objects']):
            raise ValueError('objects must use a supported marker category')
        if not all(in_free_cell(i['position']) for i in c['objects']):
            raise ValueError('objects must start in free cells')
        self.items = {i['id']: dict(i, position=list(i['position']), state='available') for i in c['objects']}
        self.carried = None
        self.events = []
        self.path = [self.pos]
        self.path_steps = [0]
        self.operations = []
        self.replans = 0
        self.recoveries = 0
        self.collisions = 0
        self.steps = 0
        self.movement_steps = 0
        self.distance_cells = 0
        self.stopped = False
        self.failure = None
        self.used_faults = set()
        self.blocked = set()
        self.known_blocked = set()
        self.lidar_missing_until = -1
        self.lidar_missing_count = 0
        self.lidar_outage_pending = False
        error_bound = c.get('scan_error_bound')
        self.scan_consensus = None
        if error_bound is not None:
            scan_budget = c.get('scan_confirmation_budget', 6)
            if type(error_bound) is not int or not 0 <= error_bound <= 4:
                raise ValueError('scan_error_bound must be an integer in [0,4]')
            if type(scan_budget) is not int or scan_budget < 2:
                raise ValueError('scan_confirmation_budget must be at least 2')
            self.scan_consensus = ScanConsensus(self.grid,self.scan_directions,error_bound,scan_budget)
        self.observation_history = []
        self.tf_mode = None
        self.tf_until = -1
        self.tf_last = (0, 0)
        self.tf_waiting = None
        self.pedestrian = None
        self.pedestrian_waiting = False
        self.previous_pedestrian_observation = None
        self.pedestrian_radius = 2
        memory = c.get('experience')
        if memory is not None:
            if memory.get('kind') != 'pedestrian_clearance' or not isinstance(memory.get('radius_cells'), int) or not 2 <= memory['radius_cells'] <= 4:
                raise ValueError('invalid experience')
            units=c.get('cell_size_m',1.0)
            radius=c.get('robot',{}).get('radius_m',.22*units)
            if memory.get('cell_size_m',units)!=units or memory.get('robot_radius_m',radius)!=radius:
                raise ValueError('experience geometry differs from receiver')
            self.pedestrian_radius = memory['radius_cells']
        self.advice = advise(c.get('multi_memory'))
        self.pedestrian_radius = max(self.pedestrian_radius,self.advice.safety_radius,c.get('pedestrian_radius_cells',2))
        self.fresh_scans = 0
        self.forecast_hold = False
        self.clear_votes = {}
        self.control_wait_until = -1
        self.grasp_failures = int(c.get('grasp_failures', 0))
        self.timeline = []
        self.hints = {i['id']: tuple(i['position']) for i in c['objects']}
        self.current_plan = []
        self.preview = []
        self.pose = self.pos
        self.executed = []
        self.reached_waypoints = []
        self.return_goal = tuple(c.get('return_position',c['start']))
        self.expanded_nodes = 0
        self.planner_calls = 0
        self.plan_invalid = False
        self.interlock = None
        self.expected_pose = self.pos
        self.encoder = list(map(float,self.pos))
        self.encoder_correction = (0.,0.)
        self.drift_rate = 0.
        self.drift_until = -1
        self.cell_size = float(c.get('cell_size_m',1))
        self.radius = float(c.get('robot', {}).get('radius_m', .22*self.cell_size))
        if not math.isfinite(self.cell_size) or self.cell_size <= 0 or not 0 < self.radius < .5*self.cell_size:
            raise ValueError('require 0 < robot radius < half a cell')
        self.margin_cells = self.radius/self.cell_size+max(.04,c.get('safe_clearance_cells',.04))
        self.walls = [(x,y) for y,row in enumerate(self.grid) for x,v in enumerate(row) if v=='#']
        self.wall_index = WallIndex(self.grid)
        self.goal_fields = (load_goal_fields(ROOT/'scenarios'/'large'/'goal_index.json',self.grid,self.margin_cells)
                            if c.get('use_goal_index') and self.shortcut else {})
        self.static_route_graph = (make_route_graph(tuple(self.grid),self.margin_cells)
                                   if self.shortcut and len(self.grid)*len(self.grid[0])>=4000 else None)
        cache_size = c.get('route_cache_size', 0)
        if type(cache_size) is not int or not 0 <= cache_size <= 256:
            raise ValueError('route_cache_size must be an integer in [0, 256]')
        self.route_cache = CertifiedRoutes(cache_size) if cache_size else None
        self.inspection_attempts = set()
        self.minimum_clearance = float('inf')
        self.heading = (1,0)
        self.last_markers = []
        self.grip_mode = 'standard'
        self.grasp_feedback = None
        self.watched_marker = None
        self.first_marker_reads = {}
        self.obstacles_seen_by_camera = set()
        self.obstacle_camera = (ObstacleCameraIndex(c.get('obstacle_models', ()))
                                if c.get('vision_obstacles') else None)
        self.marker_cache = None
        self.relocations = []
        self.log('reset', position=self.pos)
        if memory is not None:
            self.log('experience_used', source_task=memory.get('source_task'), radius_cells=self.pedestrian_radius)
        if self.advice.sources:
            self.log('memory_applied',sources=self.advice.sources,safety_radius=self.pedestrian_radius,
                     fresh_scans=self.advice.fresh_scans,replan_first=self.advice.replan_first,
                     history_failure_rate=self.advice.history_failure_rate)
        return self.observe()

    def log(self, event, **data):
        entry = dict(step=self.steps, event=event, **copy.deepcopy(data))
        self.events.append(entry)
        self.snapshot(event, entry)

    def person_at_tick(self):
        p = self.pedestrian
        if p and p['start'] <= self.steps <= p['until']:
            t = self.steps - p['start']
            return tuple(a+t*v for a,v in zip(p['position'],p['velocity']))
        return None

    def snapshot(self, label, details=None, motion=None):
        person = self.person_at_tick()
        position=self.pose if self.curving else self.pos
        gap=clearance(position,self.wall_index,self.blocked,person,self.cell_size,self.radius)
        if motion:
            gap=min(gap,*(clearance(point,self.wall_index,self.blocked,person,self.cell_size,self.radius)
                          for point,_ in curves.samples(motion)))
        self.minimum_clearance = min(gap, self.minimum_clearance)
        self.timeline.append(dict(step=self.steps, label=label, details=details or {},
                                  pos=self.pos, estimate=self.estimated, heading=self.heading,
                                  items=copy.deepcopy(list(self.items.values())),
                                  carried=self.carried, blocked=sorted(self.blocked), person=person,
                                  plan=self.current_plan[:], gap=round(gap,3)))
        if self.curving:
            self.timeline[-1].update(pose=self.pose, preview=self.preview, motion=motion or [])

    def observe(self):
        # Manifest inventory contains last known pickup coordinates. Only local
        # marker observations update them. Timeline is a separate evaluator view.
        inventory = []
        for item in self.items.values():
            record = dict(id=item['id'],category=item['category'],state=item['state'])
            position = self.hints[item['id']] if item['state']=='available' else (
                self.estimated if item['state']=='carried' else self.config['destination'])
            inventory.append(dict(record,position=list(position)))
        sample = self.observation_history[-1] if self.observation_history else {}
        return copy.deepcopy(dict(position=list(self.estimated),objects=inventory,carried=self.carried,
                                  stopped=self.stopped,lidar=sample.get('lidar'),tf=sample.get('tf'),
                                  observed_markers=self.last_markers))

    def free(self, p):
        x, y = p
        return 0 <= y < len(self.grid) and 0 <= x < len(self.grid[0]) and self.grid[y][x] != '#' and p not in self.blocked

    def plan(self, start, goal, algorithm='astar'):
        self.planner_calls += 1
        def known_free(p):
            x, y = p
            return 0 <= y < len(self.grid) and 0 <= x < len(self.grid[0]) and self.grid[y][x] != '#' and p not in self.known_blocked
        if not known_free(start) or not known_free(goal):
            return None
        key = (start, goal, algorithm)
        if self.route_cache is not None:
            path = self.route_cache.get(key, self.known_blocked)
            if path is not None:
                return self.shorten_route(path, known_free) if self.shortcut else path
        offsets = CARDINAL + DIAGONAL if self.connectivity == 8 else CARDINAL
        field=self.goal_fields.get(goal) if algorithm=='astar' else None
        q = [(0, 0, start)]
        costs = {start: 0}
        previous = {}
        while q:
            _, cost, p = heapq.heappop(q)
            if cost != costs[p]:
                continue
            self.expanded_nodes += 1
            if p == goal:
                path = [p]
                while p != start:
                    p = previous[p]
                    path.append(p)
                path.reverse()
                if self.route_cache is not None:
                    self.route_cache.remember(key, path, self.known_blocked, self.segment_cells)
                return self.shorten_route(path,known_free) if self.shortcut else path
            if self.static_route_graph is None:
                edges=(((p[0]+dx,p[1]+dy),SQRT2 if dx and dy else 1,None) for dx,dy in offsets)
            else:
                edges=self.static_route_graph[p]
            for n,delta,cells in edges:
                new=cost+delta
                if new>=costs.get(n,math.inf):
                    continue
                allowed=(not any(cell in self.known_blocked for cell in cells) if cells is not None
                         else all(known_free(cell) for cell in self.segment_cells(p,n)))
                if allowed:
                    costs[n] = new
                    previous[n] = p
                    hx, hy = abs(n[0]-goal[0]), abs(n[1]-goal[1])
                    h = hx + hy
                    if self.connectivity == 8:
                        h = max(hx,hy) + (SQRT2-1)*min(hx,hy)
                    if field is not None:
                        h=max(h,indexed_distance(field,n,len(self.grid[0])))
                    heapq.heappush(q, (new + (h if algorithm == 'astar' else 0), new, n))
        return None

    def segment_cells(self,start,end):
        if self.shortcut:
            return swept_cells(start,end,self.margin_cells)
        return crossing_cells(start,end)

    def shorten_route(self,route,free):
        # Look ahead only a few nodes. Bound each command to 2.5 cells so the
        # controller resamples between shortcuts instead of crossing a room blind.
        result = [route[0]]
        anchor = 0
        while anchor < len(route)-1:
            chosen = anchor+1
            for candidate in range(min(len(route)-1,anchor+5),anchor,-1):
                start,end = route[anchor],route[candidate]
                if math.dist(start,end)<=2.5 and all(free(cell) for cell in self.segment_cells(start,end)):
                    chosen = candidate
                    break
            result.append(route[chosen])
            anchor = chosen
        return result

    def recover(self, failure):
        if self.stopped:
            self.log('recovery_rejected', failure=failure, reason='terminal_state')
            return False
        supported = {'lidar_blackout','tf_interrupt','unreachable','localization_mismatch','kidnap',
                     'odom_drift','lidar_dropout','tf_delay','tf_jump','pedestrian','path_blocked'}
        if failure not in supported:
            raise ValueError('unsupported recovery: ' + str(failure))
        # Recovery never accesses the simulator ground truth as a localization fix.
        self.recoveries += 1
        self.log('failure_detected', failure=failure)
        if failure in ('lidar_blackout', 'tf_interrupt', 'unreachable'):
            self.stopped = True
            self.failure = failure
            self.log('safe_stop', reason=failure)
            return False
        if failure in ('localization_mismatch', 'kidnap', 'odom_drift') and self.scan_consensus:
            self.scan_consensus.reset()
            self.interlock = 'localization_confirmation'
            self.log('recovery',failure=failure,action='confirm_stationary_scans')
            return True
        if failure in ('localization_mismatch', 'kidnap', 'odom_drift'):
            reading, _ = self.sensor_packet()
            matches = self.scan_matches(reading) if reading is not None else []
            if len(matches) != 1:
                self.stopped = True
                self.failure = 'localization_ambiguous'
                self.log('safe_stop', reason=self.failure, candidates=matches)
                return False
            self.estimated = self.expected_pose = matches[0]
            self.encoder_correction = tuple(x-v for x,v in zip(self.estimated,self.encoder))
            action = 'scan_match_relocalization'
        elif failure in ('lidar_dropout', 'tf_delay', 'tf_jump', 'pedestrian'):
            self.interlock = failure
            action = 'wait'
        elif failure == 'path_blocked':
            self.replans += 1
            action = 'replan'
        self.log('recovery', failure=failure, action=action)
        return True

    def inject(self):
        # Fault injection alters the environment or sensor stream only. Detection
        # happens later using observations, not this function's event labels.
        for index, fault in enumerate(self.config.get('faults', [])):
            if index in self.used_faults or self.steps < fault.get('step', 1):
                continue
            self.used_faults.add(index)
            kind = fault['type']
            self.log('fault_injected', failure=kind)
            if kind in ('lidar_dropout', 'lidar_blackout'):
                duration = fault.get('duration', 2 if kind == 'lidar_dropout' else 1000)
                self.lidar_missing_until = max(self.lidar_missing_until, self.steps + duration - 1)
            elif kind == 'kidnap':
                target = tuple(fault['position'])
                if not self.free(target):
                    raise ValueError('kidnap position is blocked')
                self.pos = target
                self.pose = target
                if self.carried is not None:
                    self.items[self.carried]['position'] = list(target)
                self.path.append(target)
                self.path_steps.append(self.steps)
            elif kind == 'odom_drift':
                self.drift_rate = float(fault.get('rate',fault.get('offset',2)))
                self.drift_until = self.steps + fault.get('duration',1)-1
            elif kind == 'particle_degeneracy':
                if self.particles is None:
                    raise ValueError('particle_degeneracy requires particle_localizer')
                self.particles.inject_degeneracy(fault.get('dominance',.97))
            elif kind == 'costmap_pollution':
                self.known_blocked.add(tuple(fault['position']))
                self.plan_invalid = True
            elif kind == 'control_delay':
                self.control_wait_until = self.steps + fault.get('duration',2)-1
            elif kind == 'path_blocked':
                self.blocked.add(tuple(fault['position']))
            elif kind in ('tf_delay', 'tf_jump', 'tf_interrupt'):
                self.tf_mode = kind
                self.tf_until = self.steps + fault.get('duration', 2) - 1
            elif kind == 'pedestrian':
                self.pedestrian = {'position': tuple(fault['position']), 'velocity': tuple(fault.get('velocity', [0,0])), 'start': self.steps, 'until': self.steps + fault.get('duration', 2) - 1}
            elif kind == 'move_object':
                item = self.items[fault['object_id']]
                if item['state'] == 'available':
                    item['position'] = list(fault['position'])
                else:
                    self.log('object_move_ignored', object_id=item['id'], state=item['state'])
            else:
                raise ValueError('unknown fault: ' + kind)
        if self.steps <= self.drift_until:
            self.encoder[0] += self.drift_rate
        self.estimated = tuple(math.floor(v+shift+.5) for v,shift in zip(self.encoder,self.encoder_correction))
        return True

    def tf_observation(self):
        mode = self.tf_mode if self.steps <= self.tf_until else None
        if mode == 'tf_interrupt':
            return None
        if mode == 'tf_delay':
            return {'timestamp': self.steps - 3, 'translation': (0, 0)}
        if mode == 'tf_jump':
            return {'timestamp': self.steps, 'translation': (5, 0)}
        return {'timestamp': self.steps, 'translation': (0, 0)}

    def diagnose_tf(self, tf):
        if tf is None:
            self.failure = 'tf_interrupt'
            self.recoveries += 1
            self.log('failure_detected', failure=self.failure)
            self.stopped = True
            self.log('safe_stop', reason=self.failure, evidence='missing transform')
            return False
        if not 0 <= self.steps - tf['timestamp'] <= self.config.get('tf_max_age',1):
            if self.tf_waiting is None:
                self.recoveries += 1
            self.tf_waiting = 'tf_delay'
            self.log('tf_diagnostic', failure='tf_delay', age=self.steps-tf['timestamp'], action='wait')
            return None
        if sum(abs(a-b) for a,b in zip(tf['translation'],self.tf_last)) > self.config.get('tf_jump_limit',2):
            if self.tf_waiting is None:
                self.recoveries += 1
            self.tf_waiting = 'tf_jump'
            self.log('tf_diagnostic', failure='tf_jump', translation=tf['translation'], action='wait')
            return None
        self.tf_last = tf['translation']
        if self.tf_waiting:
            self.log('recovery', failure=self.tf_waiting, action='wait_for_valid_transform')
            self.tf_waiting = None
        return True

    def scan_matches(self,reading):
        return scan_index(tuple(self.grid), len(reading)).approximate(
            tuple(reading), self.config.get('scan_match_limit', 0),
            self.config.get('scan_match_separation', .125))

    def sensor_packet(self):
        reading = None if self.steps <= self.lidar_missing_until else scan(self.grid, self.pos, self.scan_directions)
        noise=self.config.get('scan_noise_cells',0)
        if reading is not None and noise:
            # External noise is reproducible and observation matching never reads truth.
            rng=random.Random(self.config.get('seed',0)*100000+self.steps)
            reading=tuple(max(0,value+rng.randint(-noise,noise)) for value in reading)
        return reading, self.tf_observation()

    def sample_and_diagnose(self):
        reading, tf = self.sensor_packet()
        sample = {'step': self.steps, 'lidar':reading, 'tf':tf, 'estimated_position':list(self.estimated),
                  'command_prediction':list(self.expected_pose), 'encoder':list(self.encoder),
                  'encoder_correction':list(self.encoder_correction), 'person_track':self.person_at_tick()}
        self.observation_history.append(sample)
        tf_state = self.diagnose_tf(tf)
        if tf_state is False:
            return False
        if reading is None:
            self.lidar_missing_count += 1
            self.lidar_outage_pending = True
            self.fresh_scans = 0
            if self.scan_consensus:
                self.scan_consensus.reset()
            self.log('sensor_missing', consecutive=self.lidar_missing_count)
            if self.lidar_missing_count >= self.config.get('lidar_stop_after',3):
                self.skills.invoke('emergency_stop',self,'lidar_blackout')
                return False
            return None
        self.lidar_missing_count = 0
        if tf_state is None:
            self.fresh_scans = 0
            if self.scan_consensus:
                self.scan_consensus.reset()
            return None
        if self.lidar_outage_pending:
            self.fresh_scans += 1
            required_scans = max(self.advice.fresh_scans,self.config.get('lidar_resume_frames',1))
            if self.fresh_scans < required_scans:
                self.log('memory_sensor_hold',valid_scans=self.fresh_scans,required=required_scans)
                return None
            self.recoveries += 1
            self.log('recovery', failure='lidar_dropout', action='wait_for_fresh_scan')
            self.lidar_outage_pending = False
        if self.scan_consensus:
            return self.diagnose_bounded_scan(reading,sample)
        if self.particles:
            ess=self.particles.effective_size
            sample['effective_particles']=round(ess,4)
            if ess < self.config.get('particle_ess_ratio',1/3)*self.particles.count:
                matches=self.scan_matches(reading)
                self.log('particle_degeneracy_detected',ess=round(ess,4),candidates=matches)
                if len(matches)!=1:
                    self.stopped=True
                    self.failure='particle_localization_unresolved'
                    self.log('safe_stop',reason=self.failure)
                    return False
                self.particles.reseed(matches[0])
                self.skills.invoke('relocalize',self,matches[0],'particle_degeneracy')
                self.log('particles_reseeded',ess=round(self.particles.effective_size,4))
        expected = scan(self.grid, self.estimated, self.scan_directions)
        if tuple(reading) != tuple(expected):
            sample['localization_disagreement']=True
            matches = self.scan_matches(reading)
            cause = 'odom_drift' if self.estimated != self.expected_pose and self.expected_pose in matches else 'kidnap' if self.estimated == self.expected_pose else 'pose_disagreement'
            self.log('localization_mismatch', cause=cause, command_prediction=self.expected_pose, expected=expected, observed=reading, candidate_count=len(matches), before=self.estimated)
            if len(matches) != 1:
                self.failure = 'localization_ambiguous'
                self.recoveries += 1
                self.stopped = True
                self.log('safe_stop', reason=self.failure, candidates=matches)
                return False
            self.skills.invoke('relocalize',self,matches[0],cause)
        return True

    def diagnose_bounded_scan(self,reading,sample):
        verdict,point,raw_count,window_count,frames=self.scan_consensus.observe(reading,self.estimated)
        detail=dict(verdict=verdict,raw_candidates=raw_count,fused_candidates=window_count,frames=frames)
        sample['scan_consensus']=detail
        if verdict=='wait':
            self.log('localization_hold',**detail)
            return None
        if verdict!='confirmed':
            self.failure='localization_'+verdict
            self.stopped=True
            self.log('safe_stop',reason=self.failure,**detail)
            return False
        degenerate=False
        if self.particles:
            ess=self.particles.effective_size
            sample['effective_particles']=round(ess,4)
            degenerate=ess < self.config.get('particle_ess_ratio',1/3)*self.particles.count
            if degenerate:
                self.log('particle_degeneracy_detected',ess=round(ess,4),candidates=[point])
                self.particles.reseed(point)
        if point!=self.estimated or degenerate:
            sample['localization_disagreement']=point!=self.estimated
            if degenerate:
                cause='particle_degeneracy'
            elif point==self.expected_pose and self.estimated!=self.expected_pose:
                cause='odom_drift'
            elif self.estimated==self.expected_pose:
                cause='kidnap'
            else:
                cause='pose_disagreement'
            self.log('localization_mismatch',cause=cause,command_prediction=self.expected_pose,
                     expected=scan(self.grid,self.estimated,self.scan_directions),observed=reading,
                     candidate_count=1,before=self.estimated)
            self.skills.invoke('relocalize',self,point,cause)
            if degenerate:
                self.log('particles_reseeded',ess=round(self.particles.effective_size,4))
        return True

    def apply_localization(self,point,cause):
        # The observation supplies point. Ground truth is used only for metrics.
        prior_error = math.dist(self.estimated,self.pos)*self.cell_size
        self.estimated = self.expected_pose = point
        self.encoder_correction = tuple(x-v for x,v in zip(self.estimated,self.encoder))
        self.relocations.append(dict(step=self.steps,cause=cause,before_m=prior_error,
                                     after_m=math.dist(self.estimated,self.pos)*self.cell_size))
        self.recoveries += 1
        self.replans += 1
        self.plan_invalid = True
        self.log('recovery',failure=cause,action='scan_match_relocalization',position=self.estimated)

    def recognize_camera(self, images, obstacle=False):
        if self.config.get('vision_refinement', True):
            return recognize_with_refinement(images, obstacle)
        return recognize_pixels(images, obstacle, VALIDATED)

    def read_target(self,oid,use_shape):
        readings=read_markers(self.items,self.pos,self.free,self.random,use_shape=use_shape,
                              target_id=oid if use_shape else None,
                              sensor_range=self.config.get('shape_sensor_range',3),
                              geometry_noise=self.config.get('geometry_noise',.018),
                              match_threshold=self.config.get('recognition_threshold',.095))
        if self.config.get('recognition_mode')!='vision':
            return readings
        for reading in readings:
            item=self.items[reading['id']]
            model='unknown' if 'shape_features' in item else item['category']
            seed=self.random.getrandbits(31)
            images=camera(model,seed,conditions=self.config.get('vision_conditions','stress'))
            label=self.recognize_camera(images)
            names={value:key for key,value in TARGETS.items()}
            reading.update(category=names.get(label,label),vision_model=label,camera_seed=seed,
                           camera_hash=hashlib.sha256(b''.join(images)).hexdigest())
        return readings

    def classify_nearby_obstacle(self):
        if self.obstacle_camera is None:
            return
        for obj, closest in self.obstacle_camera.nearby(self.pos, self.obstacles_seen_by_camera):
            if any(not self.free(cell) for cell in swept_cells(self.pos,closest,0) if cell!=closest):
                continue
            self.obstacles_seen_by_camera.add(obj['id'])
            seed=self.config.get('seed',0)*10000+self.steps
            images=camera(obj['obstacle_class'],seed,obstacle=True,conditions='occluded')
            label=self.recognize_camera(images, obstacle=True)
            self.log('obstacle_camera_reading',model_id=obj['id'],position=closest,observed_class=label,
                     camera_seed=seed,camera_hash=hashlib.sha256(b''.join(images)).hexdigest())
            return


    def observe_target_early(self):
        oid=self.watched_marker
        if oid is None or (self.marker_cache and self.steps-self.marker_cache[0]<self.config.get('marker_cache_steps',2)):
            return
        readings=self.read_target(oid,True)
        if not readings or readings[0]['category']=='unknown':
            return
        self.marker_cache=(self.steps,readings[0])
        if oid not in self.first_marker_reads:
            self.first_marker_reads[oid]=self.steps
            self.log('target_acquired',object_id=oid,category=readings[0]['category'],
                     distance_cells=round(math.dist(self.pos,readings[0]['position']),3))

    def check_costmap(self):
        if not any(f['type']=='costmap_pollution' for f in self.config.get('faults',())) and not self.config.get('verify_costmap'):
            return
        radius=self.config.get('costmap_probe_radius',3)
        nearby=[cell for cell in sorted(self.known_blocked) if math.dist(cell,self.estimated)<=radius]
        if self.config.get('inspect_unreachable'):
            nearby=[cell for cell in nearby if all(self.free(point)
                    for point in swept_cells(self.estimated,cell,0) if point!=cell)]
        for cell in nearby:
            self.clear_votes[cell]=self.clear_votes.get(cell,0)+1 if self.free(cell) else 0
        clean=[cell for cell in nearby if self.clear_votes[cell]>=self.config.get('costmap_clear_votes',1)]
        self.observation_history[-1]['costmap_probe']=dict(cells=nearby,cleared=clean)
        if clean:
            self.known_blocked.difference_update(clean)
            for cell in clean:
                self.clear_votes.pop(cell,None)
            self.plan_invalid = True
            self.recoveries += 1
            self.log('costmap_cleaned',cleared=clean,action='local_rebuild')

    def assess_risk(self):
        if not self.config.get('risk_forecast'):
            return False
        tracked=self.observation_history[-1].get('person_track')
        observed=list(self.known_blocked)
        if tracked is not None:
            observed.append(tracked)
        distance=min((math.dist(p,self.estimated) for p in observed),default=5.)
        score=forecast(self.observation_history,self.estimated,self.expected_pose,
                       distance,self.advice.history_failure_rate)
        self.observation_history[-1]['risk_forecast']=score
        high=score['score']>=self.config.get('risk_threshold',.18)
        if high and not self.forecast_hold:
            self.forecast_hold=True
            self.log('risk_warning',action='preemptive_pause',features=score)
            return True
        if not high:
            self.forecast_hold=False
        return False

    def centerline_reachable(self,start,goal):
        queued=[start]
        seen={start}
        while queued:
            point=queued.pop()
            if point==goal:
                return True
            for dx,dy in CARDINAL:
                nxt=(point[0]+dx,point[1]+dy)
                if nxt not in seen and self.free(nxt) and nxt not in self.known_blocked:
                    seen.add(nxt)
                    queued.append(nxt)
        return False

    def find_inspection_point(self,goal,algorithm):
        # Consider only cells currently believed occupied. Travel to a reachable
        # observer position adjacent to one and require a fresh probe there.
        radius=self.config.get('costmap_probe_radius',3)
        nearby=[]
        for cell in sorted(self.known_blocked,key=lambda p:(math.dist(p,goal),p)):
            if cell in self.inspection_attempts:
                continue
            x,y=cell
            for dx,dy in CARDINAL+DIAGONAL:
                point=x+dx,y+dy
                if math.dist(point,cell)<=radius and point!=goal and all(
                    0<=p[1]<len(self.grid) and 0<=p[0]<len(self.grid[0]) and self.grid[p[1]][p[0]]!='#'
                    and p not in self.known_blocked for p in swept_cells(point,cell,0) if p!=cell
                ):
                    nearby.append((point,cell))
        nearby.sort(key=lambda entry:(math.dist(self.estimated,entry[0])+math.dist(goal,entry[1]),entry))
        for point,cell in nearby[:48]:
            if self.plan(self.estimated,point,algorithm):
                return point,cell
        return None

    def navigate(self, goal, algorithm=None, *, allow_inspection=True):
        goal = tuple(goal)
        if len(goal)!=2 or any(type(v)!=int for v in goal):
            raise ValueError('goal must be two integer grid coordinates')
        algorithm = algorithm or self.config.get('planner', 'astar')
        if algorithm not in ('astar', 'dijkstra'):
            raise ValueError('unknown planner')
        if self.config.get('early_goal_check') and not self.stopped:
            x,y=goal
            reason=('outside_map' if not (0<=y<len(self.grid) and 0<=x<len(self.grid[0]))
                    else 'occupied_goal' if self.grid[y][x]=='#' else None)
            if reason:
                self.failure='unreachable'
                self.stopped=True
                self.log('goal_diagnostic',reason=reason,suggestion='select_reachable_free_workstation',goal=goal)
                self.log('safe_stop',reason=self.failure,goal=goal)
                return False
        route = []
        commands = []
        for _ in range(self.config.get('max_navigation_steps', 500)):
            if self.stopped:
                return False
            if self.estimated == goal and self.interlock is None:
                return self.arrive(goal)
            self.steps += 1
            if not self.inject():
                return False
            person = self.person_at_tick()
            moving_center = self.pose if self.curving else self.pos
            touching_block = self.curving and self.blocked and clearance(
                moving_center, (), self.blocked, None, self.cell_size, self.radius)==0
            if self.pos in self.blocked or touching_block:
                self.collisions += 1
                self.stopped = True
                self.failure = 'obstacle_contact'
                self.log('safe_stop', reason=self.failure, position=self.pos)
                return False
            if person is not None and math.dist(moving_center,person)*self.cell_size <= self.radius+.25*self.cell_size:
                self.collisions += 1
                self.stopped = True
                self.failure = 'pedestrian_contact'
                self.log('safe_stop', reason=self.failure, position=person)
                return False
            state = self.sample_and_diagnose()
            if state is False:
                return False
            risk_hold=self.assess_risk()
            if state is None or risk_hold:
                continue
            if self.steps<=self.control_wait_until:
                self.log('control_wait',reason='command_delay')
                continue
            self.check_costmap()
            self.classify_nearby_obstacle()
            if self.plan_invalid or not route or route[0] != self.estimated or any(p in self.known_blocked for p in route):
                route = self.skills.invoke('replan',self,goal,algorithm)
                self.plan_invalid = False
                if self.curving and route:
                    in_map = lambda p: (0 <= p[1] < len(self.grid) and
                                        0 <= p[0] < len(self.grid[0]) and
                                        self.grid[p[1]][p[0]]!='#' and p not in self.known_blocked)
                    physical_estimate = tuple(p+e-a for p,e,a in zip(self.pose,self.estimated,self.pos))
                    commands = curves.commands(route,physical_estimate,in_map,self.margin_cells)
                    self.preview = [piece for command in commands for piece in command]
            path = route
            self.current_plan = path or []
            if path is None:
                x,y = goal
                if not (0<=y<len(self.grid) and 0<=x<len(self.grid[0])):
                    reason = 'outside_map'
                elif self.grid[y][x]=='#' or goal in self.known_blocked:
                    reason = 'occupied_goal'
                elif allow_inspection and self.config.get('inspect_unreachable') and len(self.inspection_attempts)<4:
                    inspection=self.find_inspection_point(goal,algorithm)
                    if inspection:
                        observer,cell=inspection
                        self.inspection_attempts.add(cell)
                        self.log('inspect_cut',observer=observer,cell=cell,goal=goal)
                        if not self.navigate(observer,algorithm,allow_inspection=False):
                            return False
                        route=[]
                        continue
                    reason='no_connected_route'
                elif self.shortcut and self.centerline_reachable(self.estimated,goal):
                    reason = 'narrow_passage'
                else:
                    reason = 'no_connected_route'
                self.log('goal_diagnostic', reason=reason,suggestion='select_reachable_free_workstation',goal=goal)
                self.failure = 'narrow_passage' if reason=='narrow_passage' else 'unreachable'
                self.stopped = True
                self.log('safe_stop', reason=self.failure, goal=goal)
                return False
            next_position = path[1] if len(path) > 1 else self.estimated
            command = commands[0] if self.curving and commands else []
            if self.pedestrian and self.steps <= self.pedestrian['until']:
                ped = self.pedestrian
                elapsed = self.steps - ped['start']
                origin, velocity = ped['position'], ped['velocity']
                person = (origin[0] + velocity[0]*elapsed, origin[1] + velocity[1]*elapsed)
                previous = self.previous_pedestrian_observation
                observed_velocity = ((person[0]-previous[1][0], person[1]-previous[1][1])
                                     if previous and previous[0] == self.steps - 1 else (0,0))
                self.previous_pedestrian_observation = (self.steps, person)
                horizon=self.config.get('pedestrian_horizon',1)
                predicted=tuple(p+v*horizon for p,v in zip(person,observed_velocity))
                if not self.free(person):
                    self.failure = 'invalid_pedestrian_trajectory'
                    self.stopped = True
                    self.log('safe_stop', reason=self.failure, position=person)
                    return False
                # Conservative one-tick constant-velocity prediction in grid space.
                distance = min(abs(p[0]-self.estimated[0])+abs(p[1]-self.estimated[1]) for p in (person, predicted))
                corridor_occupied = self.shortcut and any(
                    point_segment_distance(p,self.estimated,next_position) <= self.radius/self.cell_size+.5
                    for p in (person,predicted)
                )
                if command:
                    corridor_occupied |= any(math.dist(hazard,p) <= self.radius/self.cell_size+.55
                                             for hazard in (person,predicted) for p,_ in curves.samples(command))
                if distance <= self.pedestrian_radius or next_position in (person, predicted) or corridor_occupied:
                    if not self.pedestrian_waiting:
                        self.recoveries += 1
                    self.pedestrian_waiting = True
                    self.log('pedestrian_detected', position=person, predicted=predicted, distance=distance, action='emergency_stop')
                    continue
            self.interlock = None
            if self.pedestrian_waiting:
                self.log('recovery', failure='pedestrian', action='resume_after_clear')
                self.pedestrian_waiting = False
            if self.estimated == goal:
                return self.arrive(goal)
            # A simple forward occupancy sensor detects an unexpected obstruction.
            crossed = (curves.footprint(command,self.margin_cells) if command
                       else self.segment_cells(self.estimated,next_position))
            probe_depth=max(1+int(self.advice.replan_first),self.config.get('occupancy_lookahead',1))
            for index in range(1,min(probe_depth,len(path)-1)):
                extended=(curves.footprint(commands[index],self.margin_cells)
                          if self.curving and len(commands)>index else self.segment_cells(path[index],path[index+1]))
                crossed=tuple(dict.fromkeys((*crossed,*extended)))
            blocked_ahead = [cell for cell in crossed if cell in self.blocked]
            self.observation_history[-1]['forward_occupancy'] = dict(cell=next_position, occupied=bool(blocked_ahead))
            if len(crossed) > 1:
                self.observation_history[-1]['forward_occupancy']['checked_cells'] = crossed
            if blocked_ahead:
                self.known_blocked.update(blocked_ahead)
                if self.advice.replan_first:
                    self.log('memory_replan',blocked=blocked_ahead,action='reuse_replan')

                route = []
                self.replans += 1
                self.recoveries += 1
                self.log('recovery', failure='path_blocked', action='replan', position=blocked_ahead[0])
                continue
            if next_position != self.estimated:
                dx = next_position[0] - self.estimated[0]
                dy = next_position[1] - self.estimated[1]
                actual_next = (self.pos[0] + dx, self.pos[1] + dy)
                actual_motion = curves.translate(command,tuple(p-e for p,e in zip(self.pos,self.estimated)))
                actual_cells = (curves.footprint(actual_motion,self.margin_cells) if actual_motion
                                else self.segment_cells(self.pos,actual_next))
                if not all(self.free(cell) for cell in actual_cells):
                    # The move is rejected before contact; do not count it as a collision.
                    self.stopped = True
                    self.failure = 'motion_blocked'
                    self.log('safe_stop', reason='motion_blocked', attempted_position=actual_next)
                    return False
                self.encoder[0] += dx
                self.encoder[1] += dy
                self.heading = (dx,dy)
                self.pos = actual_next
                if actual_motion:
                    self.pose, angle = curves.sample(actual_motion[-1],1)
                    self.heading = (math.cos(angle),math.sin(angle))
                    self.executed.append(dict(step=self.steps,pieces=actual_motion))
                    commands = commands[1:]
                    self.preview = [piece for part in commands for piece in part]
                else:
                    self.pose = actual_next
                if self.carried is not None:
                    self.items[self.carried]['position'] = list(actual_next)
                self.movement_steps += 1
                self.distance_cells += sum(p['length'] for p in actual_motion) if actual_motion else math.hypot(dx,dy)
                self.estimated = next_position
                self.path.append(self.pos)
                self.path_steps.append(self.steps)
                self.expected_pose = next_position
                route = path[1:]
                self.current_plan = route
                self.snapshot('move',motion=actual_motion)
                self.observe_target_early()
                if self.watched_marker and self.marker_cache and self.config.get('follow_moving_target'):
                    marker=self.marker_cache[1]
                    candidate=tuple(marker['position'])
                    expected=tuple(self.hints[self.watched_marker])
                    if goal==expected and candidate!=goal:
                        goal=self.hints[self.watched_marker]=candidate
                        route=[]
                        self.replans += 1
                        self.recoveries += 1
                        self.log('target_updated',object_id=self.watched_marker,goal=goal,early=True)
                if self.estimated == goal:
                    return self.arrive(goal)
        self.failure = self.tf_waiting or ('pedestrian_timeout' if self.pedestrian_waiting else 'navigation_timeout')
        self.stopped = True
        self.log('safe_stop', reason=self.failure)
        return False

    def arrive(self, goal):
        self.current_plan = []
        self.preview = []
        self.log('navigation_arrived', goal=goal)
        waypoints = self.config.get('nav_goals', [])
        if len(self.reached_waypoints) < len(waypoints):
            expected = waypoints[len(self.reached_waypoints)]
            if tuple(expected) == goal:
                self.reached_waypoints.append(list(goal))
        return True

    def manipulate(self, task):
        if self.stopped or self.interlock:
            self.log('manipulation_rejected', reason=self.interlock or 'terminal_state', action=task.get('action'))
            return False
        obj = self.items[task['object_id']]
        action = task['action']
        self.grasp_feedback = None
        ok = False
        if action=='pick' and obj['state']=='available' and self.pos==tuple(obj['position']):
            if obj.get('grip_only') and obj['grip_only']!=task.get('mode','standard'):
                self.grasp_feedback = 'grip_mismatch'
                self.log('grasp_mismatch',object_id=obj['id'],mode=task.get('mode','standard'))
                record=dict(step=self.steps,action=action,object_id=obj['id'],position=list(self.pos),success=False)
                self.operations.append(record)
                self.log('manipulation',action=action,object_id=obj['id'],position=list(self.pos),success=False)
                return False
        if action == 'pick' and self.grasp_failures > 0:
            self.grasp_failures -= 1
            self.grasp_feedback = 'transient_contact'
        elif action == 'pick' and obj['state'] == 'available' and self.carried is None and self.pos == tuple(obj['position']):
            obj['state'] = 'carried'
            self.carried = obj['id']
            ok = True
        elif action == 'place' and self.carried == obj['id'] and self.pos == tuple(task['destination']) == tuple(self.config['destination']):
            obj['state'] = 'placed'
            obj['position'] = list(self.pos)
            self.carried = None
            ok = True
        record = {'step': self.steps, 'action': action, 'object_id': obj['id'], 'position': list(self.pos), 'success': ok}
        self.operations.append(record)
        self.log('manipulation', action=action, object_id=obj['id'], position=list(self.pos), success=ok)
        return ok

    def pick_rank(self,oid,destination):
        pickup=self.hints[oid]
        route=self.plan(self.estimated,pickup,self.config.get('planner','astar'))
        outbound=self.plan(pickup,tuple(destination),self.config.get('planner','astar'))
        if not route or not outbound:
            return math.inf
        return sum(math.dist(a,b) for segment in (route,outbound) for a,b in zip(segment,segment[1:]))

    def run(self):
        home = tuple(self.config.get('return_position',self.config['start']))
        destination = self.config['destination']
        existing = len(self.reached_waypoints)
        for goal in self.config.get('nav_goals', [])[existing:]:
            if not self.skills.invoke('navigate',self,goal):
                self.log('task_finished', success=False)
                return False
        remaining = [key for key,obj in self.items.items() if obj['state']!='placed']
        while remaining and not self.stopped:
            # Nearest-object baseline; uses the simulated observation.
            if self.carried is not None:
                oid = self.carried
            elif self.config.get('order','nearest')=='input':
                oid=remaining[0]
            elif self.config.get('order')=='route_cost':
                oid=min(remaining,key=lambda key:self.pick_rank(key,destination))
            else:
                oid = min(remaining, key=lambda i: abs(self.estimated[0]-self.hints[i][0])+abs(self.estimated[1]-self.hints[i][1]))
            self.log('task_order', object_id=oid, strategy=self.config.get('order', 'nearest'))
            obj = self.items[oid]
            goal = self.hints[oid]
            use_shape = self.config.get('recognition_mode') in ('shape_color','catalog','vision')
            self.watched_marker = oid if use_shape else None
            self.marker_cache = None
            picked = self.carried == oid
            retries=self.config.get('grasp_retry_limit',3)
            if self.config.get('adaptive_grasp') and not picked:
                self.grip_mode=self.config.get('initial_grip','standard')
            for attempt in range(0 if picked else retries):
                if not self.skills.invoke('navigate',self,goal):
                    break
                goal=self.hints[oid]
                if self.marker_cache and self.steps-self.marker_cache[0]<=self.config.get('marker_cache_steps',2):
                    self.last_markers = [self.marker_cache[1]]
                else:
                    self.last_markers = self.read_target(oid,use_shape)
                marker = next((m for m in self.last_markers if m['id']==oid), None)
                if marker is None or marker['category'] != obj['category']:
                    self.marker_cache = None
                    self.log('recognition_failed', object_id=oid, observations=self.last_markers)
                    continue
                self.log('identified', object_id=oid, category=marker['category'], rgb=marker['rgb'], position=marker['position'], **{k:marker[k] for k in ('measured_shape','match_distance','vision_model','camera_seed','camera_hash') if k in marker})
                if tuple(marker['position']) != goal:
                    goal = self.hints[oid] = tuple(marker['position'])
                    self.replans += 1
                    self.recoveries += 1
                    self.marker_cache = None
                    self.log('target_updated', object_id=oid, goal=goal)
                    self.log('grasp_retry', object_id=oid, attempt=attempt+1)
                    continue
                if self.skills.invoke('grasp',self,oid):
                    picked = True
                    break
                self.marker_cache = None
                if attempt<retries-1:
                    self.recoveries += 1
                    self.log('grasp_retry', object_id=oid, attempt=attempt+1)
                    if self.config.get('adaptive_grasp'):
                        if self.config.get('feedback_grasp') and self.grasp_feedback == 'transient_contact':
                            self.log('grasp_feedback_retry', object_id=oid, mode=self.grip_mode,
                                     feedback=self.grasp_feedback)
                        else:
                            choices=('standard','soft','firm')
                            self.grip_mode=choices[(choices.index(self.grip_mode)+1)%len(choices)]
                            self.log('grasp_strategy_changed',object_id=oid,mode=self.grip_mode)
            self.watched_marker = None
            if not picked:
                break
            if not self.skills.invoke('navigate',self,destination) or not self.skills.invoke('place',self,oid,destination):
                break
            remaining.remove(oid)
        if not remaining and not self.stopped:
            self.return_goal=self.select_return(home)
        success = not remaining and self.skills.invoke('safe_return',self,self.return_goal) and self.mission_complete()
        if not success and not remaining and self.failure is None:
            self.failure = 'mission_state_mismatch'
            self.stopped = True
            self.log('safe_stop', reason=self.failure)
        if not success and not self.failure:
            self.failure = 'manipulation_failed'
            self.stopped = True
            self.log('safe_stop', reason=self.failure)
        self.log('task_finished', success=success)
        return success

    def select_return(self,home):
        candidates=self.config.get('return_alternatives',())
        if not candidates:
            return home
        algorithm=self.config.get('planner','astar')
        for point in [home,*map(tuple,candidates)]:
            if self.plan(self.estimated,point,algorithm):
                if point!=home:
                    self.log('return_alternative',goal=point,primary=home)
                return point
        return home

    def mission_complete(self):
        waypoints = [list(p) for p in self.config.get('nav_goals', [])]
        destination = tuple(self.config['destination'])
        return (not self.stopped and self.carried is None
                and self.reached_waypoints == waypoints and self.pos == self.return_goal
                and all(item['state'] == 'placed' and tuple(item['position']) == destination
                        for item in self.items.values()))

    def evaluate(self):
        wall_distances=(self.wall_index.manhattan(point) for point in self.path)
        min_wall_cells=min((distance for distance in wall_distances if distance is not None),default=None)
        # Heuristic exposure indicator, not a calibrated failure probability.
        wall_component = max(0.0, (3 - min_wall_cells) / 3) if min_wall_cells is not None else 0.0
        sensor_component = min(0.2, sum(e['event'] == 'sensor_missing' for e in self.events) * 0.05)
        person_component = 0.2 if any(e['event'] == 'pedestrian_detected' for e in self.events) else 0.0
        risk_score = min(1.0, wall_component + sensor_component + person_component + (1.0 if self.collisions else 0.0))
        success = self.mission_complete()
        error = math.dist(self.pos,self.return_goal)
        metrics = dict(success=success, simulation_steps=self.steps, planner_calls=self.planner_calls,
                       expanded_nodes=self.expanded_nodes, collision_count=self.collisions,
                       replan_count=self.replans, recovery_count=self.recoveries,
                       motion_steps=self.movement_steps, path_length_cells=round(self.distance_cells,6), min_wall_distance_cells=min_wall_cells,
                       min_obstacle_clearance_m=round(self.minimum_clearance,3),
                       relocations=copy.deepcopy(self.relocations),
                       duration_sec=self.steps*self.config.get('step_seconds',1.0),
                       path_length_m=round(self.distance_cells*self.cell_size,6),
                       final_position_error_m=round(error*self.cell_size,6), final_position_error_cells=error)
        if 'return_position' in self.config or 'return_alternatives' in self.config:
            metrics['return_goal']=self.return_goal
        if self.curving:
            metrics['arc_pieces'] = sum(piece['kind']=='arc' for move in self.executed for piece in move['pieces'])
        if self.config.get('recognition_mode') in ('shape_color','catalog','vision'):
            metrics['recognition_lead_steps'] = {
                event['object_id']:event['step']-self.first_marker_reads.get(event['object_id'],event['step'])
                for event in self.events if event['event']=='identified'
            }
        actions = [e['action'] for e in self.events if e['event']=='recovery']
        if self.stopped:
            actions.append('safe_stop')
        evidence = ['map.json','observations.json','trajectory/base_path.csv','trajectory/manipulation.json',
                    'logs/execution.json','trajectory/overview.svg','trajectory/replay.html','trajectory/timeline.json']
        if self.curving:
            evidence += ['trajectory/continuous_path.csv','trajectory/motion_geometry.json']
        return dict(task_id=self.config['task_id'], status='success' if success else 'failure',
                    failure_type=self.failure, recovery_action=actions[-1] if actions else None,
                    risk_score=round(risk_score,3),metrics=metrics,evidence=evidence)

    def export_result(self, directory):
        out = Path(directory)
        (out/'trajectory').mkdir(parents=True, exist_ok=True)
        (out/'logs').mkdir(exist_ok=True)
        def write(name, data):
            (out/name).write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
        write('map.json', self.config)
        write('observations.json', self.observation_history)
        write('trajectory/manipulation.json', self.operations)
        write('logs/execution.json', self.events)
        write('result.json', self.evaluate())
        (out/'trajectory/overview.svg').write_text(render(self), encoding='utf-8')
        write('trajectory/timeline.json', self.timeline)
        make_replay(self, out/'trajectory/replay.html')
        if self.curving:
            write('trajectory/motion_geometry.json',self.executed)
            with (out/'trajectory/continuous_path.csv').open('w',newline='',encoding='utf-8') as file:
                writer=csv.writer(file)
                writer.writerow(['step','x_m','y_m','heading_rad'])
                for move in self.executed:
                    writer.writerows((move['step'],round(point[0]*self.cell_size,6),
                                      round(point[1]*self.cell_size,6),round(heading,6))
                                     for point,heading in curves.samples(move['pieces']))

        with (out/'trajectory/base_path.csv').open('w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['sample','step','x','y'])
            writer.writerows((i,self.path_steps[i],*point) for i,point in enumerate(self.path))
        return out

