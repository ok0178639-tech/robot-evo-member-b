import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from adapter import RobotAdapter
from evaluate import BASE
from model import clearance
from simulator import Simulator


class ReleaseTests(unittest.TestCase):
    def test_file_source_roundtrip_and_missing_stream(self):
        original=RobotAdapter(ROOT/'scenarios'/'adapter_demo.json')
        self.assertTrue(original.run())
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            manifest=root/'task.json'
            src=root/'sensor.json'
            config=dict(BASE,data_source=dict(mode='recorded',file=src.name))
            manifest.write_text(json.dumps(config))
            src.write_text(json.dumps(original.observation_history))
            replay=RobotAdapter(manifest)
            self.assertTrue(replay.run())
            self.assertEqual(replay.path,original.path)
            exported=replay.export_result(root/'round_trip')
            restored=RobotAdapter(exported/'map.json')
            self.assertTrue(restored.run())
            self.assertEqual(restored.path,replay.path)
            first=original.observation_history[0]
            src.write_text(json.dumps([first]))
            broken=RobotAdapter(manifest)
            self.assertFalse(broken.run())
            self.assertEqual(broken.failure,'tf_interrupt')
            self.assertEqual(broken.movement_steps,1)
            first=dict(first,lidar=None)
            src.write_text(json.dumps([dict(first,step=i,tf=dict(timestamp=i,translation=[0,0])) for i in range(1,4)]))
            lost=RobotAdapter(manifest)
            self.assertFalse(lost.run())
            self.assertEqual(lost.failure,'lidar_blackout')
            self.assertEqual(lost.movement_steps,0)

    def test_same_goal_with_interlock_checks_then_arrives(self):
        sim=Simulator(dict(BASE,max_navigation_steps=1))
        self.assertTrue(sim.recover('lidar_dropout'))
        self.assertTrue(sim.navigate(BASE['start']))
        self.assertEqual(sim.steps,1)
        self.assertEqual(sim.movement_steps,0)
        self.assertFalse(sim.stopped)

    def test_repeat_patrol_keeps_terminal_result_consistent(self):
        sim=Simulator(dict(BASE,objects=[],nav_goals=[[2,1]]))
        self.assertTrue(sim.run())
        first=sim.steps
        self.assertTrue(sim.run())
        self.assertTrue(sim.evaluate()['metrics']['success'])
        self.assertEqual(sim.steps,first)

    def test_run_continues_from_a_manually_picked_object(self):
        sim=Simulator(BASE)
        self.assertTrue(sim.navigate([3,2]))
        self.assertTrue(sim.manipulate({'action':'pick','object_id':'box_1'}))
        self.assertTrue(sim.run())
        picks=[a for a in sim.operations if a['action']=='pick' and a['object_id']=='box_1']
        self.assertEqual(len(picks),1)

    def test_move_fault_does_not_move_held_or_delivered_item(self):
        cfg=dict(BASE,faults=[dict(type='move_object',step=4,object_id='box_1',position=[4,3]),
                             dict(type='lidar_dropout',step=4,duration=2),
                             dict(type='move_object',step=20,object_id='box_1',position=[4,3])])
        sim=Simulator(cfg)
        self.assertTrue(sim.run())
        self.assertEqual(sim.items['box_1']['position'],BASE['destination'])
        self.assertEqual([e['state'] for e in sim.events if e['event']=='object_move_ignored'],
                         ['carried','placed'])
        for frame in sim.timeline:
            if frame['carried']=='box_1':
                item=next(i for i in frame['items'] if i['id']=='box_1')
                self.assertEqual(item['position'],list(frame['pos']))

    def test_diagonal_rays_detect_a_cardinal_scan_alias(self):
        cfg=dict(BASE,objects=[],start=[5,1],nav_goals=[[9,3]],
                 faults=[dict(type='kidnap',step=1,position=[5,4])])
        sim=Simulator(cfg)
        self.assertTrue(sim.run())
        self.assertEqual(sim.evaluate()['metrics']['relocations'][0]['before_m'],3)
        self.assertEqual(sim.evaluate()['metrics']['relocations'][0]['after_m'],0)

    def test_audit_rejects_corruption_of_intermediate_path_sample(self):
        from verify import audit
        sim=Simulator(BASE)
        self.assertTrue(sim.run())
        with tempfile.TemporaryDirectory() as temp:
            folder=sim.export_result(temp)
            audit(folder)
            csv_path=folder/'trajectory'/'base_path.csv'
            lines=csv_path.read_text().splitlines()
            fields=lines[2].split(',')
            fields[2]='99'
            lines[2]=','.join(fields)
            csv_path.write_text('\n'.join(lines)+'\n')
            with self.assertRaisesRegex(AssertionError,'base_path'):
                audit(folder)

    def test_package_gate_rejects_evidence_changed_after_indexing(self):
        from release import verify_packaged_evidence
        from verify import audit

        sim = Simulator(BASE)
        self.assertTrue(sim.run())
        with tempfile.TemporaryDirectory() as temp:
            evaluation = Path(temp)
            folder = sim.export_result(evaluation / 'normal')
            records = [dict(audit(folder), directory='normal')]
            verify_packaged_evidence(evaluation, records)
            evidence = folder / 'observations.json'
            evidence.write_bytes(evidence.read_bytes() + b' ')
            with self.assertRaisesRegex(ValueError, r'normal/observations.json'):
                verify_packaged_evidence(evaluation, records)

    def test_advanced_route_replans_if_the_robot_sweeps_a_blocked_cell(self):
        import math

        for planner in ('astar','dijkstra'):
            with self.subTest(planner=planner):
                sim=RobotAdapter(ROOT/'scenarios'/'demo_diagonal.json')
                sim.config['planner']=planner
                self.assertTrue(sim.run())
                self.assertEqual(sim.collisions,0)
                event=next(e for e in sim.events if e.get('action')=='replan')
                self.assertEqual(event['position'], (3,3))
                at_replan=next(f for f in sim.timeline if f['details']==event)
                self.assertEqual(at_replan['carried'],'box_1')
                deltas=[(abs(x1-x2),abs(y1-y2)) for (x1,y1),(x2,y2) in zip(sim.path,sim.path[1:])]
                self.assertTrue(any(sorted(delta)==[1,2] for delta in deltas))
                self.assertAlmostEqual(sim.evaluate()['metrics']['path_length_m'],
                                       sum(math.hypot(*delta) for delta in deltas),places=5)

    def test_corner_cannot_be_cut_by_a_shortcut(self):
        config=dict(BASE,map=['#####','#.#.#','#...#','#####'],start=[1,1],
                    destination=[2,2],objects=[],connectivity=8,shortcut_paths=True)
        sim=Simulator(config)
        for planner in ('astar','dijkstra'):
            self.assertEqual(sim.plan((1,1),(2,2),planner),[(1,1),(1,2),(2,2)])

    def test_curved_moves_have_continuous_endpoints_and_adaptive_angles(self):
        import math
        from curves import sample

        sim=RobotAdapter(ROOT/'scenarios'/'demo_rounded.json')
        self.assertTrue(sim.run())
        arc_pieces=[p for motion in sim.executed for p in motion['pieces'] if p['kind']=='arc']
        self.assertGreater(len({round(abs(p['sweep']),4) for p in arc_pieces}),2)
        self.assertGreater(len({round(p['radius'],4) for p in arc_pieces}),2)
        for move,next_move in zip(sim.executed,sim.executed[1:]):
            a,b=move['pieces'][-1],next_move['pieces'][0]
            self.assertLess(math.dist(a['end'],b['start']),1e-9)
            if a['kind']==b['kind']=='arc' and a['center']==b['center']:
                self.assertAlmostEqual(sample(a,1)[1],sample(b,0)[1])
        self.assertEqual(sim.pos,tuple(sim.config['start']))
        self.assertEqual(sim.pose,sim.pos)

    def test_shapes_distinguish_identical_colors_and_reject_novel_shape(self):
        from model import read_markers
        import random

        kinds=['box','bottle','tool','unknown']
        items={name:dict(id=name,state='available',position=[1,1],category=name,rgb=[166,147,135])
               for name in kinds}
        visible=read_markers(items,(1,1),lambda _:True,random.Random(22),use_shape=True)
        self.assertEqual([reading['category'] for reading in visible],kinds)
        items['box']['position']=[3,1]
        blocked=read_markers(items,(1,1),lambda p:p!=(2,1),random.Random(22),use_shape=True)
        self.assertNotIn('box',[reading['id'] for reading in blocked])

    def test_scan_confirmation_restarts_after_stale_tf(self):
        from evaluate import BASE

        config=dict(BASE,objects=[],nav_goals=[[6,4]],scan_error_bound=0,
                    faults=[dict(type='kidnap',step=1,position=[9,3]),
                            dict(type='tf_delay',step=2,duration=1)])
        sim=Simulator(config)
        self.assertTrue(sim.run())
        self.assertEqual(sim.relocations[0]['step'],4)
        self.assertEqual(sim.relocations[0]['after_m'],0.)
        self.assertFalse(any(f['label']=='move' and f['step']<4 for f in sim.timeline))

    def test_contradictory_scans_fail_without_choosing_nearest_pose(self):
        from evaluate import BASE
        from temporal_localization import ScanConsensus

        matching=ScanConsensus(BASE['map'],8,0,4)
        one,two=(9,3),(12,6)
        self.assertEqual(matching.observe(matching.signatures[one],(1,1))[0],'wait')
        verdict,pose,*_=matching.observe(matching.signatures[two],(1,1))
        self.assertEqual(verdict,'inconsistent')
        self.assertIsNone(pose)

    def test_indexed_clearance_matches_original_square_distance(self):
        from model import WallIndex,clearance
        from evaluate import BASE

        grid=BASE['map']
        walls=[(x,y) for y,row in enumerate(grid) for x,v in enumerate(row) if v=='#']
        index=WallIndex(grid)
        for position in [(1,1),(5.14,3.63),(3.4,2.11),(11.58,6.72),(0.12,5.31)]:
            self.assertAlmostEqual(clearance(position,index,{(3,2)},(12,4),1,.22),
                                   clearance(position,walls,{(3,2)},(12,4),1,.22))
            self.assertAlmostEqual(index.manhattan(position),
                                   min(abs(position[0]-x)+abs(position[1]-y) for x,y in walls))

    def test_pixel_labels_depend_on_images_and_unknown_rejects(self):
        from pixel_vision import VALIDATED,camera,recognize
        for label in ('triangle_ring','rectangle_beveled','capsule_plate'):
            self.assertEqual(recognize(camera(label,4021,conditions='clean'),settings=VALIDATED),label)
        self.assertEqual(recognize(camera('unknown',4021,conditions='clean'),settings=VALIDATED),'unknown')

    def test_last_available_step_arrives(self):
        sim=Simulator(dict(BASE,max_navigation_steps=1))
        self.assertTrue(sim.navigate([1,2]))
        self.assertEqual(sim.steps,1)
        self.assertFalse(sim.stopped)

    def test_external_goal_outside_allowed_drop_zone(self):
        sim=Simulator(BASE)
        sim.navigate([3,2])
        self.assertTrue(sim.manipulate({'action':'pick','object_id':'box_1'}))
        self.assertFalse(sim.manipulate({'action':'place','object_id':'box_1','destination':[3,2]}))
        self.assertEqual(sim.carried,'box_1')

    def test_causes_and_scoring(self):
        for kind,extra,error in [('odom_drift',{'offset':2},2),('kidnap',{'position':[9,3]},(68)**.5)]:
            sim=Simulator(dict(BASE,faults=[dict(type=kind,step=1,**extra)]))
            self.assertTrue(sim.run())
            metric=sim.evaluate()['metrics']['relocations'][0]
            self.assertEqual(metric['cause'],kind)
            self.assertAlmostEqual(metric['before_m'],error)
            self.assertEqual(metric['after_m'],0)

    def test_subcell_odometry_bias_accumulates_before_alarm(self):
        sim=Simulator(dict(BASE,faults=[dict(type='odom_drift',step=1,rate=.2,duration=5)]))
        self.assertTrue(sim.run())
        diag=[e for e in sim.events if e['event']=='localization_mismatch']
        self.assertEqual(diag[0]['cause'],'odom_drift')
        self.assertEqual(diag[0]['step'],3)
        self.assertEqual(sim.evaluate()['metrics']['relocations'][0]['after_m'],0)

    def test_marker_disagreement_prevents_pick(self):
        items=[dict(BASE['objects'][0],rgb=[58,158,207])]
        sim=Simulator(dict(BASE,objects=items))
        self.assertFalse(sim.run())
        self.assertEqual(sim.operations,[])
        self.assertEqual(sim.events[-2]['event'],'safe_stop')
        failure=next(e for e in sim.events if e['event']=='recognition_failed')
        self.assertEqual(failure['observations'][0]['category'],'bottle')

    def test_clearance_geometry(self):
        self.assertAlmostEqual(clearance((1,1),[(0,1)],[],None,1,.22),.28)
        self.assertAlmostEqual(clearance((2,2),[],[(3,3)],None,1,.22),(.5)**.5-.22)
        self.assertAlmostEqual(clearance((1,1),[],[],(2,1),1,.22),.53)

    def test_carrying_detour_is_visible_in_replay(self):
        sim=RobotAdapter(ROOT/'scenarios'/'demo.json')
        self.assertTrue(sim.run())
        frames=sim.timeline
        blocked=next(i for i,f in enumerate(frames) if f['details'].get('action')=='replan')
        self.assertEqual(frames[blocked]['carried'],'box_1')
        self.assertIn((3,3),frames[blocked]['plan'])
        next_move=next(f for f in frames[blocked+1:] if f['label']=='move')
        self.assertNotIn((3,3),next_move['plan'])
        self.assertNotEqual(next_move['pos'],(3,3))
        self.assertEqual(frames[-1]['pos'],tuple(BASE['start']))
        self.assertEqual(sum(x['state']=='placed' for x in frames[-1]['items']),3)

    def test_combined_unavailable_signals_hold_robot(self):
        sim=Simulator(dict(BASE,faults=[dict(type='tf_interrupt',step=1),
                                        dict(type='lidar_dropout',step=1,duration=2)]))
        self.assertFalse(sim.run())
        self.assertEqual(sim.pos,tuple(BASE['start']))
        self.assertEqual(sim.failure,'tf_interrupt')
        self.assertEqual(sim.operations,[])

    def test_unavailable_marker_and_displaced_target(self):
        cfg=dict(BASE,faults=[dict(type='move_object',object_id='box_1',step=1,position=[8,7])])
        sim=Simulator(cfg)
        self.assertFalse(sim.run())
        self.assertEqual(sim.failure,'manipulation_failed')
        self.assertFalse(any(x['action']=='pick' for x in sim.operations))

    def test_blackout_still_detected_when_tf_is_stale(self):
        cfg=dict(BASE,faults=[dict(type='tf_delay',step=1,duration=10),
                             dict(type='lidar_blackout',step=1,duration=10)])
        sim=Simulator(cfg)
        self.assertFalse(sim.run())
        self.assertEqual(sim.failure,'lidar_blackout')
        self.assertEqual(sim.steps,3)
        self.assertEqual(sim.movement_steps,0)

    def test_recovery_refuses_missing_replay_ranges(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)
            (path/'empty.json').write_text('[]')
            config=dict(BASE,data_source={'mode':'recorded','file':'empty.json'})
            (path/'task.json').write_text(json.dumps(config))
            sim=RobotAdapter(path/'task.json')
            self.assertFalse(sim.recover('kidnap'))
            self.assertEqual(sim.failure,'localization_ambiguous')

