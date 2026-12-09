"""Verify full missions on ten large courses and before/after decisive failures."""
import csv
from html import escape
import json
import math
from pathlib import Path

from adapter import read_json
from advanced_suite import event_matches
from simulator import ROOT, Simulator


def store(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')


def large_runs(out):
    directories=[]
    report=[]
    terminal=[None]*6+['lidar_blackout','tf_interrupt','unreachable','manipulation_failed']
    primary_events=[
        {'action':'replan'},{'event':'control_wait'},{'failure':'odom_drift','action':'scan_match_relocalization'},
        {'event':'costmap_cleaned'},{'event':'pedestrian_detected'},{'failure':'tf_jump'},None,None,
        {'reason':'occupied_goal'},{'event':'recognition_failed'},
    ]
    signatures=set()
    for index,expected in enumerate(terminal,1):
        config=read_json(ROOT/'scenarios'/'large'/f'large_{index:02}.json')
        grid=config['map']
        assert (len(grid[0]),len(grid))==(100,51) and tuple(grid) not in signatures
        signatures.add(tuple(grid))
        simulator=Simulator(config)
        success=simulator.run()
        assert success==(expected is None) and simulator.failure==expected and simulator.collisions==0
        assert len(simulator.goal_fields)==50
        required=primary_events[index-1]
        assert not required or event_matches(simulator,required)
        camera=[e for e in simulator.events if e['event']=='obstacle_camera_reading']
        identified={e['object_id'] for e in simulator.events
                    if e['event']=='identified' and 'camera_hash' in e}
        assert len(camera)>=10 and (not success or len(identified)==3)
        models=config['obstacle_models']
        classes=len({m['obstacle_class'] for m in models})
        gates=config['layout_meta']['gates']
        assert classes==24 and len(models)>=275 and any(gate['width']==1 for gate in gates)
        path=out/'large'/config['task_id']
        simulator.export_result(path)
        metrics=simulator.evaluate()['metrics']
        arcs=metrics.get('arc_pieces',0)
        assert arcs>0
        longest=0.
        sustained=0.
        last=None
        for move in simulator.executed:
            for segment in move['pieces']:
                if segment['kind']=='arc':
                    sustained=0.
                    last=None
                    continue
                start,end=segment['start'],segment['end']
                angle=math.atan2(end[1]-start[1],end[0]-start[0])
                if last is None or abs(math.remainder(angle-last,2*math.pi))>.02:
                    sustained=0.
                sustained+=segment['length']*simulator.cell_size
                longest=max(longest,sustained)
                last=angle
        report.append(dict(arc_pieces=arcs,max_straight_motion_m=round(longest,3),scene=config['task_id'],name=config['display_name'],
                           width=len(grid[0]),height=len(grid),models=len(models),classes=classes,
                           rooms=config['layout_meta']['rooms'],gates=len(gates),
                           largest_open_square=config['layout_meta']['largest_open_square'],
                           max_straight_grid_run=config['layout_meta']['max_straight_grid_run'],
                           narrow_gates=sum(g['width']==1 for g in gates),
                           status='success' if success else 'failure',terminal=simulator.failure,
                           collisions=metrics['collision_count'],path_m=metrics['path_length_m'],
                           replans=metrics['replan_count'],vision_observations=len(camera),
                           unknown_observations=sum(e['observed_class']=='unknown' for e in camera),
                           directory=path.relative_to(out).as_posix()))
        directories.append(path)
    store(out/'large_summary.json',report)
    head=['# 十张 100×51 大型压力赛道','',
          '每张 5,100 格，旧复杂图面积 510 格。中间也铺有密集障碍，布置含狭窄错位转弯、绕行和相近立体模型。安全由占用轮廓判断，视觉模型分类独立记录。','',
          '|编号|赛道|实体数 / 类别|圆弧数|最长连续直行米|结果|',
          '|---|---|---:|---:|---:|---|']
    for row in report:
        status=row['terminal'] or '完成搬运及返回'
        head.append(f"|{row['scene']}|{row['name']}|{row['models']} / {row['classes']}|"
                    f"{row['arc_pieces']}|{row['max_straight_motion_m']:.2f}|{status}|")
    head+=['','6 个完整完成，4 个预期安全停止，十张的碰撞计数为 0。每张最大连续空地 4×4 格，无遮挡的轴向及对角线通道长度不超过 8 格。','']
    (out/'LARGE_TRACKS.md').write_text('\n'.join(head),encoding='utf-8')

    listing=[]
    for row in report:
        href=row['directory']+'/trajectory/replay.html'
        style='good' if row['status']=='success' else 'detected'
        status='完成任务' if row['status']=='success' else '按预期安全停止'
        listing.append(f'<a href="{href}"><span class="{style}">{status}</span>'
                       f'<strong>{escape(row["name"])}</strong>'
                       f'<small>{row["scene"]} · {row["models"]} 个实体 · {row["narrow_gates"]} 道单格门</small></a>')
    (out/'large_index.html').write_text("""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>十张大型压力赛道</title>
<style>
*{box-sizing:border-box}body{font:16px/1.5 "Microsoft YaHei",system-ui;color:#192d33;background:#eef4f4;margin:0}
main{max-width:1100px;margin:30px auto;padding:0 18px}h1{margin:0 0 7px;font-size:33px}p,small{color:#4f666b}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(225px,1fr));gap:13px}
a{display:grid;gap:6px;padding:15px;background:#fff;border:1px solid #d3e0e1;border-radius:13px;text-decoration:none;color:inherit}
a:hover{border-color:#1c7569}strong{font-size:20px}span{justify-self:start;border-radius:5px;padding:1px 6px;font-size:12px}
.good{color:#155a4b;background:#e4f6ee}.detected{color:#8c3e22;background:#ffefe4}
</style><main><h1>十张大型压力赛道</h1>
<p>100×51 格 · 中央密集障碍与连续转弯 · 6 个完成 · 4 个安全停止。点击进入回放，可切换全图与跟随视角。</p><section>"""
         +''.join(listing)+'</section></main></html>',encoding='utf-8')
    return directories


def _pick_cut():
    for index in range(1,11):
        original=read_json(ROOT/'scenarios'/'large'/f'large_{index:02}.json')
        config=dict(original,use_goal_index=False,vision_obstacles=False,objects=[],faults=[])
        sim=Simulator(config)
        for gate in config['layout_meta']['gates']:
            if gate['width']!=1:
                continue
            barrier=tuple(gate['center'])
            start,goal=(tuple(config['layout_meta']['stations'][node]) for node in gate['rooms'])
            if math.dist(start,barrier)<=3.1 or not sim.plan(start,goal):
                continue
            sim.known_blocked={barrier}
            if sim.plan(start,goal) is None:
                return original,start,goal,barrier
            sim.known_blocked.clear()
    raise AssertionError('no certified one-cell cut found')


def difficult_counterexamples(out):
    config,start,goal,barrier=_pick_cut()
    base=dict(config,start=start,destination=goal,nav_goals=[goal],objects=[],
              use_goal_index=False,vision_obstacles=False,verify_costmap=True,
              faults=[dict(type='costmap_pollution',position=barrier,step=1)])
    directories=[]
    report=[]
    for label,active,true_obstacle,expected in [
        ('stale_cut_old',False,False,False),('stale_cut_solved',True,False,True),
        ('real_cut_safe_stop',True,True,False),
    ]:
        instance=dict(base,task_id=label,inspect_unreachable=active)
        if true_obstacle:
            instance['faults']=[*instance['faults'],dict(type='path_blocked',position=barrier,step=1)]
        sim=Simulator(instance)
        assert sim.run()==expected and sim.collisions==0
        if active:
            assert event_matches(sim,{'event':'inspect_cut'})
        if expected:
            assert event_matches(sim,{'event':'costmap_cleaned'})
        else:
            assert sim.failure=='unreachable'
        if true_obstacle:
            assert not event_matches(sim,{'event':'costmap_cleaned'})
        path=out/'large_counterexamples'/label
        sim.export_result(path)
        report.append(dict(task=label,track=config['task_id'],start=start,goal=goal,cut=barrier,
                           success=expected,steps=sim.steps,terminal=sim.failure,
                           actual_blockage=true_obstacle,used_inspection=active))
        directories.append(path)
    store(out/'large_cut_comparison.json',report)
    return directories


def run(out):
    directories=large_runs(out)
    directories.extend(difficult_counterexamples(out))
    print('Large-track acceptance: ten layouts, six completed and four safe failure cases; cut counterexamples verified',flush=True)
    return directories

