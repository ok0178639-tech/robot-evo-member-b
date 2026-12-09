"""Run the acceptance matrix and matched planner trials. Exit nonzero on a mismatch."""
from __future__ import annotations
import csv
import json
import time
from pathlib import Path
from statistics import mean
from experience import learn, load
from simulator import ROOT, Simulator

OUT = ROOT/'results'/'evaluation'
BASE = json.loads((ROOT/'scenarios'/'baseline.json').read_text(encoding='utf-8-sig'))


def fault(kind, step=1, **kwargs):
    return dict(type=kind, step=step, **kwargs)


# name, scenario overrides, terminal reason (None = success), required observed events
def cases():
    def case(name, patch=None, terminal=None, **event):
        return (name, patch or {}, terminal, event)
    def injected(name, f, terminal=None, **event):
        return case(name, {'faults':[f]}, terminal, **event)
    yield case('normal', event='task_finished',success=True)
    yield injected('dropout',fault('lidar_dropout',2,duration=2), action='wait_for_fresh_scan')
    yield injected('blackout',fault('lidar_blackout',2,duration=6),'lidar_blackout',event='sensor_missing',consecutive=3)
    yield injected('kidnapped',fault('kidnap',position=[9,3]),action='scan_match_relocalization',failure='kidnap')
    yield case('ambiguous',dict(scan_directions=4,faults=[fault('kidnap',position=[5,4])]),
               'localization_ambiguous',event='localization_mismatch')
    yield case('former_scan_alias',dict(start=[5,1],objects=[],nav_goals=[[9,3]],
              faults=[fault('kidnap',position=[5,4])]),
              action='scan_match_relocalization',failure='kidnap')
    yield injected('odometry_drift',fault('odom_drift',offset=2), action='scan_match_relocalization',failure='odom_drift')
    yield injected('tf_delay',fault('tf_delay'), action='wait_for_valid_transform',failure='tf_delay')
    yield injected('tf_jump',fault('tf_jump'), action='wait_for_valid_transform',failure='tf_jump')
    yield injected('tf_interrupt',fault('tf_interrupt'),'tf_interrupt',event='safe_stop',reason='tf_interrupt')
    yield case('tf_persistent',dict(max_navigation_steps=12,faults=[fault('tf_delay',duration=30)]),'tf_delay',action='wait',failure='tf_delay')
    yield injected('contact',fault('path_blocked',position=[1,1]),'obstacle_contact',event='safe_stop',reason='obstacle_contact')
    yield injected('detour',fault('path_blocked',position=[1,2]),action='replan',failure='path_blocked')
    yield injected('moving_person',fault('pedestrian',position=[4,1],velocity=[-1,0],duration=3),event='recovery',action='resume_after_clear')
    yield case('persistent_person',dict(max_navigation_steps=12,faults=[fault('pedestrian',position=[2,1],duration=30)]),'pedestrian_timeout',event='pedestrian_detected')
    yield injected('object_moved',fault('move_object',object_id='box_1',position=[3,3]),event='target_updated')
    yield case('grasp_retry',dict(grasp_failures=1),event='manipulation',action='pick',success=False)
    yield case('grasp_exhausted',dict(grasp_failures=4),'manipulation_failed',event='safe_stop')
    yield case('bad_goal',dict(destination=[0,0]),'unreachable',event='goal_diagnostic',reason='occupied_goal')
    yield case('outside',dict(destination=[99,0]),'unreachable',event='goal_diagnostic',reason='outside_map')
    yield case('route_sealed',dict(objects=[],nav_goals=[[3,2]],faults=[fault('path_blocked',position=[1,2]),fault('path_blocked',position=[2,1])]),'unreachable',event='goal_diagnostic',reason='no_connected_route')
    for name,goal,newrow in [('patrol_west',[3,6],'#.......#.....#'),('patrol_east',[9,2],'#..........#..#'),('patrol_cross',[12,6],'#.............#')]:
        grid=BASE['map'].copy()
        grid[4]=newrow
        yield case(name,dict(map=grid,objects=[],nav_goals=[goal]),event='navigation_arrived',goal=tuple(goal))
    demo=json.loads((ROOT/'scenarios'/'demo.json').read_text(encoding='utf-8-sig'))
    yield case('carry_detour',demo,action='replan',failure='path_blocked')
    diagonal_demo=json.loads((ROOT/'scenarios'/'demo_diagonal.json').read_text(encoding='utf-8'))
    yield case('diagonal_carry',diagonal_demo,action='replan',failure='path_blocked')
    rounded_demo=json.loads((ROOT/'scenarios'/'demo_rounded.json').read_text(encoding='utf-8'))
    yield case('rounded_carry',rounded_demo,action='replan',failure='path_blocked')


def dump_csv(path, rows):
    with path.open('w',encoding='utf-8-sig',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def check(sim, reason, event):
    result=sim.evaluate()
    assert result['metrics']['success']==(reason is None), (sim.config['task_id'],result)
    assert sim.failure==reason and sim.stopped==(reason is not None)
    assert any(all(e.get(k)==v for k,v in event.items()) for e in sim.events), (sim.config['task_id'],event)
    assert sim.collisions==int(reason in ("obstacle_contact","pedestrian_contact"))
    if reason is None:
        assert sim.pos==tuple(sim.config['start']) and sim.carried is None
        assert all(t['state']=='placed' and t['position']==sim.config['destination'] for t in sim.items.values())
    else:
        assert sim.events[-1]['step']==sim.steps
    return result


def trial(name, config, reason, event, location):
    start=time.perf_counter()
    sim=Simulator(dict(config,task_id=name))
    sim.run()
    elapsed=time.perf_counter()-start
    result=check(sim,reason,event)
    sim.export_result(location)
    assert all((location/f).is_file() for f in result['evidence'])
    m=result['metrics']
    return sim,dict(case=name,planner=config.get('planner','astar'),status=result['status'],terminal=reason or '',
                    sim_sec=m['duration_sec'],wall_sec=round(elapsed,6),length_m=m['path_length_m'],
                    clearance_m=m['min_obstacle_clearance_m'],recoveries=m['recovery_count'],
                    replans=m['replan_count'],expanded=m['expanded_nodes'],risk=result['risk_score'])


def run(out=OUT):
    out.mkdir(parents=True,exist_ok=True)
    table=[]
    directories=[]
    for name,patch,reason,event in cases():
        for planner in ('astar','dijkstra'):
            config=dict(BASE,**patch)
            config['planner']=planner
            loc=out/name if planner=='astar' else out/'dijkstra'/name
            _,row=trial(name,config,reason,event,loc)
            table.append(row)
            directories.append(loc)
    source_cfg=dict(BASE,objects=[],nav_goals=[[3,6]],faults=[fault('pedestrian',position=[2,1],duration=2),fault('path_blocked',step=4,position=[1,3])])
    source,_=trial('experience_source',source_cfg,None,{'action':'resume_after_clear'},out/'experience_source')
    assert any(e.get('action')=='replan' for e in source.events)
    learn(source,out/'experience.json')
    target_cfg=dict(BASE,faults=[fault('pedestrian',position=[4,1],duration=1),fault('path_blocked',step=4,position=[3,4])])
    target_cfg['map']=BASE['map'][:]
    target_cfg['map'][4]='#.......#.....#'
    control,_=trial('without_memory',target_cfg,None,{'event':'task_finished'},out/'without_memory')
    target_cfg['experience']=load(out/'experience.json')
    with_memory,_=trial('with_memory',target_cfg,None,{'event':'experience_used'},out/'with_memory')
    assert any(e.get('action')=='emergency_stop' for e in with_memory.events)
    assert not any(e.get('action')=='emergency_stop' for e in control.events)
    order=[]
    for strategy in ('input','nearest'):
        cfg=dict(BASE,objects=list(reversed(BASE['objects'])),order=strategy)
        _,row=trial(strategy,cfg,None,{'event':'task_finished'},out/('order_'+strategy))
        order.append(row)
    dump_csv(out/'order_comparison.csv',order)
    dump_csv(out/'planner_comparison.csv',table)
    main=[r for r in table if r['planner']=='astar']
    dump_csv(out/'summary.csv',main)
    report=['# 二维仿真验收报告','',f'固定种子 {BASE["seed"]}。每种算法各运行 {len(main)} 个相同任务，其中 {sum(r["status"]=="success" for r in main)} 个要求完成，{sum(r["status"]=="failure" for r in main)} 个要求安全终止。每次同时检查终态、具体事件、碰撞数和证据索引。','',
            '|算法|任务成功率|平均仿真秒|平均本机运行秒|平均实走米|最小间隙米|平均恢复数|平均展开节点|','|---|---:|---:|---:|---:|---:|---:|---:|']
    for planner in ('astar','dijkstra'):
        rows=[r for r in table if r['planner']==planner]
        means=[mean(r[k] for r in rows) for k in ('sim_sec','wall_sec','length_m','recoveries','expanded')]
        report.append(f'|{planner}|{sum(r["status"]=="success" for r in rows)/len(rows):.1%}|{means[0]:.2f}|{means[1]:.5f}|{means[2]:.2f}|{min(r["clearance_m"] for r in rows):.2f}|{means[3]:.2f}|{means[4]:.1f}|')
    noncontact=[r for r in main if r['terminal']!='obstacle_contact']
    report+=['',f'主动注入接触的 contact 案例将总体最小间隙降为 0 米。其余 {len(noncontact)} 个 A* 案例的最小间隙为 {min(r["clearance_m"] for r in noncontact):.2f} 米。']
    report+=['','统计包括预期失败任务。本机执行耗时包括状态记录，受负载影响。间隙按每个采样状态的底盘圆与墙体、临时路障及行人边缘计算。','',
             '|抓取策略|仿真秒|行驶米|风险分|','|---|---:|---:|---:|']
    report += [f'|{r["case"]}|{r["sim_sec"]}|{r["length_m"]}|{r["risk"]}|' for r in order]
    report+=['','同一逆序清单、同一起终点；最近目标策略是启发式。','',
             '经验复用对照使用新地图和相同障碍时序。无经验时第 1 步继续，有经验时第 1 步停车。详见 with_memory 和 without_memory 的事件与轨迹。','',
             '|场景|实际终态|终止原因|仿真秒|重规划|恢复|','|---|---|---|---:|---:|---:|']
    report += [f'|{r["case"]}|{r["status"]}|{r["terminal"]}|{r["sim_sec"]}|{r["replans"]}|{r["recoveries"]}|' for r in main]
    reference=next(row for row in main if row['case']=='carry_detour')
    advanced=next(row for row in main if row['case']=='diagonal_carry')
    report += ['', '## 搬运演示路径', '',
               '|模式|行驶米|控制步对应仿真秒|重规划|恢复|',
               '|---|---:|---:|---:|---:|']
    for mode,row in [('四方向参考',reference),('八方向与局部捷径',advanced)]:
        report.append(f'|{mode}|{row["length_m"]:.2f}|{row["sim_sec"]:.1f}|{row["replans"]}|{row["recoveries"]}|')
    report += ['', '两个演示使用相同地图、物体、起点及放置区。路障均在抓取箱子后触发。控制周期是仿真约定，不能将步数差直接解释为同速底盘的物理节时。']
    (out/'REPORT.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    print(f'{len(main)} matched scenarios x 2 planners; transfer and order comparisons passed')
    directories.extend(out/name for name in ('experience_source','without_memory','with_memory',
                                             'order_input','order_nearest'))
    return directories


if __name__=='__main__':
    run()

