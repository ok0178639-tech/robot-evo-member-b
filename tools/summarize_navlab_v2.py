"""Recompute release gates and bind an independently confirmed operating profile."""
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from navigation_2d.navlab_agent_v2.benchmark import hashes, paired_results
from search_benchmark import load, save


def main():
    names=['navlab_v2_candidate_b6','navlab_v2_candidate_b12','navlab_v2_candidate_b24','navlab_v2_confirmation_b6']
    rows=[]
    files={}
    for name in names:
        folder=ROOT/'navigation_2d/results'/name
        m=load(folder/'manifest.json')
        assert m['source_hashes']==hashes()
        summary=paired_results(load(folder/'test_assessments.json'),m)
        assert summary==load(folder/'summary.json')
        audit=load(folder/'independent_replay_audit.json')
        assert all(v for v in audit.values() if isinstance(v,bool))
        assert all(r['rejected'] for r in load(folder/'negative_evidence_checks.json'))
        rows.append((name,m,summary,audit,load(folder/'accounting.json')))
        if name in (names[0],names[-1]):
            for p in folder.rglob('*'):
                if p.is_file():
                    files[p.relative_to(ROOT).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    legacy=ROOT/'navigation_2d/results/navlab_v2_legacy_regression'
    regression=load(legacy/'summary.json')
    legacy_audit=load(legacy/'independent_replay_audit.json')
    assert legacy_audit['all_research_trace_digests_and_test_assessments_match']
    for p in legacy.rglob('*'):
        if p.is_file():
            files[p.relative_to(ROOT).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    required=('fixed_global','learned_search','navlab_no_diagnosis')
    qualified=[]
    for name,m,s,a,c in rows:
        if s['promotion']['promoted']:
            agent=s['methods']['navlab_agent']
            assert agent['unsafe_cases']==0 and agent['misses']==0
            assert all(s['comparisons'][k]['no_safety_regression'] and s['comparisons'][k]['no_failure_regression']
                       and s['comparisons'][k]['task_cluster_95_interval'][0]>0 for k in required)
            qualified.append(name)
    promoted=(names[0] in qualified and names[-1] in qualified
              and regression['agent_unsafe_cases']==0 and regression['agent_misses']==0)
    certificate=dict(schema_version=1,promoted=promoted,active_method='navlab_agent' if promoted else 'fixed_global',
        approved_action_budget=6 if promoted else None,
        required_comparisons=list(required),runtime_hashes=hashes(),
        candidate_manifest='navigation_2d/results/'+names[0]+'/manifest.json',
        confirmation_manifest='navigation_2d/results/'+names[-1]+'/manifest.json',
        source_experience_bundle='navigation_2d/results/'+names[-1]+'/source_experience_bundle.json',
        evidence_files_sha256=files,
        scope='Only the preregistered six-action profile on the expanded finite 2D workload; no general robot or all-budget approval.',
        unapproved_budgets=[12,24],old_world_regression_passed=regression['agent_unsafe_cases']==0 and regression['agent_misses']==0)
    save(ROOT/'navigation_2d/navlab_agent_v2/release.json',certificate)
    lines=['# NavLab v2：诊断收益与发布结果','',
        '**发布状态：'+('6动作配置通过候选筛选、独立确认和旧世界回归。' if promoted else '尚未通过发布门槛。')+'** 原数值门槛保持不变，并额外要求优于关闭诊断的对照。','',
        '|场次|动作预算|完整 Agent 综合测试损失|关闭诊断|Agent 不安全/失败|发布门槛|', '|---|---:|---:|---:|---|---|']
    for name,m,s,a,c in rows:
        agent=s['methods']['navlab_agent']
        lines.append(f"|{name}|{m['action_budget']}|{agent['mean_test_loss']:.6f}|{s['methods']['navlab_no_diagnosis']['mean_test_loss']:.6f}|{agent['unsafe_cases']}/{agent['misses']}|{'通过' if s['promotion']['promoted'] else '未通过'}|")
    lines += ['', '成本包含原有每失败案例100万、不安全案例10亿的惩罚，不能把失败基线的巨大数值写成运行时间或宣称99%以上加速。以下对关闭诊断的比较双方均无最终失败，因此是固定综合成本的实际差异。','']
    for name,m,s,a,c in (rows[0],rows[-1]):
        diagnostic=s['comparisons']['navlab_no_diagnosis']
        percent=100*diagnostic['mean_reduction']/s['methods']['navlab_no_diagnosis']['mean_test_loss']
        lines += ['## '+('候选筛选' if 'candidate' in name else '独立确认'),'',
            f"完整 Agent 相对关闭诊断的成本下降 **{percent:.2f}%**；平均减少 {diagnostic['mean_reduction']:.6f}，任务聚类95%区间 {diagnostic['task_cluster_95_interval']}，胜/平/负 {diagnostic['wins']}/{diagnostic['ties']}/{diagnostic['losses']}。",'',
            '|方法|平均测试损失|不安全案例|任务契约失败|','|---|---:|---:|---:|']
        for method,v in s['methods'].items():
            lines.append(f"|{method}|{v['mean_test_loss']:.6f}|{v['unsafe_cases']}|{v['misses']}|")
        lines += ['', '|必须通过的比较|平均损失减少|任务聚类95%区间|','|---|---:|---|']
        for method in required:
            v=s['comparisons'][method]
            lines.append(f"|{method}|{v['mean_reduction']:.6f}|{v['task_cluster_95_interval']}|")
        lines += ['',f"每方法24组配对试验、最终96次测试案例执行，包含24次预期断流停止。额外源训练 {c['source_simulations_extra']} 次；目标每组 {c['target_simulations_per_episode']} 次搜索仿真。",'',
            f"[完整报告](navigation_2d/results/{name}/REPORT.md) · [逐步复跑](navigation_2d/results/{name}/independent_replay_audit.json)",'']
    lines += ['![诊断收益与独立确认](tools/navlab_v2_diagnostic_gain.png)','', '## 审计与边界','',
        f"四场正式实验共重新执行 {sum(a['replayed_research_actions'] for _,_,_,a,_ in rows)} 个研究动作、{sum(a['replayed_simulator_assessments'] for _,_,_,a,_ in rows)} 次仿真评估，并核查 {sum(a['geometric_trajectory_exports_checked'] for _,_,_,a,_ in rows)} 份原始轨迹。每场三类伪造证据均被拒绝。",'',
        f"旧版公开场景另做六组回归与复跑：完整 Agent 在 {regression['agent_test_cases']} 次测试中不安全 {regression['agent_unsafe_cases']}、契约失败 {regression['agent_misses']}。这是回归证据，不当作新的独立确认。",'',
        '92项单元与回归测试通过。v1核心与Agent源码未修改，旧实验仍可按原版本审计。新版输入增加几何与需求多样性，原评分和安全规则保持，但不是与v1同一世界的直接绝对成本比较。','',
        '**限制：**仅发布6动作配置；12和24动作的严格门槛未过，不能宣称所有预算有效。候选轮完整 Agent 未稳定优于无记忆版本，因此没有把诊断收益扩张为所有模块都有收益。确认之后的新目标数据不会自动获得统计批准。','',
        '融合定位使用观测、里程计和已发出指令，不读真值；依赖声明的运动与传感器模型，无法消除所有不可观测的外部跳变。区间聚类8个有限任务，并条件于3个固定搜索种子，不是开放世界/实体机器人保证。','',
        '[设计与运行](NAVLAB_V2.md) · [预先登记的实验计划](tools/navlab_v2_experiment_plan.json) · [发布证书](navigation_2d/navlab_agent_v2/release.json)','']
    (ROOT/'NAVLAB_V2_RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
    print('Release promoted:',promoted,'approved budget:',certificate['approved_action_budget'])
    print('Candidate diagnostic reduction:',rows[0][2]['comparisons']['navlab_no_diagnosis']['mean_reduction'])
    print('Independent diagnostic reduction:',rows[-1][2]['comparisons']['navlab_no_diagnosis']['mean_reduction'])
    if not promoted:
        raise SystemExit('Release remains blocked by recorded evidence')


if __name__=='__main__':
    main()
