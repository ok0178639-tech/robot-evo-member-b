"""Present frozen reports and decision evidence; never change the release gate."""
import json
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[1]


def load(p):
    return json.loads(p.read_text(encoding='utf-8'))


def decision_impact(folder):
    index = load(folder / 'episode_index.json')
    pairs = {}
    for entry in index:
        parts = entry['identity'].split('/')
        if parts[0] != 'target' or parts[-1] not in ('navlab_agent', 'navlab_no_memory'):
            continue
        result = load(folder / entry['path'])
        key = '/'.join(parts[:-1])
        pairs.setdefault(key, {})[parts[-1]] = result
    changed_first = changed_any = changed_final = 0
    details = []
    for key, pair in pairs.items():
        a, b = pair['navlab_agent'], pair['navlab_no_memory']
        def sequence(trace):
            return [(r['slot'], r['hypothesis']['skill'] if r.get('hypothesis') else None,
                     r['candidate'], r.get('case_selection', {}).get('pilot'))
                    for r in trace['records'] if r['action'] == 'pilot']
        sa, sb = sequence(a), sequence(b)
        first = sa[0] != sb[0]
        any_change = sa != sb
        final = a['selected_policy'] != b['selected_policy']
        changed_first += first
        changed_any += any_change
        changed_final += final
        details.append(dict(pair=key, first_decision_changed=first,
                            experiment_sequence_changed=any_change, final_policy_changed=final))
    return dict(paired_episodes=len(pairs), first_decision_changed=changed_first,
        experiment_sequence_changed=changed_any, final_policy_changed=changed_final,
        interpretation='Episode-memory ablation, conditioned on the same source search model; not a claim that every memory entry helps.',
        pairs=details)


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lines = ['# Stella NavLab Agent：实际结果', '',
        '这是在已有二维导航项目上新增的规则式实验研究 Agent。报告同时保留两个预定预算和全部六组对照，不以某一组均值替代固定发布门槛。', '',
        '|动作预算|全局随机|目标内反馈搜索|复用源统计的搜索|无假设记忆 Agent|无诊断 Agent|完整 Agent|发布门槛|',
        '|---|---:|---:|---:|---:|---:|---:|---|']
    data = []
    for budget in (12, 24):
        folder = ROOT / 'navigation_2d/results' / f'navlab_agent_v1_1_budget{budget}'
        summary = load(folder / 'summary.json')
        audit = load(folder / 'independent_replay_audit.json')
        negatives = load(folder / 'negative_evidence_checks.json')
        assert all(r['rejected'] for r in negatives) and all(v for v in audit.values() if isinstance(v, bool))
        behavior, accounting = load(folder / 'agent_behavior.json'), load(folder / 'accounting.json')
        impact = decision_impact(folder)
        (folder / 'memory_decision_impact.json').write_text(json.dumps(impact, indent=2)+'\n', encoding='utf-8')
        methods = list(summary['methods'])
        values = [summary['methods'][m]['mean_test_loss'] for m in methods]
        lines.append('|' + str(budget) + '|' + '|'.join(f'{v:.6f}' for v in values)
                     + '|' + ('通过' if summary['promotion']['promoted'] else '未通过，保留全局随机回退') + '|')
        data.append((budget, folder, summary, audit, behavior, accounting, impact))
    lines += ['', '成本为固定综合指标及失败惩罚，不是墙钟时间。每组24个配对搜索试验，最终每个方法执行96次测试案例，其中24次是预期安全停止守卫，不是96次成功搬运。', '',
        '**结论边界：**完整 Agent 在这两档预算下优于全局随机，但相对复用源统计的搜索器的优势很小，未达到发布门槛；去掉诊断的版本在两档预算下均值更好，24动作下去掉假设记忆也略好。因此不能宣称诊断模块或假设记忆普遍带来质量收益。工程闭环已经实现，模块的额外收益仍需新测试。', '',
        '## Agent 确实执行了什么', '']
    for budget, folder, summary, audit, behavior, accounting, impact in data:
        lines += [f'### {budget}动作预算', '',
            f"- 完整 Agent 实际执行小试 {behavior['pilots']} 次、补齐覆盖 {behavior['coverage_checks']} 次、独立开发验证 {behavior['independent_validations']} 次。",
            f"- 确认假设 {behavior['confirmed_hypotheses']} 项、否决 {behavior['rejected_hypotheses']} 项、预算耗尽未确认 {behavior['inconclusive_hypotheses']} 项。",
            f"- 源任务积累 {behavior['source_experiences']} 条正负经验；{behavior['memory_informed_pilots']} 次小试检索到经验。实际出现的首要诊断：{', '.join(behavior['distinct_context_diagnoses'])}。",
            f"- 对照去掉假设记忆后，{impact['paired_episodes']} 组配对中有 {impact['first_decision_changed']} 组首项实验改变，{impact['experiment_sequence_changed']} 组实验序列改变，{impact['final_policy_changed']} 组最终参数改变。是否改善质量仍以测试结果为准。",
            f"- 逐项重新运行 {audit['replayed_research_actions']} 个研究动作、{audit['replayed_simulator_assessments']} 次仿真评估，并独立核查 {audit['geometric_trajectory_exports_checked']} 份原始轨迹导出。三类重算哈希的伪造证据均被拒绝。",
            f"- 每个目标方法/任务/种子使用 {accounting['target_simulations_per_episode']} 次搜索仿真。额外源训练 {accounting['source_simulations_extra']} 次；各组同时报告，不隐藏预训练成本。", '',
            '|完整 Agent 对比|平均成本减少|胜/平/负|按任务聚类的95%区间|', '|---|---:|---|---|']
        for baseline, r in summary['comparisons'].items():
            lines.append(f"|{baseline}|{r['mean_reduction']:.6f}|{r['wins']}/{r['ties']}/{r['losses']}|{r['task_cluster_95_interval']}|")
        lines += ['', f"[完整报告](navigation_2d/results/{folder.name}/REPORT.md) · [全部决策](navigation_2d/results/{folder.name}/episode_index.json) · [复跑审计](navigation_2d/results/{folder.name}/independent_replay_audit.json)", '']
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8), constrained_layout=True)
    colors = dict(fixed_global='#607d8b', adaptive_search='#ed9a39', learned_search='#a16ab8',
                  navlab_no_memory='#99b982', navlab_no_diagnosis='#db8a92', navlab_agent='#087e8b')
    for ax, (budget, folder, summary, *_rest) in zip(axes, data):
        tests = load(folder / 'test_assessments.json')
        for method in summary['methods']:
            checkpoints = sorted({r['checkpoint'] for r in tests})
            def loss(a):
                return a['unsafe_cases'] * 1e9 + a['misses'] * 1e6 + a['cost']
            means = [statistics.fmean(loss(r['assessment']) for r in tests
                                     if r['method'] == method and r['checkpoint'] == c) for c in checkpoints]
            ax.plot(checkpoints, means, marker='o', label=method, color=colors[method],
                    linewidth=2.6 if method == 'navlab_agent' else 1.3)
        ax.set(title=f'{budget}-action matched budget', xlabel='Simulator experiment actions', ylabel='Held-out composite loss')
        if max(line.get_ydata().max() for line in ax.lines) > 1000:
            ax.set_yscale('symlog', linthresh=250)
        ax.grid(alpha=.2)
    axes[1].legend(fontsize=8)
    figure = ROOT / 'tools/navlab_experiment_comparison.png'
    fig.savefig(figure, dpi=170)
    plt.close(fig)
    lines += ['## 图与边界', '', '![六组配对实验](tools/navlab_experiment_comparison.png)', '',
        '经验检索影响实验选择，不等于证明其在所有任务有增益；消融结果、负收益和发布失败均保留。源学习与测试布局有限，区间条件于三个固定搜索种子。这里不是 ROS/Gazebo、实体机器人验证或通用 RSI。', '',
        '81项单元与回归测试通过。另有两个连续研究任务实际完成经验文件保存、加载和重新运行核对；单任务开发验证不作为独立部署批准。', '',
        '首轮实现曾因整数检查点键在 JSON 保存后变成字符串，导致预算大于等于10时的索引摘要不一致。修复保存格式、补回归测试后，按相同设置重跑；两档各160段实验决策、全部观测与测试结果均与原始记录完全一致，发布失败结论也未改变。原始源码及两组记录保留在 [归档](revisions/navlab_initial_serialization_issue.zip)，各结果目录含修正对照验证。', '',
        '[Agent 设计和运行命令](NAVLAB_AGENT.md) · [连续任务经验验证](navigation_2d/results/navlab_agent_continuation_v1_1/chain_verification.json)', '']
    (ROOT / 'NAVLAB_RESULTS.md').write_text('\n'.join(lines), encoding='utf-8')
    print('\n'.join(lines[:12]))


if __name__ == '__main__':
    main()
