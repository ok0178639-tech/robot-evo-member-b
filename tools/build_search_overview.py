"""Derive a transparent overview from frozen experiment records; no new trials."""
from pathlib import Path
import json
import statistics

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'navigation_2d' / 'results'


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def loss(a):
    return a['unsafe_cases'] * 1e9 + a['misses'] * 1e6 + a['cost']


def main():
    lines = ['# 搜索方法升级：实际结果与边界', '',
             '本页只汇总已保存的实验，不产生新样本。成本为固定加权指标：仿真步数 + 0.05 × 路长 + 0.002 × 规划扩展节点数，并附不安全/契约失败惩罚；它不是实际墙钟耗时。', '',
             '## 最终版本的配对结果', '',
             '|每任务候选预算|固定全局随机|固定混合|学习后继续更新|相对固定混合成本下降|相对全局随机|',
             '|---|---:|---:|---:|---:|---|']
    derived = {}
    for budget, name in [(8, 'search_method_improvement_v3'), (16, 'search_method_improvement_v3_budget16')]:
        folder = RESULTS / name
        s = read(folder / 'summary.json')
        audit = read(folder / 'independent_replay_audit.json')
        m = s['methods']
        learned, mixture, glob = [m[k]['mean_test_loss'] for k in ('learned_online', 'fixed_mixture', 'fixed_global')]
        difference = learned - glob
        lines.append(f'|{budget}|{glob:.6f}|{mixture:.6f}|{learned:.6f}|{100*(mixture-learned)/mixture:.2f}%|高 {difference:.6f}|')
        tests = read(folder / 'test_assessments.json')
        methods = list(m)
        curves = {method: [] for method in methods}
        paired_areas = {method: {} for method in methods}
        for method in methods:
            checkpoints = sorted({r['checkpoint'] for r in tests})
            for checkpoint in checkpoints:
                scores = [loss(r['assessment']) for r in tests if r['method'] == method and r['checkpoint'] == checkpoint]
                curves[method].append([checkpoint, statistics.fmean(scores)])
            grouped = {}
            for r in tests:
                if r['method'] == method:
                    grouped.setdefault((r['task_id'], r['seed']), []).append((r['checkpoint'], loss(r['assessment'])))
            for key, points in grouped.items():
                points.sort()
                area = sum((x1-x0)*(y0+y1)/2 for (x0,y0),(x1,y1) in zip(points,points[1:])) / budget
                paired_areas[method]['|'.join(map(str,key))] = area
        mean_areas = {method: statistics.fmean(values.values()) for method, values in paired_areas.items()}
        data = dict(curves=curves, normalized_trapezoid_test_curve_area=mean_areas,
                    area_is_posthoc_exploratory=True, paired_areas=paired_areas,
                    audit_replayed_simulator_runs=audit['replayed_simulator_runs'],
                    promotion=read(folder / 'promotion_decision.json'))
        derived[str(budget)] = data
        (folder / 'derived_curve_analysis.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    lines += ['', '两组中各方法均有32个配对搜索试验；学习后继续更新的方法在每组最终128次测试案例执行中，均无不安全案例、无任务契约失败。这包含预期安全停止案例，不能写成128次搬运均成功。', '',
              '**发布结论：未通过“最终成本同时优于两个固定基线”的严格门槛，默认回退固定混合方法。** 新方法对固定混合有明显的本批次收益，但最终均值略高于全局随机；不宣称已经全面优于随机搜索。', '',
              '## 搜索过程是否更快找到好策略', '',
              '以下直接列出搜索前预定检查点上的测试平均成本。参数始终只根据训练结果选择；测试曲线在所有搜索完成后计算。']
    for budget in (8,16):
        d=derived[str(budget)]
        curves=d['curves']
        lines += ['',f'### {budget}候选预算', '', '|已用候选数|固定全局随机|固定混合|学习后继续更新|', '|---|---:|---:|---:|']
        for i,(checkpoint,_) in enumerate(curves['fixed_global']):
            lines.append(f"|{checkpoint}|{curves['fixed_global'][i][1]:.6f}|{curves['fixed_mixture'][i][1]:.6f}|{curves['learned_online'][i][1]:.6f}|")
        areas=d['normalized_trapezoid_test_curve_area']
        lines += ['',f"使用全部检查点计算的归一化曲线面积：固定全局随机 {areas['fixed_global']:.6f}，固定混合 {areas['fixed_mixture']:.6f}，学习后继续更新 {areas['learned_online']:.6f}（越低越好）。",
                  '曲线面积是事后描述性分析，用于展示整个搜索过程；不用于改变原发布门槛，也不作为预先注册的确认性结论。']
    lines += ['', '## 保留开发失败记录', '', '|版本|预算|固定全局随机|固定混合|学习后继续更新|发布门槛|', '|---|---:|---:|---:|---:|---|']
    for version, budget, name in [('v1',16,'search_method_improvement_v1'),('v2',8,'search_method_improvement_v2'),('v2',16,'search_method_improvement_v2_budget16')]:
        s=read(RESULTS/name/'summary.json');m=s['methods']
        lines.append(f"|{version}|{budget}|{m['fixed_global']['mean_test_loss']:.6f}|{m['fixed_mixture']['mean_test_loss']:.6f}|{m['learned_online']['mean_test_loss']:.6f}|未通过|")
    lines += ['', '版本之间使用新的场景种子，不据此做不同版本间的直接因果效果比较。每个版本内部的五组对照保持相同目标任务与预算。冻结代码与未通过的报告均保留。', '',
              '## 证据与限制', '',
              '- 64项单元与回归测试通过；两个最终预算的逐候选决策与仿真结果均完成重放，原始状态/轨迹导出也经过核查。',
              '- 每个最终预算的三种伪造证据检查都被拒绝，包括篡改方法概率、伪造观测成本和放宽碰撞标准；测试同时重算文件哈希，证明检查不只依赖哈希或成功标志。',
              '- 目标任务有8个实例、4个搜索种子，场景属于有限二维仿真。报告中的自助区间仅重采样任务，条件于这4个搜索种子；不能据此声称覆盖全部搜索随机性或真实机器人泛化。',
              '- 8预算的源任务额外训练192个候选；16预算为384个。目标预算相同不等于包含预训练在内的总成本相同。',
              '- 第一版与第二版的算法改动由开发者完成；系统自主更新的是第三版中的搜索统计和提案分布。手工开发迭代不作为自主递归改写代码的证据。',
              '- 模拟器、候选算子库、搜索空间与验收规则未由搜索器修改。这是有边界的方法自适应，不是通用 RSI。', '',
              '[8预算完整报告](navigation_2d/results/search_method_improvement_v3/REPORT.md) · [16预算完整报告](navigation_2d/results/search_method_improvement_v3_budget16/REPORT.md)', '',
              '![搜索过程与算子分配](navigation_2d/results/search_method_improvement_v3/search_method_comparison.png)', '',
              '![学习得到的参数值采样分布](navigation_2d/results/search_method_improvement_v3/search_value_distributions.png)', '']
    (ROOT/'RESULTS.md').write_text('\n'.join(lines),encoding='utf-8')
    print(json.dumps({b:v['normalized_trapezoid_test_curve_area'] for b,v in derived.items()},indent=2))


if __name__ == '__main__':
    main()
