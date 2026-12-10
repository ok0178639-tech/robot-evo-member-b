# Stella NavLab Agent

作者：stella星。

在已有二维导航模拟器与反馈搜索器上实现的实验研究 Agent。它接收固定目标：在保持安全、避免逐案例失败退化的前提下减少导航综合成本；读取实际仿真观测，自主选择假设、试验场景和下一项验证工具，按实验结果接受、否决或暂缓假设，并把正负经验保存到后续任务。

这是可运行的规则式 Agent，不需要模型 API 或账号。诊断规则、九种假设模板和探索算子由开发者预先编写；Agent 更新的是实验选择、经验统计与搜索分布。它不生成任意新算法，不理解任意自然语言目标，不自主改写代码或评价标准。

## 闭环做了什么

```mermaid
flowchart LR
  A[读取运行观测] --> B[诊断问题并检索正负经验]
  B --> C[选择假设与小范围试验场景]
  C --> D[运行模拟器]
  D --> E{小试有收益?}
  E -- 否 --> F[保留反例并重选实验]
  F --> B
  E -- 是 --> G[补齐其余开发场景]
  G --> H[独立开发验证]
  H --> I{安全且不退化?}
  I -- 否 --> F
  I -- 是 --> J[接受策略并保存经验]
  J --> B
```

- **问题诊断：**使用实际步数、移动步数、恢复次数、重规划次数、扩展节点数和失败原因。预期断流安全停止不当作任务失败，也不通过任务名称或故障配置猜答案。诊断是启发式优先级，不是因果证明。
- **假设管理：**每项假设有预测、观测依据、经验匹配、候选策略、分阶段证据及状态。状态包含 proposed、pilot_supported、coverage_supported、confirmed、rejected，以及预算耗尽的 inconclusive_budget_exhausted。
- **实验选择：**优先在三个最相关的开发案例加一个强制安全守卫上小试。有收益后，必须补齐另三个开发案例并重跑守卫，再通过四案例独立开发验证。失败直接转向别的假设；完成全部验证后才允许替换当前策略。
- **经验复用：**按观测特征检索近似上下文，综合已确认收益、被否决的假设和固定探索机会选择后续实验。保存搜索分布与假设经验，不直接复制源任务的最佳机器人参数。每个新任务从相同 INITIAL 策略开始。
- **预算与回退：**每个动作运行四次全新仿真；每个方法都有相同的11次初始观测预算。预算耗尽时丢弃尚未验证的候选。搜索空间与安全标准固定，最终发布另有不参与学习的测试门槛。

## 六组对照

|方法|诊断与假设|源任务搜索统计|源任务假设记忆|
|---|---|---|---|
|fixed_global|无，固定全局随机|无|无|
|adaptive_search|无，原反馈搜索器|无，目标内学习|无|
|learned_search|无，原反馈搜索器|有|无|
|navlab_no_memory|有|有|无，目标内仍积累经验|
|navlab_no_diagnosis|无上下文诊断优先级，仍使用模板与全局记忆|有|有，忽略上下文距离|
|navlab_agent|完整闭环|有|有，按上下文检索|

所有方法共用小试、补齐覆盖、独立开发验证的接受规则；固定方法轮换小试场景。源任务搜索统计来自同一批 Agent 实验，不额外给某个对照增加训练预算。去掉诊断的对照同时关闭了诊断排序、上下文距离及相关场景排序，因此是组合消融，不能把其差异归因给单个模块。

## 运行

在仓库根目录使用 Python 3.10 或兼容版本；正式实验环境记录在结果目录。实验与 Agent 只使用标准库。

```bash
python -m unittest discover -s navigation_2d/tests -v
python -m navigation_2d.navlab_agent benchmark --out navigation_2d/results/my_navlab_run --seed-base 117300 --budget 12 --repeats 3 --source-budget 18 --cycles 2
python -m navigation_2d.navlab_agent audit navigation_2d/results/my_navlab_run --negative-checks
```

只运行一个开发研究任务：

```bash
python -m navigation_2d.navlab_agent research --task navigation_2d/navlab_agent/example_development.json --experience-in navigation_2d/results/navlab_agent_v1_1_budget12/source_experience_bundle.json --out navigation_2d/results/my_research --budget 18
python -m navigation_2d.navlab_agent audit-research navigation_2d/results/my_research
```

继续积累经验时，把下一次 `--experience-in` 指向上一次生成的 `experience_bundle.json`，同时换一个开发任务和新的输出目录。不提供 `--experience-in` 则从空白经验开始。单任务 research 的开发验证不等于通过独立测试或获得部署许可。

任务 JSON 必须恰好包含 `design` 和 `validation` 两个数组，分别为7和4个案例。案例格式见示例：`case_id`、`expected_failure`、`config`。design 包含六个普通案例和一个预期安全停止守卫；validation 包含三个普通案例和一个守卫。守卫必须保持真实的断流场景，不能任意标记失败为预期。

## 文件与审计

- `manifest.json`：目标、安全合同、假设库、预算、预先固定的开发/测试场景和源码哈希。
- `episodes/*.json`：逐次诊断、匹配经验、场景选择、实际模拟器返回、假设状态及策略更新；每次返回绑定原始观测摘要。
- `source_experience_bundle.json`：由源任务实验生成的假设记忆与搜索统计，可用于后续开发任务。
- `test_assessments.json`：所有目标搜索完成之后才执行的测试结果，不反馈给 Agent。
- `accounting.json`、`agent_behavior.json`：实际仿真预算与闭环行为统计。
- `summary.json`、`REPORT.md`：六组结果、配对比较与固定发布决定。
- `demonstrations/`：预先指定子集的原始观测、路径和交互回放。
- `independent_replay_audit.json`、`negative_evidence_checks.json`：重新运行每次决策和仿真，并验证重算哈希后的伪造诊断、伪造成本和未验证策略都会被拒绝。

审计会从空白源任务记忆重建整条学习链，再核对目标任务，不把自报成功标志当证据。原有搜索实验与核心 Python 文件保持不变。

## 实验边界

公开研究任务中的设计和开发验证数据都属于可用于学习的开发数据；测试场景完全排除在 Agent 的输入接口之外。已查看过的测试结果不能作为未来版本的新测试。

预先固定比较12和24动作预算，每种方法在8个目标任务、3个固定搜索种子上运行；额外源训练为8个源任务、2轮、每轮18动作。完整 Agent 只有在最终零不安全/零契约失败，并且相对全局随机和复用源统计的搜索器均具有正的任务聚类区间下界时才通过发布门槛，否则保留全局随机回退。区间只重采样8个任务，条件于这3个种子，不代表所有搜索随机性。

这是有限、镜像与不同种子组合的二维仿真，不能据此声称真实机器人能力、开放世界泛化、通用自主科研或无限递归自我改进。最终结果见 [NAVLAB_RESULTS.md](NAVLAB_RESULTS.md)。
