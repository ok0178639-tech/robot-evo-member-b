# 实验反馈驱动的搜索方法升级

作者：stella星。

本次新增的是有边界的搜索方法学习：程序在实际二维仿真中运行候选，依据实验收益更新搜索算子的使用概率、参数搜索优先级和参数值的提案分布。保存的模型包含这些搜索统计，不直接复制某个源任务的最优机器人策略；新任务均从共同初始参数开始。

## 改了什么

- `navigation_2d/adaptive_search.py`：全局采样、单维修改与局部修改三个搜索算子；根据当前已接受策略的路线模式分别学习算子分配，并学习优先修改哪些参数。所有算子保留探索概率。维度贡献只从单参数对照中学习，避免把一次多参数成功错误归因给所有参数。
- 参数值采样依据安全、完成情况和相对当前策略的实验成本更新。多参数结果在这里提供统计关联，用于提出候选，不被解释为每个参数的独立因果贡献。
- `navigation_2d/search_benchmark.py`：构造源任务与新任务，实际运行模拟器，记录每次提案、观测摘要、接受决定、奖励和模型变化，再进行事后测试。
- `navigation_2d/audit_search_benchmark.py`：从保存的初始状态重建搜索决策，重新运行所有候选和测试配置，核对原始观测摘要、指标、方法状态以及发布决定。
- `navigation_2d/tests/test_adaptive_search.py`：覆盖学习行为、冻结对照、安全拒绝、逐案例退化、模型恢复和数据隔离。

搜索域包含路线模式、访问顺序、占用前视、路线缓存、恢复扫描帧数、代价地图复核票数、夹取重试次数和扫描确认预算。扫描确认预算不低于原有六帧基线；碰撞上限、传感器有效性、停止后禁动规则和评分公式不能作为候选参数修改。

## 实验比较

| 方法 | 作用 |
| --- | --- |
| `fixed_global` | 固定全局随机采样。 |
| `fixed_mixture` | 使用相同的三个算子和均匀维度优先级，但不学习。 |
| `adaptive_scratch` | 在新任务内从空白方法统计开始，根据实验反馈更新。 |
| `learned_frozen` | 复用源任务学到的方法统计，在新任务中冻结更新。 |
| `learned_online` | 复用源任务方法，再根据新任务实验继续更新。 |

最终版本预先指定两组预算：主要验证小预算下的搜索效率，每个新任务8个候选；补充对照使用16个候选，检查收益是否随预算变化。两组都使用8个源任务、3轮方法学习，以及8个新任务、4个配对搜索种子。每组内五种方法预算相同；重复提案也计入预算，不用缓存跳过实验。额外源任务训练成本单独记录。

每个候选执行同样数量的训练案例。源任务预训练是额外成本，结果中单独列出。每个新任务还包含不参加搜索的测试场景；测试仅在全部目标任务的搜索决策写完后读取。测试场景用于比较和最终发布检查，不向搜索器提供反馈。

## 固定验收规则

首先检查碰撞、无有效观测时的移动、停止后的移动和错误重定位。存在不安全案例的候选不能保留；已经通过的训练案例不能退化为失败。之后才比较任务契约失败惩罚与步数、路长和规划扩展量构成的固定成本。提前失败不会因为运行较短而获得奖励。

发布检查要求学习后继续更新的方法相对两个固定基线均无逐案例安全或失败退化，并有正的平均测试收益；不满足时保留固定混合方法。结果报告同时给出胜/平/负和按任务聚类的区间，不把平均收益表述为每个任务都更好。

## 运行与复核

只需 Python 3.10 或兼容版本，实验核心不依赖第三方库。在仓库根目录运行：

```bash
python -m unittest discover -s navigation_2d/tests -v
python navigation_2d/search_benchmark.py --out navigation_2d/results/my_search_run --seed-base 95300 --cycles 3 --budget 8 --repeats 4
python navigation_2d/audit_search_benchmark.py navigation_2d/results/my_search_run --negative-checks
```

输出目录必须不存在，程序拒绝覆盖已有实验。再次训练可以用新的源任务种子和已保存的方法模型：

```bash
python navigation_2d/search_benchmark.py --out navigation_2d/results/my_next_search_run --seed-base 84100 --model-in navigation_2d/results/my_search_run/learned_search_model.json
```

第二条命令是继续实验的入口，不表示已完成该轮。后续版本应使用新的测试场景；已看过的测试结果不能继续当成未见数据。

## 正式结果

见 [最终版正式实验报告](navigation_2d/results/search_method_improvement_v3/REPORT.md)、[机器可读汇总](navigation_2d/results/search_method_improvement_v3/summary.json) 和 [逐条复跑审计](navigation_2d/results/search_method_improvement_v3/independent_replay_audit.json)。报告目录同时保存运行清单、初始/学习后方法模型、逐候选记录、测试记录和实际轨迹回放。

16候选预算的补充对照位于 `navigation_2d/results/search_method_improvement_v3_budget16/`。两个预算的报告都保留，不能只引用表现更好的一组来声称全预算优势。

开发过程保留：第一版优于固定混合方法，但平均测试损失略高于全局随机；第二版在两组预算下也未同时优于两个基线。它们均未通过发布门槛。原始结果在 `navigation_2d/results/search_method_improvement_v1/`、`search_method_improvement_v2/` 和 `search_method_improvement_v2_budget16/`；对应冻结实现位于 `revisions/search_v1/navigation_2d/`、`revisions/search_v2/navigation_2d/`。最终版新增实验质量驱动的参数值提案分布，用新的测试种子进行验证；没有修改前两版的结果或把旧测试集重新当作未见数据。

## 范围

这里验证的是预定义算子库与参数空间内，搜索方法配置可以由实验反馈自动更新，并在新任务中复用和接受对照验证。它没有自主生成源代码、改变模拟器或降低评价标准。改善搜索分配和提案分布不等于已经实现通用或无限递归自我改进；效果仅适用于记录中的有限二维任务。正式运行的 Python 与系统版本保存在各报告目录的 `environment.json`；逐字重放应优先使用该版本。
