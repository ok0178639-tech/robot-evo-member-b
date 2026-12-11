# 导航恢复与移动操作系统

**作者：stella星**

我开发的纯 Python 二维机器人仿真项目，包含导航、动态避障、目标识别、抓取搬运、放置与返回，以及定位和传感器异常下的恢复与安全停止。项目曾以团队成员 B 的交付包形式整理，本仓库统一使用作者 stella星 的署名。

## 项目特点

- A* 与 Dijkstra 路径规划、圆弧转弯和路线回放。
- 激光与定位异常检测、多帧重定位、安全停止和恢复策略。
- 二维相机观测、目标分类，以及带位置和状态约束的抓取、搬运与放置。
- 可配置场景、同步 Python 适配器、自动评测和逐任务运行记录。

核心仿真、适配器与自动评测使用 Python 标准库，不依赖 ROS 或 Gazebo。视觉、抓取与碰撞的含义以随包二维模型为准。

## 当前发布：NavLab v2（6动作配置）

新增独立实验方向：**[SafeNavLab：安全自我改进 Agent](safe_improvement/README.md)**。将 NavLab 搜索、LiDAR 安全门与定位恢复项目接入 ROS 2 Jazzy / Gazebo，验证工具越权拦截、故障停止恢复和独立原始状态审计。既有二维版本及其冻结证据保持独立；新方向的实测结果见对应实验报告。

本轮实际仿真 10/10 次任务成功，120 个实时越权请求被拒绝；性能对照慢约 1.14%，严格推广门槛未通过，保留回退。[实测报告](safe_improvement/RESULTS.md) · [两页项目简报 PDF](output/pdf/SafeNavLab_Project_Report.pdf)。

修复诊断成本量纲、跨策略状态错误复用和无效实验记分，并增加所有对照均可选择的整趟搬运顺序与观测/里程计融合策略。固定6、12、24动作预算后，6动作配置通过候选筛选和另一批新场景独立确认；原门槛不变，并额外通过“优于关闭诊断”检查。

独立确认中，相对关闭诊断的综合成本降低约 **31.2%**，双方最终均无不安全案例或任务契约失败，配对区间下界大于零。92项测试通过，旧场景96次测试无不安全或失败。**只发布6动作配置**，12与24动作配置未过严格门槛；不宣称所有模块、预算或真实机器人都有收益。

[v2设计与边界](NAVLAB_V2.md) · [完整结果与独立确认](NAVLAB_V2_RESULTS.md)

```bash
python tools/run_navlab_release.py --check
python tools/run_navlab_release.py --task navigation_2d/navlab_agent_v2/example_development.json --out navigation_2d/results/my_released_research
python -m navigation_2d.navlab_agent_v2 audit-research navigation_2d/results/my_released_research
```

## 首版：Stella NavLab 实验研究 Agent（历史结果）

在反馈搜索器之上增加问题诊断、假设管理、实验选择和跨任务经验复用。Agent 根据实际仿真观测安排下一项实验：先运行诊断小试，再补齐开发场景覆盖，最后通过独立开发验证才接受策略。正负经验均保存，未完成验证的候选不能替换当前策略。

这是具有固定假设库与工具接口的规则式 Agent，运行不需要模型 API。诊断与控制框架由开发者编写，Agent 自主更新搜索分配与实验经验；不把它描述为自主改写代码或通用 RSI。

[Agent 设计与运行方法](NAVLAB_AGENT.md) · [六组对照与实际结果](NAVLAB_RESULTS.md)

两档实测中，完整 Agent 相对全局随机的最终综合成本分别降低约17.1%和2.6%，但相对复用源统计的搜索器优势尚不充分，去掉诊断的对照均值反而更好。因此保留回退，完整报告同时公开消融结果与未通过的发布决定。

```bash
python -m navigation_2d.navlab_agent research --task navigation_2d/navlab_agent/example_development.json --out navigation_2d/results/my_research --budget 18
python -m navigation_2d.navlab_agent audit-research navigation_2d/results/my_research
```

## 新增：根据实验反馈改进搜索方法

最新源码位于 [`navigation_2d/`](navigation_2d/)。搜索器根据实际仿真收益更新搜索算子分配、参数搜索优先级和参数值提案分布，并将学到的方法保存、迁移到新任务后继续更新。候选算子库、搜索域和安全验收规则保持固定。

- 采用全局随机、固定混合、从零学习、学习后冻结、学习后继续更新五组对照。
- 每个新任务使用相同初始机器人策略，相同候选预算；额外源任务训练成本单独报告。
- 用不参加搜索的场景检查结果，逐条重放搜索决策、仿真观测和轨迹，并测试伪造证据是否会被拒绝。
- 保留未通过发布门槛的前两版结果，最终版同时报告8候选和16候选预算。

[升级说明与复跑命令](SEARCH_METHOD_UPGRADE.md) · [8候选正式结果](navigation_2d/results/search_method_improvement_v3/REPORT.md) · [16候选补充对照](navigation_2d/results/search_method_improvement_v3_budget16/REPORT.md)

**实测结论：** 在这组有限任务中，学习方法相对固定混合搜索的最终综合测试成本降低约24.2%（8候选）和3.0%（16候选），并更早找到低成本策略；最终成本未全面超过全局随机基线，严格发布门槛未通过，默认保留回退。额外源任务训练成本另计。[完整结果、所有开发版本与限制](RESULTS.md)

![搜索过程与方法变化](navigation_2d/results/search_method_improvement_v3/search_method_comparison.png)

这属于有边界的、反馈驱动的搜索方法自适应；不把它称为已经实现通用或无限递归自我改进。

## 下载与运行

使用仓库右上方 **Code → Download ZIP** 下载当前完整源码，或克隆本仓库。安装 Python 3.10 或兼容版本后，在仓库根目录运行升级测试与新实验：

```bash
python -m unittest discover -s navigation_2d/tests -v
python navigation_2d/search_benchmark.py --out navigation_2d/results/my_search_run --seed-base 95300 --cycles 3 --budget 8 --repeats 4
python navigation_2d/audit_search_benchmark.py navigation_2d/results/my_search_run --negative-checks
```

查看已有实验无需重新训练：打开 [`RESULTS.md`](RESULTS.md)，或打开报告目录中 `demonstrations/` 下的 HTML 轨迹回放。逐字重放使用正式记录中的 Python 3.11.9。

原有演示仍可运行，进入 `navigation_2d` 后执行：

```bash
python demo.py --scene 1 --no-open
python verify.py --out results/my_evaluation
```

Windows 下也可以双击 `start.bat` 运行演示，或使用 `evaluate.bat` 进行评测。
压缩包中的 `README.md`、`SUMMARY.md`、`INTEGRATION.md` 与 `FAULTS.md` 分别说明项目、交付摘要、接口和故障处理。

[历史交付包](member_B_navigation_mobile_operation.zip) 保留原有实验与演示，不含此次搜索方法升级；文件名沿用原交付名称，便于已有链接继续使用。升级源码、方法模型和新实验记录以当前仓库为准。

## 文件完整性

`AUTHORSHIP_UPDATE.json` 记录历史交付包的署名修订和压缩包 SHA-256；该修订没有改变旧实验的算法或观测。新增搜索方法的源码、真实运行结果与复跑审计独立保存在源码目录及升级报告中，不覆盖历史结果。
