# A–N 创新点与实测证据

表中路径相对于 results/evaluation。场景目录含输入地图、原始观测、日志、结果与离线回放。

| 项目 | 实现 | 验收证据 |
|---|---|---|
| A 运行时失败预测 | 用定位一致性、近期传感器有效率、路径偏差、障碍距离和历史失败比例计算风险，达到门槛时提前暂停 | innovations/runtime_warning，第一步先预警和停车 |
| B 搬动后重定位 | 对照地图匹配八向距离，观测不能唯一匹配时安全停止，记录纠正前后误差 | kidnapped、former_scan_alias、ambiguous |
| C 丢帧与黑屏 | 短时缺失停车等待，恢复有效数据后继续，持续缺失锁定终态 | dropout、blackout，complex/complex_01、complex/complex_07 |
| D TF 与里程计异常 | 区分过期、跳变、缺包及编码器漂移，保留原始传感器读数与恢复动作 | tf_delay、tf_jump、tf_interrupt、odometry_drift |
| E 行人预测与急停 | 连续观测估计行人速度，结合预测位置、危险半径与底盘扫掠区域停车 | moving_person、persistent_person、complex/complex_05 |
| F 双规划器对比 | 同起终点与场景比较 A*、Dijkstra，同口径统计成功率、耗时、路长、间隙和恢复次数 | REPORT.md、planner_comparison.csv |
| G 代价地图清理 | 周围占用探头复核疑似障碍，确认空闲后移除并让规划更新 | complex/complex_04 中的 costmap_cleaned 与 costmap_probe |
| H 安全判定目标不可达 | 区分越界、占用、断连与安全间隙不足，停止重试并给出替代建议 | bad_goal、outside、route_sealed、innovations/narrow_passage |
| I 自主多目标顺序 | 支持输入顺序、最近目标及按可行路线成本选下一个目标 | order_comparison.csv、fault_iterations/mobile_iterations.csv |
| J 跨任务经验迁移 | 从巡检记录迁移安全半径、等待连续有效测距和前向重规划检查到新地图搬运 | innovations/navigation_experience、memory_control、memory_reused、memory_comparison.json |
| K 多记忆系统 | 保存并使用空间、时间、故障语义、任务情景四类记录 | innovations/multi_memory.json 与 memory_reused 的 memory_applied |
| L Skill 增量管理 | 导航、重定位、急停、重规划、抓取、放置和安全返回分别注册，新增状态检查 Skill 后跑旧任务回归 | innovations/skill_regression.json，四个旧任务事件和指标一致 |
| M 困难场景生成 | 用历史失败构造确定性扰动，分别改变障碍速度、传感器噪声、阻断位置、控制延迟和目标位置 | innovations/difficulty_generation.json 及 generated_* 场景 |
| N 策略发布与回滚 | 经过固定、随机、极端及安全指标门槛后替换当前策略。拒绝的候选保留上一版并写出决定 | innovations/policy_release.json。已验证圆弧策略被加载并再次执行 |

## 候选迭代如何计数

导航与恢复 12 项、移动操作 8 项、创新 14 项，各实际运行 100 轮。CSV 保存候选参数、是否保留、诊断或恢复延迟、控制周期和路长。带来的变化必须达到显著门槛并通过安全检查才记为升级。漏检或错分的减少按实际样本计。时间改善至少一个控制周期。路长改善同时达到 0.5 米和原路径的 5%。Skill 与生成器按实际功能覆盖及回归结果核查。同分、未达门槛及失败候选均保留记录，不计入升级数。

三个组的明细均位于 results/evaluation/fault_iterations，导航看 summary.json，移动操作看 mobile_summary.json，创新看 innovation_summary.json。各组候选在相应固定验证场景中筛选，保留参数可用于比较，不把各组获选参数自动混成一个全局配置。

## 识别范围

100 类由 10 种平面轮廓与 10 种立体剖面组合。分类器使用模拟轮廓、比例及高度等 8 项几何观测。各类附相同目标颜色时仍可区分。模板识别的适用范围为该虚拟几何目录。证据在 results/evaluation/catalog，含带噪数据、目录外拒识、参考分类器性能对照，以及 10 批完整搬运记录。


**后续实测升级。** B 的多帧定位与 C、D 的复合传感器恢复新增了独立留出验证，见 results/evaluation/recovery_upgrade/REPORT.md。它与本文件中 3,400 轮候选的统计分别记录。
