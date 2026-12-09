# 验收对照表

| 任务书条目 | 实现与可复查证据 |
|---|---|
| 一个综合项目 | start.bat 或 demo.py 启动同一机器人实例，搬运状态在导航、恢复及回程中连续 |
| 地图、模型、两个工作区域 | scenarios/indoor_map.json、compact_robot.json、baseline.json。东西取物区与放置区在 work_areas 和对象坐标中标明。patrol_west、patrol_east 使用不同布局 |
| 至少 3 个导航场景 | patrol_west、patrol_east、patrol_cross 为纯导航任务，各自到指定点后返回 |
| 至少 3 个操作场景 | normal 多物体搬运、grasp_retry 抓取重试、object_moved 更新目标、carry_detour 带货改道 |
| 成功与失败、种子和证据 | 固定矩阵含 17 个成功、10 个按指定原因终止的案例。verify.py 对两种规划器逐个执行，检验 JSON 索引、终态与轨迹，再重跑导出配置并对比全部证据 |
| 12 类导航与恢复能力 | FAULTS.md 按 12 类列出场景、输入变化、检测、恢复、终止与指标。TF 三种子型只计一类 |
| 移动操作闭环 | 三类近距色标识别、选择访问顺序、有限抓取重试、搬运事件和坐标跟随、放置、回家。测试包含色标不一致、目标超出可见范围及终止后拒绝动作 |
| 创新 B、C、D | 扫描匹配重定位、丢帧/黑屏策略、TF 与里程计诊断。kidnapped、odometry_drift、tf_* 与 dropout/blackout 均存实际观测 |
| 创新 E、F、H | 逐帧行人预测、同条件 A* 与 Dijkstra 比较、不可达原因分类和替代建议 |
| 创新 I | 输入顺序与最近目标比较，order_comparison.csv 列出耗时、路径、恢复及风险分 |
| 新场景复用经验 | experience_source、experience.json、with_memory、without_memory。来源巡检任务记录行人接近、恢复与绕行，目标任务在新地图读入较保守安全半径，日志和对照组显示首步停车决策变化 |
| 外部适配和离线自测 | adapter.py、INTEGRATION.md、scenarios/recorded_blackout.json。测试配置切换、录制数据往返、文件结束后安全停止及观测副本隔离 |
| 统一结果与规划器比较 | results/evaluation/REPORT.md、planner_comparison.csv、summary.csv；每次运行都有 result.json、轨迹、日志、回放和解析后的配置 |
| 操作演示及交付材料 | demo/ 下的浏览器截图；各案例 trajectory/replay.html；SUMMARY.md、README.md、测试源代码与运行记录 |

**演示顺序。** 打开 diagonal_carry 的回放，先播放第一段从 (1,1) 到 (3,2) 的斜线，再选择“首次抓取”和“异常处置”。橙色标记失效路线，下一帧显示改道。第 8、9 步停车等测距，第 10 步恢复；最后 3 件物体完成放置，底盘返回 (1,1)。四方向参考场景为 carry_detour。随后打开 with_memory 与 without_memory 的回放，对比首步决策。

**增强验收。** A–N 各项证据见 INNOVATIONS.md。十张复杂地图、六成功四失败见 results/evaluation/COMPLEX.md，100 个模拟几何类别及搬运证据见 results/evaluation/catalog。

**大型压力赛道。** results/evaluation/LARGE_TRACKS.md 增加十张面积十倍的赛道，保持六成功四安全失败。PRESSURE_TESTS.md 对应单格门误标反例、500 个独立索引更新与实际像素识别。
