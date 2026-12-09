# stella星 · 导航恢复与移动操作系统

**Resilient Navigation and Mobile Manipulation System**

二维综合仿真。机器人从起点出发进入工作区，处理路障、定位和传感器异常，识别目标并抓取、搬运、放置，最后返回指定位置。系统为各场景保存观测、控制轨迹、故障诊断和评测结果。

## 启动与验收

1. 解压整个压缩包，进入 navigation_2d 目录。可直接播放 [演示视频](demo/advanced_navigation.mp4)，或打开 [十张密障赛道回放](results/evaluation/large_index.html)。
2. 要运行项目，安装 Python 3.10 并将 Python 加入 PATH。开发与解包复验在 Windows 上使用 64 位 CPython 3.10.11。安装后新开终端，执行 python --version 确认版本。仿真、适配器和自动评测只使用 Python 标准库。
3. 双击 start.bat。默认运行一号密障连续 S 弯场景，包含临时封路、LiDAR 短时丢帧、三件货物搬运和返回。命令行运行 start.bat --scene 7 可查看 LiDAR 持续黑屏时的安全停止。
4. 双击 evaluate.bat 执行自动评测，生成 [规划器与场景报告](results/evaluation/REPORT.md)、[单元测试结果](results/evaluation/test_results.txt)和逐任务证据。需保留随包结果时，可在命令行运行 evaluate.bat --out results/my_evaluation。

~~~powershell
python demo.py --scene 1 --no-open
python run.py --scenario scenarios/baseline.json --planner dijkstra --output results/my_trial
python verify.py --out results/my_evaluation
~~~

## 任务书第 10 节交付清单

以下路径都相对于压缩包内的 navigation_2d 目录。

| 序号 | 材料 | 查看位置 |
|---:|---|---|
| 1 | 完整源码 | simulator.py、model.py、sensors.py、curves.py、adapter.py 等项目文件 |
| 2 | 项目说明 | [README.md](README.md) |
| 3 | 接口说明 | [INTEGRATION.md](INTEGRATION.md) |
| 4 | 软件、版本和安装 | 本文件的「启动与验收」及下文可选的演示录制说明 |
| 5 | 地图、机器人模型、场景与配置 | [scenarios/](scenarios/) 下的 indoor_map.json、compact_robot.json、baseline.json、complex/ 与 large/ |
| 6 | 一键启动 | [start.bat](start.bat) |
| 7 | 自动评测 | [evaluate.bat](evaluate.bat)、[verify.py](verify.py)、[evaluate.py](evaluate.py) |
| 8 | 适配器与兼容测试 | [adapter.py](adapter.py)、[tests/](tests/)、[内置接口自测](results/evaluation/integration_adapter_demo/result.json)、[录制输入安全停止](results/evaluation/integration_recorded_blackout/result.json) |
| 9 | 正常导航、故障导航、移动操作案例 | [正常巡检](results/evaluation/patrol_west/result.json)、[故障改道](results/evaluation/detour/result.json)、[搬运与返回](results/evaluation/large/large_01/result.json) |
| 10 | 十二类故障注入与恢复 | [FAULTS.md](FAULTS.md) |
| 11 | 结果、地图、观测、路径、操作轨迹与日志 | [一号赛道示例](results/evaluation/large/large_01/result.json)中的 evidence 字段逐件列出原始文件 |
| 12 | A* 与 Dijkstra 对比 | [评测报告](results/evaluation/REPORT.md)、[配对数据](results/evaluation/planner_comparison.csv) |
| 13 | 自动化测试代码与运行记录 | [tests/](tests/)、[测试结果](results/evaluation/test_results.txt)、[验收证据索引](results/evaluation/verification.json) |
| 14 | 截图与演示视频 | [demo/](demo/)、[MP4](demo/advanced_navigation.mp4)及各场景的离线轨迹回放 |
| 15 | 一页项目总结 | [SUMMARY.md](SUMMARY.md) |

任务书功能与证据的对应关系见 [TRACEABILITY.md](TRACEABILITY.md)。A–N 创新见 [INNOVATIONS.md](INNOVATIONS.md)。密障赛道和迭代对照见 [PRESSURE_TESTS.md](PRESSURE_TESTS.md)。

## 模型和计量

地图仍以栅格记录障碍物。默认四方向模式每步移动一格。演示场景使用八方向规划，并按底盘半径及额外 0.04 格检查捷径扫过的全部格子。规划支持角度并非 45 度整数倍的斜线。十张复杂图还对转角做切线圆弧，转角由路线求出，半径按可用间隙自适应，空间不足时以直线段和停车转向通过。控制器每段之间重新采样；仿真步长是控制周期约定。回放在相邻记录之间做沿已执行线段插值并平滑显示朝向。识别、抓取、重定位等离散事件可发生于同一仿真步。执行时间另外用单调时钟测量。

二维近距传感器支持色标、形状与多维几何观测。十张复杂图的三种货物使用同色形状分类，100 类目录由 10 种轮廓与 10 种剖面组合。接近目标时提前观察并缓存近期结果，到达时仍检查实际位置与夹具条件。夹具按接触位置、占用、可用物体和放置区约束切换状态。超出局部搜索范围、标签未知或连续抓取失败时终止。地面接触、行人测距和抓取验证均限于二维规则模型。

内置场景使用八向静态墙距定位，四向模式仍可用于旧数据。定位测距与短距占用探头分开建模。交付地图上已穷举全部不同起点和搬动终点，新模式在这组无噪声组合中均可重定位。更换地图、引入测距噪声或叠加故障时，仍可能出现相同或无法匹配的扫描。出现观测矛盾且无唯一候选时停车。里程计故障用格点偏置建模。定位原因根据指令预测、里程计估计、静态地图匹配判断，适用范围是这里的单故障模型。行人预测使用连续观测的一步恒速外推。

结果中的运行秒数为仿真秒。路径长度仅累计主动行驶距离。最小间隙从采样状态的底盘边缘到墙、临时路障、行人边缘计算；瞬移单列为故障事件。位置误差为最终位置到指定返回点的欧氏距离。风险分在 0～1 间，汇总墙距、缺帧、行人和接触记录；它用于同一口径下的比较。

随包视频和截图可以直接查看。重录时安装可选依赖 Playwright 1.64.1、imageio-ffmpeg 0.8.1，并使用本机 Microsoft Edge。

~~~powershell
python -m pip install playwright==1.64.1 imageio-ffmpeg==0.8.1
python capture_demo.py results/evaluation/large/large_01/trajectory/replay.html demo --video --film-speed 7
~~~

跨时段验收明细在 results/endurance_check.json。复算已有样本可执行 `python audit_endurance.py`。若另开新的五小时实验，执行 `python endurance.py --hours 5 --log results/new_endurance.jsonl`，日志路径须为新文件。

圆弧精确参数与采样结果在场景目录下的 trajectory/motion_geometry.json 和 trajectory/continuous_path.csv。地图中的立体障碍带形状与高度，导航按其二维保守占用轮廓计算。详见 results/evaluation/LARGE_TRACKS.md 和 INNOVATIONS.md。

## 带噪定位与复合故障复验

三号复杂图启用有噪测距和停车多帧确认。测距误差上限由场景校准配置，候选位置需同时满足确认窗口内的测距。定位不唯一、观测互相矛盾或确认超时会停止。TF 过期及 LiDAR 缺失会清空窗口。

新版对连续缺失长度与恢复所需的有效帧分别计数。无有效 TF 的测距不参与恢复确认，即使激光数据到了，也保持停车。对照和回放见 results/evaluation/recovery_upgrade/REPORT.md。

## 大型压力测试

十张加大图每张 5,100 格、24 类立体障碍。新增判断不可达后的主动探测，以及带遮挡的灰度仿真相机。完整结果、500 个通过门槛的路径索引增量、视觉测试和逐项追加候选记录见 PRESSURE_TESTS.md。
