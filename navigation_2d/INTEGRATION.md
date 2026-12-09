# 外部系统接入

适配器是同步 Python 对象。以任务配置文件路径构造 RobotAdapter。配置引用的地图、机器人模型及数据文件均相对于该配置文件解析。代码可从任何工作目录启动。无外部输入时，使用内置栅格场景。

~~~python
from pathlib import Path
from adapter import RobotAdapter

project = Path(__file__).resolve().parent
robot = RobotAdapter(project / 'scenarios' / 'adapter_demo.json')
robot.reset()
assert robot.navigate([3, 2])
assert robot.manipulate(dict(action='pick', object_id='box_1'))
assert robot.navigate([12, 6])
assert robot.manipulate(dict(action='place', object_id='box_1', destination=[12, 6]))
robot.reset()
assert robot.run()
result = robot.evaluate()
robot.export_result(project / 'results' / 'my_integration')
~~~

| 方法 | 接入约定 |
|---|---|
| reset() | 回到清单中的起点，重置任务、故障时序、种子和传感器状态，返回独立观测副本 |
| observe() | 返回估计坐标、任务库存及最后已知目标位置、最新色标、LiDAR、TF、持有物和停止标记。首次导航采样前 LiDAR、TF 为空 |
| navigate(goal, algorithm=None) | 整数 [x,y]，同步返回到达与否，超时或危险会设置终止原因。可选 astar 或 dijkstra |
| manipulate(task) | pick 或 place，附 object_id；place 还需配置中允许的 destination。布尔值表示本次原子操作是否成功 |
| recover(failure) | 故障恢复入口。支持 kidnap、odom_drift、localization_mismatch、lidar_dropout、lidar_blackout、tf_delay、tf_jump、tf_interrupt、pedestrian、path_blocked、unreachable。可恢复时返回 True，危险或重定位歧义时停止。等待类处理要求下一次导航重新检查观测。终止状态需显式 reset |
| evaluate() | 以当前状态计算结果。任务完成需满足巡检点、全部物体放置位置与返回点；最终报告应在 run() 或完整外部任务序列后读取 |
| export_result(directory) | 导出结果、原始观测、事件、轨迹、回放和完整解析后的配置，返回目录 |

**切换方式。** 清单可内联 map 和 robot，或指定 map_file、robot_file。机器人半径使用米；step_seconds、cell_size_m 用于标定单位。objects 定义类型、预期初始坐标及可选色标 rgb。faults 定义步数和注入参数。场景可指定 nav_goals 用于无物体的巡检。connectivity 默认 4，设为 8 开启斜向通行。八方向时可配置 shortcut_paths=true，允许局部直连；每段命令长度不超过 2.5 格，且在出发前检查圆形机器人膨胀范围内的墙体、路障和地图边界。示例见 scenarios/adapter_demo.json 和各结果目录的 map.json。

**文件数据源。** data_source.mode 为 simulation 时按地图生成数据；recorded 时从 data_source.file 接入逐步 LiDAR 与 TF，用于离线传感器回放和条件相同的任务复测。缺失步或文件结束触发安全停止。数据接入范围为 LiDAR 与 TF；底盘、物体和行人仍由二维环境演进。每步一个观测，步号从 1 开始，TF 平移单位为格，时间戳为仿真步索引。

~~~json
[{"step":1,"lidar":[12,0,6,0],"tf":{"timestamp":1,"translation":[0,0]}}]
~~~

未填写 scan_directions 时使用四向模式以兼容原有输入。四向数组依次为东、西、南、北方向的可见空格数。内置正常及搬运场景配置 scan_directions=8，在四向数组末尾依次增加东南、东北、西南、西北的可见空格数。每条有效帧的数组长度须与配置一致。空帧可用 null，TF 中断同样用 null。重放控制器的动作应与采集场景对齐。可直接使用已导出的 observations.json 作为输入文件，附加字段会被忽略。导出的 recorded 场景随附 sensor_input.json。

**错误处理。** 配置文件读取失败、重复物体 ID、无效地图或不支持的模型会抛出异常；目标不可达属于任务失败，详情写入事件日志。终止后导航、抓取和恢复均返回 False。外部调用者应检查布尔结果。接口兼容测试实际覆盖外部配置、观测副本、重置、终止后的拒绝动作、文件数据往返和文件耗尽，可用 verify.py 复跑。


**带噪定位。** 可声明 `scan_error_bound`（每束测距的最大整数格误差，0–4）和 `scan_confirmation_budget`（允许停车确认的有效帧数，至少 2，默认 6）。证据中的 scan_consensus 记录每帧候选数、窗口候选数与结论。误差上限需按数据源校准。确认窗口假设停车期间机器人没有再次被外力搬动。外部主动重定位请求会锁定动作直到下一次导航完成确认。

**大型赛道参数。** `use_goal_index` 启用发布的静态终点索引，网格与安全间隙的指纹必须匹配。临时障碍继续由搜索检测，外部自定义地图没有已发布条目时使用原有搜索。`inspect_unreachable` 启用不可达后的有限近距离探测流程，配合 `verify_costmap` 使用。`recognition_mode=vision` 使用仿真灰度像素识别。
