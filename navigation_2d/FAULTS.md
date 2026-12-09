# 故障注入与恢复的验收方法

每一行都可在 results/evaluation 下找到同名目录。map.json 是可重新运行的输入；observations.json 保存传感器采样，logs/execution.json 保存注入、诊断、动作和终态；trajectory/timeline.json 将动作与当时的底盘、持有物、行人及路障位置对应。TF 的三个子型合计一类，下表含九类，后附三类。

| 故障与复现案例 | 注入及检测依据 | 恢复与安全边界 | 可核对的量化证据 |
|---|---|---|---|
| ① 机器人被搬动，kidnapped / former_scan_alias / ambiguous | 第 1 步改变底盘实际位置，轮式估计与指令预测仍一致，墙距与预期不符。在地图上枚举扫描候选 | 唯一匹配才重定位并重新规划；多个候选停车 | kidnapped 的 result.metrics.relocations 记录误差从约 8.25 m 到 0；former_scan_alias 由 3 m 到 0；四向兼容的 ambiguous 第 1 步停止 |
| ② LiDAR 间歇丢帧，dropout | 第 2 步开始连续两帧返回 null；记录 sensor_missing 与连续帧数 | 首帧即停止移动，第一帧有效扫描到达后恢复；连续缺失达阈值转持续黑屏 | 第 2、3 步等待，耗时 70 仿真秒，正常任务 68 秒 |
| ③ LiDAR 持续黑屏，blackout | 第 2 步起连续无测距，连续 3 帧达到阈值 | 锁定 safe_stop；终止后拒绝导航、操作及普通恢复 | 第 4 步终止；比较轨迹与观测能看到等待期间位置保持不变 |
| ④ 里程计漂移，odometry_drift | 注入累计里程计偏置 2 格，和指令预测不符。扫描唯一匹配指令预测点 | 用扫描纠正估计；歧义停止，多源同时异常只能报告位姿不一致 | 单故障场景误差从 2 m 到 0；日志中记录扫描、预测坐标与诊断 cause |
| ⑤ TF 异常，tf_delay / tf_jump / tf_interrupt / tf_persistent | 分别制造过期时间戳、突变平移、缺包。新鲜度容忍 1 步，平移变化阈值为曼哈顿距离 2 格 | 前两类停车等待有效变换，中断立即终止；连续延迟耗尽步数预算后保留延迟原因 | 短时延迟或跳变多用 2 步；中断第 1 步停，持续延迟场景第 12 步停 |
| ⑥ 行人，moving_person / persistent_person | 注入格点行人轨迹，根据连续两帧观测预测下一步，检查进入安全半径或占据下一格 | 紧急停车，危险解除恢复；持续占用在预算内安全结束 | moving_person 对 (3,1) 预测 (2,1)，日志记录最小预测距离；persistent_person 第 12 步结束 |
| ⑦ 全局路径被阻断，detour / route_sealed / carry_detour | 在下一格或后续路线上增加路障，前向占用探头返回 occupied=true | 写入已知路障集合，清除失效路线并重规划；无连通路径时终止 | detour 重规划 1 次，route_sealed 发现 2 个封堵点后给出 no_connected_route |
| ⑧ 目标不可达，bad_goal / outside / route_sealed | 目标在墙内、地图外或被路障隔断。检查有效范围、占用与图连通性 | 终止当前目标，建议换为可达空闲工作点；停止下发移动 | goal_diagnostic 对应 occupied_goal、outside_map、no_connected_route，分别可与地图复核 |
| ⑨ 接触阳性，contact | 第 1 步将临时障碍置于当前底盘单元，占用重叠触发接触检测 | 立即停车，锁定终态；移动前已探测到的前方障碍使用绕行逻辑 | collision_count=1、path_length_m=0、终止原因 obstacle_contact |

诊断使用当前传感器与地图状态；注入的事件名称只用于实验日志。对称位置可能产生完全相同的四束扫描，未出现观测分歧时仍存在搬动漏检。地图匹配后的误差仅由仿真评测端读取真值统计。运行时的观测模型、阈值和范围见 README。

操作异常另行验证。grasp_retry 第一次夹取无效、重试后成功；grasp_exhausted 连续 3 次失败后停止；object_moved 到达原位置后重新观察到标签，更新目标并重规划。carry_detour 验证持有箱子时遇到路障及测距丢帧，两个恢复动作均保留夹具状态。


**定位辨识度实测。** 两种测距模式均对原地图 87 个空格的 7,482 个有序搬动组合逐一运行诊断。四向对照组中 7,224 次重定位，252 次因歧义停车，6 次因前后读数相同而漏检。内置八向方案在同一组条件下 7,482 次全部重定位。分别见 results/localization_study/four_beam_reference 与 results/localization_study。此结果覆盖给定地图、朝向固定、无噪声的搬动采样。里程计补充试验每步累积 0.2 格误差，连续 5 步；第 3 步达到栅格判定阈值，唯一匹配后误差归零。

## 补充故障

- **代价地图污染。** complex/complex_04 注入虚假占用，周围探头记录清除证据并触发局部重建。存在真实障碍的单元保持阻挡。
- **粒子退化。** innovations/particle_reseed 采用 AMCL 式二维粒子状态模型。人为集中权重，以有效粒子数触发八向观测重新撒粒子，记录退化与恢复后的数值。观测歧义时安全停车。
- **狭窄通道。** innovations/narrow_passage 的底盘加安全间隙后无法穿过窄道。中心线可达、带底盘规划失败时识别该原因，建议改用可达工作区；安全终止且移动步数为 0。

**带噪场景。** 多帧确认模式下，定位只能在候选唯一时恢复，两个不同观测的候选集合无交集时因 localization_inconsistent 安全停止，候选无法消除且耗尽预算时因 localization_ambiguous 停止。
