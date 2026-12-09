# 导航恢复与移动操作系统

**作者：stella星**

我开发的纯 Python 二维机器人仿真项目，包含导航、动态避障、目标识别、抓取搬运、放置与返回，以及定位和传感器异常下的恢复与安全停止。项目曾以团队成员 B 的交付包形式整理，本仓库统一使用作者 stella星 的署名。

## 项目特点

- A* 与 Dijkstra 路径规划、圆弧转弯和路线回放。
- 激光与定位异常检测、多帧重定位、安全停止和恢复策略。
- 二维相机观测、目标分类，以及带位置和状态约束的抓取、搬运与放置。
- 可配置场景、同步 Python 适配器、自动评测和逐任务运行记录。

核心仿真、适配器与自动评测使用 Python 标准库，不依赖 ROS 或 Gazebo。视觉、抓取与碰撞的含义以随包二维模型为准。

## 下载与运行

下载 [完整项目包](member_B_navigation_mobile_operation.zip)，解压后进入 `navigation_2d`。
安装 Python 3.10 或兼容版本后，可以运行：

```bash
python demo.py --scene 1 --no-open
python verify.py --out results/my_evaluation
```

Windows 下也可以双击 `start.bat` 运行演示，或使用 `evaluate.bat` 进行评测。
压缩包中的 `README.md`、`SUMMARY.md`、`INTEGRATION.md` 与 `FAULTS.md` 分别说明项目、交付摘要、接口和故障处理。

项目包文件名沿用原交付名称，便于已有链接继续使用；包内说明文档和回放页面已统一署名。

## 文件完整性

`AUTHORSHIP_UPDATE.json` 记录本次署名修改和压缩包 SHA-256。修改范围为文档标题、回放页面标题，以及受影响文件在既有证据索引中的校验值；算法、原始观测、轨迹与结果数据保持原样。本次没有重新执行仿真实验。
