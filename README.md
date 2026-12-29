# 室内无人机自主飞行系统

我们从机体装配、传感器安装和飞控接线开始，搭建了一套面向室内识别与投递任务的无人机。系统在无 GNSS 条件下工作。Jetson Orin Nano Super 运行 ROS 2，负责视觉定位、建图、路径规划和任务决策。PX4 融合外部视觉与机载传感器数据，执行飞行控制。

本仓库保存了机载软件、配置、测试和联调记录。当前开发重点是让无人机在起飞后沿固定航向前进 2.5 m，避开障碍物，返回起点，利用下视相机对准 H 标志后交给 PX4 降落。

## 验证进展

| 环节 | 仓库记录 | 验证范围 |
| --- | --- | --- |
| 基础起降 | [实飞记录](robocup_nav/EV_BENCH_SUMMARY.md#1-已成功的飞行配置)记载了约 1.1 m 起飞、悬停 5 s 和降落 | 当时的空载起降配置，未覆盖水平避障和投递 |
| 外部视觉融合 | [同一静止窗口](robocup_nav/systemd/BOOT_STATUS.md)发送 1,316 条外部视觉消息，得到 1,309 对时间戳匹配样本，位置、高度和航向融合标志连续观测到 43.302 s | 验证该时段的通信和融合状态，未测动态定位精度 |
| 避障往返与 H 对准 | [规划回放与控制交接](robocup_nav/TASK_HANDOFF.md)分别验证了 A* 与人工势场组合、隔离 DDS 环境下的任务切换 | 两组测试使用不同输入，完整航线仍待实飞验证 |
| 识别与投递 | [比赛状态机](robocup_nav/scripts/competition_mission.py)支持目标筛选、单次释放请求、反馈确认和返航 | 合成输入回放，尚未闭合真实识别、投放机构和飞行链路 |

## 系统如何工作

```mermaid
flowchart TD
    IR["D435i 双目红外"] --> VO["cuVSLAM 视觉里程计"]
    VO --> EV["固定局部 FRD 位姿、时间与质量检查"]
    EV --> EKF["PX4 EKF2"]
    IMU["飞控 IMU 与气压计"] --> EKF
    VO --> MAP["nvblox 三维重建与巡航高度切片"]
    DEP["D435i 深度"] --> MAP
    MAP --> PLAN["Nav2 NavFn A*"]
    PLAN --> APF["路径前视与局部避障"]
    SCAN["RPLIDAR A2M8 平面扫描"] --> APF
    APF --> SUP["任务监督与制动空间检查"]
    MAP --> SUP
    DOWN["下视相机 H 标志检测与地面投影"] --> SUP
    EKF --> SUP
    SUP -->|"通过许可与运行检查后"| PX["PX4 Offboard 与自动降落"]
```

**定位。** [感知启动文件](robocup_nav/launch/perception.launch.py)默认使用双目视觉里程计。D435i 的 IMU 可同时采集，但默认不参与 cuVSLAM 融合。位姿以机体为参考点，[视觉适配器](robocup_nav/scripts/ev_odometry.py)保留视觉高度，不用测距值替换 Z，也不向 EKF2 提供视觉速度。

**导航。** [任务规划入口](robocup_nav/launch/task_navigation.launch.py)利用深度地图规划水平路径，二维雷达提供局部避障信息。[路径引导器](robocup_nav/legacy_apf_shadow/path_guidance.hpp)沿路径推进，只保留局部控制器的横向修正。每次采用速度前还要检查机体包络、定位余量、延迟和刹停距离。未知区域按不可通行处理。

**返航与降落。** [往返任务](robocup_nav/scripts/roundtrip_flight_test.py)以空载落地时的飞控中心为高度基准，离地 0.14 m 到巡航 1.00 m 对应相对爬升 0.86 m。去程和返程使用不同的目标 ID。返航稳定后，[下视投影](robocup_nav/scripts/landing_projection.py)将 H 中心像素换算为水平偏差。满足对准条件后，[任务控制器](robocup_nav/scripts/task_flight_controller.py)请求 PX4 自动降落，下降阶段不持续做视觉纠偏。

## 先离线复现任务决策

在仓库根目录使用 Python 3.10 或更高版本。以下命令只运行 Python 逻辑，不需要 ROS、相机或飞控。

```bash
python3 robocup_nav/scripts/competition_replay.py --demo nominal
python3 robocup_nav/scripts/competition_replay.py --demo release-timeout
python3 -m unittest discover -s robocup_nav/tests -p "test_competition_mission.py"
```

比较两次输出中的 `final_state`、`confirmed_releases` 和 `uncertain_slots`。正常场景有三次确认。超时场景将第一个槽位记为不确定并返航，两次都可能以 `DONE` 结束。这里的完成指状态机观察到落地和上锁，投放结果由确认记录单独给出。

## 源码导读

| 目录 | 从哪里读起 |
| --- | --- |
| [robocup_nav](robocup_nav/) | 从 [任务输入](robocup_nav/scripts/task_scene_input.py)、[飞行监督器](robocup_nav/scripts/flight_supervisor.py)和[输出检查](robocup_nav/scripts/task_dispatch_contract.py)追踪一次控制周期。[测试目录](robocup_nav/tests/)包含纯逻辑测试、故障注入、回放和隔离通信测试 |
| [src/uav_task](src/uav_task/) | 早期航点、避障、视觉伺服、圆靶识别、二维码与舵机节点。当前往返任务复用了其中的 [C++ 人工势场控制器](src/uav_task/src/velocity_apf_controller.cpp) |
| [src/px4_interface](src/px4_interface/) | C++ 飞控网关、状态缓存、消息转换与早期视觉桥。旧桥和当前视觉适配器的坐标、高度及时间处理不同 |
| [src/uav_tui_dashboard](src/uav_tui_dashboard/) | 终端状态监视，可使用 ROS 数据源或模拟数据源 |
| [isaac_vio_debug](isaac_vio_debug/)、[scripts](scripts/)、[launch](launch/)、[archive](archive/) | 相机与里程计诊断、历史启动脚本、RTAB-Map 和 T265 等早期方案 |
| [src/third_party](src/third_party/)、[src/realsense-ros](src/realsense-ros/)、[third_party](third_party/)、[robocup_nav/vendor](robocup_nav/vendor/) | PX4、消息定义、传感器驱动、Isaac ROS 和 nvblox 等依赖，许可见各子目录 |

## 运行环境与复现边界

机载环境采用 Ubuntu 22.04、ROS 2 Humble、Isaac ROS 容器和 PX4 1.16.2。感知进程与飞控通信进程分域运行。部署还依赖匹配的消息定义、设备映射、相机标定、DDS 配置和现场参数。仓库内 PX4 源码与[实机记录](robocup_nav/TASK_HANDOFF.md)中的固件提交不同。

本仓库是源码快照。[来源清单](SOURCE_REPOSITORIES.json)记录了部分上游版本，本地改动随快照保留。[上传说明](UPLOAD_NOTES.md)列出了未包含的构建产物、实机日志、录像和地图。部分第三方二进制和测试数据由 Git LFS 管理。

> **实机注意事项**  
> [平台配置](robocup_nav/config/platform.yaml)中的 `live_flight_enabled` 已设为 `true`。部分历史脚本能直接向飞控或执行机构发送指令。当前往返任务另有[一次性许可和证据检查](robocup_nav/scripts/task_flight_release.py)。阅读或离线验证时请使用上面的离线示例，保持预览话题与飞控输入隔离。
