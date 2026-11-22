# Spark-I 自动任务赛

本仓库维护 ROS 1 Noetic 下的导航、视觉、机械臂与任务编排核心代码。各模块可独立开发，比赛入口负责接起完整流程。

## 代码目录

| 模块 | 路径 | 职责 |
| --- | --- | --- |
| 导航 | [navigation/](src/suat_mission/src/suat_mission/navigation/) | A 点定位、路径规划与执行、底盘安全门控 |
| 视觉 | [vision/](src/suat_mission/src/suat_mission/vision/) | RGB-D 场景识别、分类板三槽匹配 |
| 机械臂 | [manipulation/](src/suat_mission/src/suat_mission/manipulation/) | 抓取几何、机械臂控制和抓放反馈 |
| 自动化 | [automation/](src/suat_mission/src/suat_mission/automation/) | 任务状态机、读板站选择、单 Enter 控制和运行记录 |
| 运行配置 | [config/](src/suat_mission/config/) · [launch/](src/suat_mission/launch/) | ROS 参数、节点连接、RViz 显示 |
| 启动入口 | [tools/run_field_match.sh](tools/run_field_match.sh) · [tools/run_match.sh](tools/run_match.sh) | 从当前工作区启动比赛或单蛋糕验收 |

## 正式启动

本分支同步 2026-11-22 真机 `/home/spark/SUAT/spark` 的正式入口。使用 Ubuntu 20.04、ROS 1 Noetic 与现有 Spark-I、SwiftPro、RealSense 驱动。在目标工作区加载底层驱动后运行 `catkin_make`。

```bash
bash tools/run_field_match.sh cake-only
bash tools/run_field_match.sh full
```

选一条命令运行。机器人在 A 红区朝 D 停稳后，按提示按一次 Enter。入口使用固定 `path` 控制器和 fast 档，启动相机、定位和任务节点，并在有桌面时显示相机和 RViz。

单蛋糕模式只使用实录 `Sorting_W`。如果蛋糕未被识别，程序在机械臂保持左摆时根据第一排方块的 RGB-D 位置估算前移量，沿当前朝向按净空前移，停车后重新观测。取景期间暂时缺少可靠参考或净空不足时，底盘保持停车并等待新数据。急停和比赛截止仍有效。全场模式读板后先将蛋糕送至 A，再按本局映射送普通方块至 B、C、D。

## 本地现场资源

部署时保留现场已核验的选图配置、地图、起点和路线、读板与抓取标定，以及视觉所需模板。选图配置位于 `src/suat_mission/config/selected_map.yaml`，现场数据位于 `data/`，模板位于 `src/suat_mission/assets/templates/`。运行记录写入 `reports/`。这些资源和凭据由团队另行管理，公开仓库提供可审查、可回退的代码版本。

正式入口使用本工作区的 `data/calibration/official/competition_geometry.yaml` 和 `competition_full.yaml`，后者关联分高度的 `thefile.txt`。公开配置的 `arm_serial_device` 留空，部署到真机时保留现场实际配置。

正式导航使用与选图绑定的 `data/navigation/central_pickup_keepout.json` 定义中央方块区。场地版本和边界须与实物核对。全局与局部规划绕行该区，底盘输出同时按实时位姿与足迹检查。四方位取物候选须分别确认净空后才能切入正式路线。

## 实机验证记录

真机运行 `04d34e3d92a8435c860f88c1a922be17` 完成读板、西侧抓起及持物确认，在前往 Collection_A 时因持物观测超时中止。对应的修复已在真机工作区编译，并用模拟输入验证了运输时的观测分支和普通块接触点计算。修复后的 A 区交付及三类普通块全程仍待真机验收。

三槽读板已回放成功帧、裁切失败帧及停稳实拍。前移 5 cm 的站位是静态净空通过的候选。正式流程使用已录的读板站。

主工作区已在本路径重新编译。真机预览 `competition_start_20261103_223112` 确认任务节点、导航节点和蛋糕标定均从 `/home/spark/SUAT/spark` 加载，相机提供新的 RGB-D 场景。预览阶段底盘保持取消授权，任务处于空闲。

真机 `tools/west_grasp_20261121/` 是 mrobot(2) 的独立抓取工作区，包含独立源码、标定和试验记录。普通块四系数方案仍在该处单独验收。

## 2026-11-22 离线全流程回放

从真机正式源码快照运行两个正式入口，ROS、底盘、串口和相机输入由离线回放提供。

- `cake-only` 从原录西侧点补位一次，A 区确认放置 1 次，退出码 0。
- `full` 确认 A 区 1 次，B、C、D 各 3 次，退出码 0。

新版真机整轮仍待复测。现场资源、设备标识和原始日志由团队本地保存。
