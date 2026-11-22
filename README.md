# Spark-I 自动任务赛

本仓库维护 ROS 1 Noetic 下的导航、视觉、机械臂与任务编排核心代码。各模块可独立开发，比赛入口负责接起完整流程。

## 代码目录

| 模块 | 路径 | 职责 |
| --- | --- | --- |
| 导航 | [navigation/](src/suat_mission/src/suat_mission/navigation/) | A 点定位、路径规划与执行、底盘安全门控 |
| 视觉 | [vision/](src/suat_mission/src/suat_mission/vision/) | RGB-D 物块识别、按图案从左到右映射 B/C/D |
| 机械臂 | [manipulation/](src/suat_mission/src/suat_mission/manipulation/) | 抓取几何、机械臂控制和抓放反馈 |
| 自动化 | [automation/](src/suat_mission/src/suat_mission/automation/) | 任务状态机、读板站选择、单 Enter 控制和运行记录 |
| 运行配置 | [config/](src/suat_mission/config/) · [launch/](src/suat_mission/launch/) | ROS 参数、节点连接、RViz 显示 |
| 启动入口 | [tools/run_field_match.sh](tools/run_field_match.sh) · [tools/run_competition.py](tools/run_competition.py) | 从当前工作区启动整场任务 |

## 正式启动

本分支同步 2026-11-22 真机 `/home/spark/SUAT/spark` 的正式入口。使用 Ubuntu 20.04、ROS 1 Noetic 与现有 Spark-I、SwiftPro、RealSense 驱动。在目标工作区加载底层驱动后运行 `catkin_make`。

```bash
bash tools/run_field_match.sh
```

机器人在 A 红区朝 D 停稳后，按提示按一次 Enter。入口自动定位、启动 RGB-D 相机和任务节点，并在有桌面时显示相机和 RViz。正式流程使用 `path` 控制器、fast 档和默认平放模式。

1. 到分类区原录点沿车头前进 4 cm 的位置，停稳后读取从左到右的 B/C/D 映射。读板无法完成时，普通块送 D。
2. 按西、北、东、南搜索。西侧目标使用 `Sorting_W` 实录位姿。需要补位时根据新拍到的首排方块估算前移量，并在停车后重新观测。
3. 先送蛋糕到 A，再运输普通块。普通块按当前标定垂直抬升 112 mm，再转到和蛋糕相同的约 65° 左摆运输位。
4. 两次放置选点失败后，若已测红区中线有可达点，回中松泵并继续下一块。该次释放记作未确认，独立落区证据用于累计 `delivered`。

## 本地现场资源

部署时保留现场已核验的选图配置、地图、起点和路线、读板与抓取标定，以及视觉所需模板。选图配置位于 `src/suat_mission/config/selected_map.yaml`，现场数据位于 `data/`，模板位于 `src/suat_mission/assets/templates/`。运行记录写入 `reports/`。这些资源和凭据由团队另行管理，公开仓库提供可审查、可回退的代码版本。

正式入口使用本工作区的 `data/calibration/official/competition_geometry.yaml` 和 `competition_full.yaml`，后者关联分高度的 `thefile.txt`。公开配置的 `arm_serial_device` 留空，部署到真机时保留现场实际配置。

复现此次部署时，请核对本地场地文件中的以下值。

| 本地资源 | 已部署值 |
| --- | --- |
| `data/navigation/central_pickup_keepout.json` | `side_m: 0.33`、`boundary_padding_m: 0.04`、`west_edge_inset_m: 0.055` |
| `data/calibration/official/competition_geometry.yaml` | `cake_forward_limit_mm: 340.0`，蛋糕前向工作区下限 200 mm |

西侧局部用实测修正后的连续方块边界核对 22 cm 底盘规划外廓，墙和其他实物障碍仍查保存地图。带载从西侧离场时校验路线向外绕行。

## 实机验证记录

此次西侧修复已部署到 `/home/spark/SUAT/spark`，`catkin_make` 退出码为 0。保存地图回放通过分类站到西侧原录点与西侧带载到 A，两次选点失败后的回中松泵与后续循环已通过模拟。新版的实车进出站和整轮抓放仍待现场验收。
