# Spark-I ROS 2 比赛版

这是 Spark-I 整场比赛使用的版本。它完成 A 区定位、读板、抓取、运输和放置。底盘由 ROS 2 Jazzy 跟踪路线，ROS 1 Noetic 负责设备驱动、感知和任务编排。

## 启动比赛

在机器人上将底盘摆到 A 区并朝 D，然后从仓库根目录运行：

    bash run_ros2_full_match_20261125.sh

1. 第一次按 Enter，启动比赛所需节点并准备 A 区定位。
2. 看到 Preparation passed 后，第二次按 Enter 发车。底盘控制频率默认为 20 Hz。
3. 按 Ctrl+C 停止任务并清理本轮启动的进程。

用以下命令查看入口配置：

    bash run_ros2_full_match_20261125.sh --describe

## 构建与现场资源

机器人需要 ROS 1 Noetic、/home/spark/spark_noetic 中的厂家驱动，以及由 .bootstrap/bin/micromamba 使用的 .ros2 Jazzy 环境。

从已部署的比赛版复制现场资源到 spark_ros2_match_20261125 下的三个位置：

- spark/data/ 保存地图、站位和标定。
- spark/src/suat_mission/config/selected_map.yaml 绑定场地图。
- spark/src/suat_mission/assets/templates/ 保存比赛识别模板。

构建两个工作区：

    cd spark_ros2_match_20261125/spark
    source /opt/ros/noetic/setup.bash
    source /home/spark/spark_noetic/devel/setup.bash
    catkin_make -j2 -l2
    cd ..
    bash tools/build_ros2.sh
    cd ..

ROS 2 跟踪器在 spark_ros2_match_20261125/ros2/src/spark_score_nav/，任务主体在 spark_ros2_match_20261125/spark/src/suat_mission/。启动日志和任务日志分别写到该目录下的 reports/ 和 spark/reports/runs/。
