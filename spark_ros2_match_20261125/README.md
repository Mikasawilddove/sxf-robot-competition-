# Spark-I ROS 2 比赛版

比赛入口为仓库根目录的 run_ros2_full_match_20261125.sh。第一次 Enter 准备相机、机械臂和 A 区定位，出现 Preparation passed 后按第二次 Enter 发车。默认控制频率为 20 Hz。Ctrl+C 停止任务并清理本轮启动的进程。

spark/ 包含 Noetic 驱动接口、感知与任务状态机。Jazzy 跟踪器位于 ros2/src/spark_score_nav/。该版本包含 B、C、D 堆叠进站净空、停稳后直线补位、按墙面朝向扫视，以及按停稳里程计计算的 3 cm 扫视累计位移阈值。

## 构建和启动

将仓库根目录的启动脚本和本目录放在机器人同一父目录下。需要已安装的 Noetic、厂家驱动工作区 /home/spark/spark_noetic 及 Jazzy 环境。已有机器人部署可复用 .ros2 和 .bootstrap/bin/micromamba。

从已部署比赛版复制现场资源到 spark/data/、spark/src/suat_mission/config/selected_map.yaml 和 spark/src/suat_mission/assets/templates/。

    cd spark_ros2_match_20261125/spark
    source /opt/ros/noetic/setup.bash
    source /home/spark/spark_noetic/devel/setup.bash
    catkin_make -j2 -l2
    cd ..
    bash tools/build_ros2.sh
    cd ..
    bash run_ros2_full_match_20261125.sh --describe
    bash run_ros2_full_match_20261125.sh
