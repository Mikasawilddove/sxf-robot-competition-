# Spark-I 六块实机基线

此版本对应 `spark` 上的 `full` 平放运行 `c246a0ee184c44dda1f42749b1bee8cd`。现场观察到抓取六块，报告记录蛋糕一次、香蕉一次、时钟两次、熊两次释放。软件未确认落区得分。

该版本采用重新拟合的五个站位、39.3 × 38.5 cm 的中央轮廓和新版路径跟踪。ROS Noetic 与厂家工作区仍为运行依赖。

```bash
cd /home/spark/SUAT/spark
bash tools/run_match.sh full --at-start-a --planner path --speed fast --mission-config src/suat_mission/config/mission_station_fit.yaml
```

完整归档位于机器人工作区的 `reports/baselines/full_six_blocks_c246a0ee184c44dda1f42749b1bee8cd/spark_full_six_blocks.tar.gz`。它保存选定入口、源文件、地图、点位、标定和本轮完整报告。回退时先将归档恢复到独立目录，再用相同 ROS 依赖编译。公开分支保存正式源码、拟合资源及通用配置，真机设备路径由完整归档提供。
