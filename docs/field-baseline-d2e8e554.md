# Spark-I 四块实机基线

对应正式工作区 `/home/spark/SUAT/spark` 的 `full` 运行 `d2e8e554a7e5424399b10656fb091b2e`。
现场观察抓取了四块。日志记录蛋糕到 A、时钟到 B、香蕉到 C、熊到 D 各一次松泵，落区视觉确认未参与计数。
任务最后达到比赛时间上限。中央区保持 33 cm 标称版本。

入口为 `bash tools/run_full_flat_test.sh`。ROS Noetic、厂家工作区、现场地图、点位、标定、图像模板和设备配置来自完整备份。

完整只读归档位于真机的
`reports/baselines/full_four_blocks_d2e8e554a7e5424399b10656fb091b2e/spark_full_four_blocks.tar.gz`。
回退时把归档解压到独立目录，恢复所需的源码及现场资源，再运行 `catkin_make`。
公开分支保存正式源码与通用配置。现场串口标识、影像及完整报表保存在归档。
后续普通块前移与四侧换站改动使用单独的工作副本。
