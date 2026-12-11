# 定位：FAST-LIO2 与外部位姿

使用 MID-360S 点云和内置 IMU，输出机体位姿给 PX4，输出去畸变扫描给局部建图。基于 [Ericsii/FAST_LIO](https://github.com/Ericsii/FAST_LIO) ROS 2 移植。

## 启动

在实际起飞点、约定朝向静止放置，雷达和飞控上电后运行：

```bash
bash /data/scripts/localization.sh
```

依次启动驱动、FAST-LIO、MAVROS 和机体位姿转换，不解锁、不切模式。自动收集至少 **2 s** 静止 IMU 建立坐标，显示“机体输出已就绪”后启动地图或任务；不需转动或按回车。初始化时移动需静止重启，Ctrl+C 逆序退出。

## 坐标与接口

`odom` 原点为初始化时的机体参考点，Z 沿静止重力对齐、X 沿初始机头水平投影，建立后固定，不强制机体横滚/俯仰归零。FAST-LIO `body` 是雷达内部 IMU，机体是 `base_link`，PX4 反馈属于 `px4_odom`。

- `/livox/lidar`、`/livox/imu`：驱动扫描与 IMU。
- `/fast_lio/state`：同测量时刻的原生状态；`/Odometry`：`camera_init → body` 原始里程计。
- `/cloud_registered`：`camera_init` 系每帧去畸变扫描，接地图时按 TF 转入 `odom`，不能只改标签。
- `/localization/pose`：`odom` 系机体参考点；`/mavros/vision_pose/pose`：同时间外部位姿输入。
- `/mavros/local_position/pose`：PX4 融合结果，属于 `px4_odom`。

保留扫描结束测量时间；雷达/主机用 PTP，MAVROS/飞控另行对时。外部输入只发位姿，不额外发速度；机体安装约定见[根 README](../../../README.md#硬件与坐标约定)。

## 配置与源码

- `config/mid360.yaml`：输入、滤波、雷达相对内部 IMU 外参；关闭在线外参估计，保留 `blind=0.6 m`。
- `config/body.yaml`：雷达相对机体安装与静止初始化；`config/mavros.yaml`：USB、对时与插件。
- `src/localization.py`：启动/监测/退出；`src/laserMapping.cpp`：定位去畸变；`src/pose_output.py`：机体转换与外部输出。

日志在 `log/localization.log`、`log/ros/`。当前使用名义安装和自动静止初始化；候选外参回退记录在 `log/rollback_20261027/`。

同级 `../livox_driver2/` 收纳驱动、SDK 和手册，保留独立 `build.sh`；消息包仍为 `livox_ros_driver2`，不改变雷达输入和定位配置。

## 首次编译

```bash
bash /data/src/platform/livox_driver2/build.sh
cd /data/src/platform/fast_lio2
source /opt/ros/humble/setup.bash
source /data/src/platform/livox_driver2/install/ros/local_setup.bash
PYTHONNOUSERSITE=1 MAKEFLAGS='-j2 -l2' colcon build --base-paths . \
  --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```
