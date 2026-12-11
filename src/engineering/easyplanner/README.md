# easyplanner

面向本机低速、低高度任务的 EGO 家族迁移：保留 B 样条和 L-BFGS rebound/refine，加入局部占据、围栏、运动策略和 PX4 衔接。产品目录叫 easyplanner；ROS 包及消息仍为 `ego_planner`。[来源与取舍](SOURCE)。

空场、单箱、双箱以及搜索接近已有实飞记录；[最新任务](../object_search/log/easyplanner_20261030_181953/README.md)完成到位与自动降落。[规划实飞索引](../offboard/log/README.md)保留历史对照，当前参数以 YAML 为准。

## 编译与入口

```bash
source /opt/ros/humble/setup.bash
cd /data/src/engineering/easyplanner
PYTHONNOUSERSITE=1 MAKEFLAGS='-j2 -l2' colcon --log-base /tmp/ego-planner-build-log build \
  --base-paths . --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

先启动定位，再选一个任务：

- `scripts/easyplanner.sh`：**自动起飞 0.2 m**，稳定后用 RViz 2D Goal Pose 给点；到位悬停，人工接管降落。
- `scripts/object_search.sh`：**自动起飞**，加入[纸箱检测、探索和接近](../object_search/README.md)，最终稳定 2 s 后 Land。
- `scripts/map_record.sh`：手持查看场地并自动录包，开 RViz，不开相机、不解锁；走完 Ctrl+C 保存。
- `scripts/map_replay.sh`：在独立 ROS 域 **228** 回放最新完整包；空格暂停/继续，Ctrl+C 退出并关闭本次窗口，不启动实体相机、模型或飞行。

飞行入口自动启动地图、规划、采样、相机、RViz/RGB 和录包，不要并开另一任务。内部 `run.sh`、自由空间 launch 仅作预览/联调；正式入口使用点云，传感器失效不切自由空间。

## 输入、地图与场地

```text
每帧去畸变扫描 → 同测量时刻 TF 转 odom → 机体过滤 → 局部占据/膨胀
目标＋固定对齐后的 EKF 状态 → A*/EGO 优化 → 航向/时间分配与完整检查
→ 50 Hz PVA/航向采样 → Offboard → PX4
```

- 地图用扫描端点，不用 FAST-LIO 累积地图。体素 **0.10 m**，机体周围 **4×4×4 m** 滚动窗口、**2.5 m 三维距离**；保留 **0.3 s**，超时 **0.5 s**，不存永久地图或做概率三态融合。
- 水平膨胀 **0.60 m**，显示不垂直膨胀；查询覆盖参考点向下 **0.30 m**、向上 **0.11 m**。点、线、曲线和 A* 共用查询，局部/存储边界外阻挡。
- 地面存储下界 **−0.46 m**，规划高度带 **[0.15,0.25] m**。优化软清距 **0.20 m**，路线引导偏好 **0.25 m**；是偏好，不封死窄通道。
- 目标场地由[贴边记录](log/field_20261026_214346_986899/analysis/summary.json)拟合：X **[−0.90,5.60] m**、Y **[−1.20,4.95] m**、Z **[−0.26,2.74] m**。定位从同一物理起点与朝向初始化，`takeoff_offset=[0,0,0]`；换起点/朝向要重新对应。
- 参考围栏每边内缩约 **0.60 m**，由全航向外廓半径 **0.5303 m＋0.07 m** 预留组成；检查目标、完整曲线和停车延续。实际漂移仍需留空间，隐藏黄框不会取消约束。

## 目标与运动行为

RViz 只取 X/Y，高度沿本次悬停参考 **+0.2 m**，箭头不指定最终航向。任务 Action 可指定到位航向。

```text
先规划可用路线 → 必要时原地转向并实际转稳 → 连续移动 → 实际到位
移动中大改向/过近目标 → 检查并平滑制动 → 实际停稳 → 转向再移动
```

- 参考 V/A/J **0.20/0.30/0.60**，最终导数检查含原生 5% 容差；航向限值 **10°/s、7.5°/s²**。这是参考约束，不是实际运动硬上界，不写 PX4 参数。
- 点云局部规划距离 **1.8 m**，中间终点不强制停车。位置/航向原子发布，保留未来 PVA，提前 **0.10 s** 提交，采样器不再加滤波。
- 转向放行用 EKF：XY≤8 cm、Z≤4 cm；制动用 EKF 三维≤4 cm，最终到位用 LIO 三维≤4 cm。速度≤0.08 m/s、航向差≤5°、航向角速度≤5°/s，连续稳定 1 s。
- 主转向完成后，新起步方向对参考及实际航向均相差≤10°，可随移动柔和修正；首次起步和更大变化仍先转。缓存路线起步前重查。同向续点连续接入，移动中改向超过30°或目标落在停车包络内先制动。
- 围栏外或已观测膨胀内目标拒绝；窗口外目标逐段推进。优化失败可沿安全旧曲线继续；无安全新路线则检查停车并保持 `BLOCKED`，等待明确目标。地图失效或没有安全停止曲线时请求 Land。
- 地图更新重查剩余曲线及非最终段停车延续；正在执行的最终目标新被占据，立即检查制动。人工切走 Offboard 不抢回。

执行用完整 EKF 状态；LIO 用于地图、最终到位和实际路径，通过固定对齐联系，不在线追平两者差异。当前转向策略不检查逐段观测覆盖。

## 接口、显示与记录

- `planning/navigate`：导航 Action，反馈阶段、实际到位结果和正常取消；取消经过检查制动与停稳。`planning/evaluate_goals`：只读候选查询，区分已算、未算完及窗口外。
- `stop_clearance_m` 默认0，保留普通给点用法；探索与接近停点要求 **0.15 m**，不足时检查制动并返回 `BLOCKED`，不扩大通道膨胀。`planning/stop` 是故障停止。
- `planning/trajectory` 携带完整位置/航向/行为，采样到标准 `offboard/reference`；[执行接口](../offboard/README.md#服务与轨迹接口)。
- 运行和回放统一用 [`visualization.rviz`](config/visualization.rviz)：黑背景、实心膨胀体素、青色场地、粉色规划轨迹、橙色实际路径，默认不显示黄框、局部窗口、Displays 或相机面板。
- 独立 RGB 复用[相机窗口配置](../../platform/camera/README.md)，与 RViz 恢复相同位置、尺寸及置顶状态。RViz 调整后 Ctrl+S 保存。
- 手持记录保存至 `log/boundary_日期_时间/`，不录 RGB 或规划轨迹；纯规划在 `src/engineering/offboard/log/`，搜索在 `src/engineering/object_search/log/`。定位只写运行日志。[记录索引](log/README.md)。

回放用包内点云按当前配置重建地图；规划轨迹优先显示历史 Path，旧包从 B 样条还原，不重新规划。RGB 显示已录图像，不补帧、不启动模型。

## 源码与维护

`map_input/local_map/field/clearance/astar` 负责地图与查询；`planner_manager/bspline_optimizer/segment_timing/trajectory_quality` 负责优化与时间分配；`planner_node` 负责行为、监测和提交，`trajectory_sampler` 不写 MAVROS。

参数分别在 [`planner.yaml`](config/planner.yaml)、[`obstacles.yaml`](config/obstacles.yaml)、[`scene.yaml`](config/scene.yaml)。关键回归保留在 `tests/`；加载环境后可用隔离 ROS 域运行 `ctest --test-dir build/ego_planner --output-on-failure`，不运行实飞入口。
