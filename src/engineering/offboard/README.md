# Offboard 执行层

接收 PVA（位置、速度、加速度）和航向，经 MAVROS 交给 PX4 闭环控制。负责起飞、悬停、跟踪、Land 和人工交接；不计算推力、不读写 PX4 参数。

## 完整点云避障给点任务

定位就绪后运行，**会自动切 Offboard、解锁并相对起飞 0.2 m**：

```bash
bash /data/scripts/easyplanner.sh
```

```text
启动录包及地图/规划/采样/相机，并打开 RViz 与 RGB 窗口 → 就绪后起飞并稳定 → 开启跟踪
→ 2D Goal Pose 给点 → 到位悬停 → 下一点或人工接管降落
```

使用[约定场地起点和朝向](../easyplanner/README.md#输入地图与场地)，不要同时开另一份地图或任务。正式给点入口不自动往返、降落；人工切 Position/Position Slow 或 Land 后结束，不抢回。`--no-rviz` 不开两个显示窗口，但仍会起飞、启动相机；`--no-camera` 供隔离联调，不开 RGB 窗口。

RViz 随规划器启动，RGB 随相机/感知启动，均不等待起飞或悬停稳定。RViz与回放共用`easyplanner/config/visualization.rviz`；RGB共用`src/platform/camera/preview.py`和该模块的`config/preview.yaml`，恢复相同尺寸、位置和置顶状态。实飞窗口订阅实时相机JPEG，有感知时叠加实时检测元数据；不额外启动相机或模型。关闭RGB不结束飞行，任务退出时关闭自己启动的窗口。

Ctrl+C：任务自建的执行节点请求 Position 交接；复用已有节点且已拥有本次飞行时请求 Land，准备阶段则取消起飞。已开始的 Land 不取消。

## 源码与配置

- `core.py`：状态机、固定坐标对齐、内部上升/停止曲线。
- `node.py`：ROS 反馈、服务、命令确认，唯一的 **50 Hz** MAVROS 发送器。
- `easyplanner.py`：具体给点任务编排；`recording.py`：录包与配置快照。
- [`config.yaml`](config.yaml)：执行时序、稳定判定及内部曲线限制；不逐点裁剪上游轨迹。场地与碰撞查询归规划层。

`bash /data/src/engineering/offboard/run.sh` 可单独启动待命节点，不解锁；完整任务会自行启动或复用它，无需先执行。

## 起飞与交接规则

地面参考预发送 **1.2 s** → 确认 Offboard → 请求并确认解锁 → 立即推进上升位置参考。电机准备和 **2 s** 起飞斜坡由 PX4 执行，不另加解锁后等待。

起飞/悬停只发位置与航向（掩码 **2552**）；跟踪发 PVA、航向及角速度前馈（掩码 **0**）。起飞稳定条件为实际位置误差 **≤4 cm**、速度 **≤0.08 m/s** 连续 **1 s**；15 s 未稳定只告警，不自动上锁。

参考无效或停更 **0.3 s** 请求 `AUTO.LAND`；定位/飞控反馈失效则停止发送，由 PX4 丢流保护处理，当前为 **0.5 s 后 Land**（`COM_OF_LOSS_T=0.5`、`COM_OBL_RC_ACT=4`）。正常切模式不算丢流。Land 确认前保持参考；请求失败时报告错误并保留参考，需人工接管或明确重试。

## 服务与轨迹接口

操作均为 `std_srvs/srv/Trigger`，接受请求不代表完成，结果看 JSON 话题 `/offboard/state`：

- `/offboard/takeoff`：已上锁地面起飞；`/offboard/track`：从稳定悬停开启参考输入。
- `/offboard/hold`：平滑停止并保持，准备阶段取消起飞；该服务不做障碍查询。
- `/offboard/land`：请求 PX4 Land。

`/offboard/tracking_seed` 提供悬停参考及本次执行时间原点，每 **0.2 s** 重发许可，退出时为空。同期 `/offboard/frame_alignment` 是固定 `TransformStamped`：父系 `px4_odom`、子系 `odom`，`p_E=R p_O+t`。

`/offboard/reference` 使用 `trajectory_msgs/MultiDOFJointTrajectory`，`frame_id=odom`、`joint_names=[base_link]`，只有一个当前 PVA/航向采样点。沿用种子的 `header.stamp`，执行时间为它加 `point.time_from_start`；`velocities[0].angular.z` 为航向角速度（rad/s）。锁定一个参考源，旧执行期不刷新活性，采样器重启不能接着旧执行期发送。

## 录包

纯规划保存到本模块 `log/easyplanner_日期_时间/rosbag2/`（北京时间），搜索任务保存到 `src/engineering/object_search/log/`。保留点云、实际占据、目标/规划轨迹、采样/下发、LIO/PX4、IMU、RC、TF、时间同步和当次配置；不录未压缩 RGB 或可重算的膨胀点云。旧 `log/point_navigation/` 仍可回放。ULog 另行下载，[日志索引](log/README.md)。

普通给点录相机 JPEG；搜索录检测元数据与最高 5 Hz 的带框画面，不录 30 FPS 原图。录包按所选话题原频率保存，实时窗口仍显示 30 FPS 相机流。回放差异见[相机说明](../../platform/camera/README.md)。

普通给点不录感知、搜索及 Navigate Action 话题。完整 `planning/trajectory` 保留位置样条、行为和航向，不重复录 `planning/bspline`；同时保留 `planning/path` 供直接回放。

Land 接管后继续录到确认落地上锁，其他退出在交接后收尾。`result.json` 的 `finalized` 表示正常收尾，`complete` 还要求录包未提前退出；途中录包故障只告警，不改变控制。可用 `--record-root <目录>` 改位置。

## 目标任务

`scripts/object_search.sh` 在同一执行链路前加入[纸箱检测、探索和接近](../object_search/README.md)，**同样自动起飞**；只有最终实际到位并稳定 2 s 后自动 Land。受阻重选和必要绕行由任务层处理，不增加 MAVROS 发送器；绕行到位不算任务结束。无可用位置或预算用尽时检查停车并交接 Land，人工接管优先。
