# UAV-VLN 工程基线

本仓库保存 550 四旋翼无人机的**实机工程基线**（定位、点云避障规划、Offboard 飞行执行、RGB 纸箱感知与几何目标搜索），作为后续视觉语言导航（VLN）科研开发的统一底层底座。

## 目录结构

```text
.
├── scripts/                    # 实机一键入口脚本
│   ├── localization.sh         # 启动雷达驱动 + FAST-LIO2 + MAVROS + 位姿输出
│   ├── easyplanner.sh          # 自动起飞 0.2 m + 点云避障 + 给点导航
│   ├── object_search.sh        # 几何前沿探索 + 纸箱感知 + 避障接近 + 自动降落
│   ├── map_record.sh           # 定位后手持录包（不解锁、不起飞）
│   ├── map_replay.sh           # 独立 ROS 域离线回放最新完整录包
│   ├── foxglove.sh             # 无头 Foxglove Bridge（供本地电脑远程看点云/RGB）
│   └── qgc_bridge.sh           # 独立远程 QGroundControl 桥接（不开定位也能调参/下 ULog）
└── src/
    ├── platform/               # 共用硬件驱动、传感器与定位
    │   ├── livox_driver2/      # Livox MID-360S 驱动、SDK、PTP 对时配置与手册
    │   ├── fast_lio2/          # FAST-LIO2 定位与 base_link / odom 坐标转换
    │   └── camera/             # RealSense D435i 采集（848×480 @ 30 FPS RGB）与预览
    └── engineering/            # 已实飞验证的工程基线（对应原 demo-v1.0）
        ├── easyplanner/        # 局部点云占据地图、EGO 轨迹规划与 Action 接口
        ├── offboard/           # PX4 Offboard 状态机、PVA 设定值与录包编排
        ├── perception/         # OpenVINO 感知推理（YOLOE-26s）与雷达 3D 融合
        └── object_search/      # 几何前沿探索、目标锁定、绕行接近与停稳降落
```

各模块详细说明与首次编译步骤见子目录 README：
- **共用底层**：[定位](src/platform/fast_lio2/README.md)、[相机采集](src/platform/camera/README.md)、[MID-360S 用户手册](src/platform/livox_driver2/docs/Mid-360S_产品用户手册.pdf)
- **工程基线**：[规划](src/engineering/easyplanner/README.md)、[飞行执行](src/engineering/offboard/README.md)、[感知](src/engineering/perception/README.md)、[目标搜索](src/engineering/object_search/README.md)

## 运行入口

在约定物理起点、机头朝向静止放置，先启动定位；显示“机体输出已就绪”后，再启动飞行任务：

```bash
# 终端 1：启动定位（不解锁、不切模式）
bash /data/scripts/localization.sh

# 终端 2（择一）：
bash /data/scripts/easyplanner.sh              # 自动起飞 0.2 m，等待 /move_base_simple/goal
bash /data/scripts/object_search.sh            # 自动起飞 0.2 m，探索找纸箱并自动降落
```

无头（Headless）模式运行（不启动 NUC 本地 RViz 与 RGB 窗口，适合机载减负 + 远程 Foxglove 监看）：

```bash
bash /data/scripts/easyplanner.sh --no-rviz
bash /data/scripts/object_search.sh --no-rviz
```

> **安全提示**：`easyplanner.sh` 与 `object_search.sh` 会自动切换 Offboard、解锁并相对起飞 `0.2 m`。测试时请保持遥控器接管准备；遥控切离 Offboard 后程序不会抢回控制权。

其他辅助脚本（不与飞行任务并开）：

| 脚本 | 用途 |
|---|---|
| `scripts/map_record.sh` | 定位后手持查看场地并录包，不开相机、不解锁 |
| `scripts/map_replay.sh` | 在独立 ROS 域（`ROS_DOMAIN_ID=228`）回放最新完整包，不启动硬件 |
| `scripts/foxglove.sh` | 启动轻量 `foxglove_bridge`（默认实机域 0 / 端口 8765；加 `--replay` 切回放域 228），本地 Foxglove Studio 连 `ws://192.168.199.115:8765`，配套深色科研布局见 [foxglove_uav_vln.json](config/foxglove_uav_vln.json) |
| `scripts/qgc_bridge.sh` | 不开定位时独立桥接 CUAV V5+ 到 UDP `14550`（默认推送至 `192.168.199.199`），供本地 QGC 无线调参/下载 ULog；定位运行期间由 `localization.sh` 内置 MAVROS 同步共享同一 USB 并持续向 QGC 转发（启动 `localization.sh` 时会自动平滑接管） |

## 硬件与坐标约定

| 项目 | 约定 |
|---|---|
| 机载电脑 / 软件 | Intel NUC13 Pro（i7-1360P / 7.3 GiB RAM / Intel 集显），Ubuntu 22.04 / ROS 2 Humble |
| 飞控 | CUAV V5+，PX4 v1.16.2，USB 连接 NUC（`921600`） |
| 定位传感器 | Livox MID-360S，独立网口（主机 `192.168.1.5` ↔ 雷达 `192.168.1.153`），使用内置 IMU |
| 相机 | Intel RealSense D435i |
| 机架与动力 | 550 碳纤维四旋翼，含电池约 2.3 kg；D4114-400KV 电机、1455 碳纤维桨；AM32 电调（DShot300） |
| 动力电池 | 6S 3300 mAh（标称 22.2 V / 满电 25.2 V）；当前无有效电压/电流与 ESC 遥测 |
| 机体参考点 | `base_link` 位于碳板俯视中心上方约 2 cm；FLU（X 前、Y 左、Z 上） |
| 机体外廓 | 约 `0.75 × 0.75 × 0.33 m`（`XY ∈ [-0.375, +0.375] m`，`Z ∈ [-0.26, +0.07] m`） |
| 飞控安装 | 俯视几何中心向左 2 cm、向前 4 cm，高度约与机体参考点相同 |
| 雷达安装 | `base_link` 下 `(0.02, 0, -0.15) m`，内禀旋转 `R_B_L = Rz(90°) Rx(150°)` |
| 相机安装 | `base_link` 下 `(0.090, 0.020, 0.020) m`，RPY `[0, 7, 0]°`（向下俯 7°） |
| 高度基准 | 落地时参考点离地约 `0.26 m`（`odom` 中地面 `z = -0.26 m`）；起飞 `0.20 m` 后参考点离地约 `0.46 m`，雷达原点离地约 `0.31 m` |

## 系统级硬件配置备份

以下宿主机配置已纳入本仓库，重装或迁移 NUC 时可直接复用：
- Livox 网卡硬件时钟同步：[livox-phc.service](src/platform/livox_driver2/config/livox-phc.service)、[ptp4l.conf](src/platform/livox_driver2/config/ptp4l.conf)
- PX4 USB 软件复位 udev 规则：[99-px4-usb-reset.rules](src/platform/fast_lio2/config/99-px4-usb-reset.rules)

## 离线测试

不连接实机、不起飞，验证目录结构、任务编排与搜索策略：

```bash
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source /data/src/engineering/easyplanner/install/local_setup.bash
python3 -m unittest discover -s /data/src/engineering/easyplanner/tests -v
python3 -m unittest discover -s /data/src/engineering/object_search/tests -v
```
