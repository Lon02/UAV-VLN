# 工程基线：纸箱感知

识别棕黄色快递纸箱、筛掉黑色避障箱，输出图像实例及 `odom` 中的**可见表面代表点**。不发导航目标、不控制飞行；目标点的选择由 `object_search` 和规划层完成。

## 地面查看：不飞行

```bash
source /opt/ros/humble/setup.bash
source /data/src/engineering/perception/env.sh
ROS_LOCALHOST_ONLY=1 "$PERCEPTION_ROOT/.venv/bin/python" "$PERCEPTION_ROOT/run.py" "找纸箱" --view
```

复用已有相机，否则启动统一 D435 驱动；`--view` 打开独立 **848×480** 原尺寸 RGB/检测框窗口。关窗或 Ctrl+C 结束，只关闭本入口启动的相机和窗口。默认不加 `--view` 时只运行感知，供自动任务复用。需要世界坐标时先启动定位；没有雷达/对应时刻 TF 仍可识别，位置保持待定位。

## 当前策略

1. 文本用规则提取固定类别。**YOLOE-26s-seg＋OpenVINO GPU FP16**，固定提示 `chair/table/cardboard box/person`，纸箱内部仍为 `box/class_id=2`；不训练。
2. 相机原始 RGB **848×480/30 FPS**，模型输入 **480×864**，最高 **5 Hz** 取最新帧；预热 5 s，不用 JPEG 推理、不软件拉亮。
3. 在分割掩膜内部统计 HSV 棕黄色比例，筛掉黑色和颜色不确定的箱子；图像框一对一关联，已确认静态位置可辅助复见，不因临时缺失测距拆号。
4. `/cloud_registered` 取图像前 **0.3 s、最多 8 帧**扫描；按测量时刻 TF 转到 `odom`，投影到内缩掩膜，以 **0.15 m** 空间聚类。至少 **5 点、2 个扫描时刻**提供候选。
5. 初次定位需 **3 s 内 3 次**合格更新、离散度 **≤0.12 m**。与历史点偏差 XY **>0.40 m** 或 Z **>0.30 m** 不刷新；重复扫描不重复计数。位置超过 **1 s** 标旧；最多 12 条记录、保留 120 s。

TF 稍晚到达时工作线程最多等 **0.12 s**，不阻塞接收、不用最新 TF 顶替。位置取可见表面而非箱心或飞行终点；使用完整扫描，不受规划局部地图 2.5 m 裁剪限制。光轴距离筛选 **0.2–8 m**，不代表各距离均有足够回波。

当前 Demo 约定清理场外可见的类似纸箱；可选 `--field-scene` 场地诊断保留、默认关闭。正式相机不采深度；旧包深度只作辅助，不顶替雷达位置。

## 文件与接口

- [共用相机](../../platform/camera/README.md)：RGB采集、安装TF、独立窗口和检测框叠加；与推理分进程运行。
- `run.py`：进程入口、相机复用与独立窗口；`node.py`：输入、单工作线程推理及发布。
- `detector.py`：OpenVINO 推理、解码；`target.py`：文本类别适配。
- `tracking.py` / `fusion.py`：颜色、身份关联和位置质量；`lidar.py` / `frames.py`：雷达投影、聚类与坐标变换；`scope.py`：可选场地诊断。
- `config.yaml`：类别、模型路径、频率和几何门限；`env.sh`、`setup.sh`、`export_model.py`：环境与固定提示导出。
- `/perception/objects`：本次检测、框、颜色、`view_odom`、候选表面；未确认时也可能有候选坐标。
- `/perception/targets`：实例历史、位置确认与新鲜度。任务使用 **`position_usable`**，不把历史点当新位置。
- `/perception/status`：输入、TF/雷达、耗时和内存。图像正常不等于三维定位可用。
- `/perception/image/compressed`：最多 5 Hz 的完整检测画面，兼容原录包；独立窗口改用相机 JPEG＋`objects` 元数据叠加，不被检测频率限制。

## 模型与记录

`models/yoloe-26s-cardboard-480x864/` 是唯一当前运行模型。`.venv` 只加载 OpenVINO，不加载 Torch；`.venv-export`、26s 原权重和 `mobileclip2_b.ts` 仅供导出。首次安装或更改固定提示/输入尺寸后运行 `bash /data/src/engineering/perception/setup.sh`，不需要训练；日常运行直接复用环境。[来源与许可](SOURCE)。

`log/<时间>/` 保存配置、检测和有界无损图像证据：每秒一组，丢失/恢复补样，最多 **600 组**。实飞由统一录包保留雷达，不另存稠密目标点云。[保留记录](log/README.md)／[相机资源测量](../../platform/camera/log/README.md)。
