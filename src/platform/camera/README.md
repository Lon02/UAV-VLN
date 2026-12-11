# D435：共用采集与独立显示

工程默认使用 **848×480、30 FPS、RGB8**，只开 RGB；深度、红外、IMU、RGB-D 消息、相机点云及深度滤波关闭，共用已安装的官方 C++ 驱动。

## 文件与数据流

```text
官方 C++ 相机组件
├─ 原始 RGB + CameraInfo → perception 推理与雷达投影
└─ JPEG → 独立 RGB 窗口
             ↑ perception/objects 检测框与状态
```

- `launch/camera.launch.py`：相机及安装 TF；节点 `/camera/camera`。独立进程消费者不使用相机 IPC，保留标准 JPEG image_transport。
- `config/camera.yaml`：自动曝光、白平衡、背光补偿开启；关闭允许暗光降帧的曝光优先，抗闪烁 **50 Hz**。亮度、对比度、gamma、锐度沿设备默认；启动约 5 s 后颜色稳定。
- `preview.py`：复用 rqt_image_view 的 C++ 解码/渲染；`overlay.py` 只接收检测元数据、绘制框，不转发 RGB 像素。
- `config/preview.yaml`：独立窗口配置。图像区和窗口客户区均为 **848×480**，1:1 显示；系统标题栏另占高度，保留最小化和关闭按钮。

1920×1080 桌面默认置于右上角 `(1064,35)`，与左侧 RViz 顶部对齐、间隔 8 px；右下留给定位和任务两个终端上下排列。实时与回放使用同一份窗口尺寸和位置配置。

窗口显示原始实时画面，框最高 **5 Hz** 更新；只显示任务类别，不显示编号。黄色为候选，灰色为颜色筛除，绿色表示新鲜雷达定位可用。超过图像测量时刻 **0.5 s** 的框清除，不把旧框伪装成新检测。

原图 `/camera/camera/color/image_raw` 供模型使用；内参为同路径的 `camera_info`；显示订阅 `image_raw/compressed`，沿驱动 JPEG 质量 **95**，不反送推理。RViz仅保留3D，已移除RGB面板。正式`scripts/easyplanner.sh`随规划和相机启动打开窗口，不等起飞悬停；关闭图像窗口不结束飞行。

## 录包与回放

`scripts/map_replay.sh` 自动回放最新完整包，有 RGB 时复用此窗口，不开实体相机或模型。

- 普通给点任务录相机 JPEG，来源为 30 FPS 图像流；搜索任务当前只录最高 5 Hz 的 `/perception/image/compressed` 带框画面，因此搜索回放约 5 FPS，实时显示仍为 30 FPS。
- 已画框的历史感知图像直接显示；录有相机原图和检测元数据时，可用 `/clock` 同步叠框，暂停时框也随回放暂停。
- 窗口按包中图像原尺寸、原帧率显示，不补帧。30 FPS 原图加检测元数据的搜索录包方案尚未实施。

## 不飞行查看

相机与感知一起查看，使用 [perception 的 `--view` 入口](../../engineering/perception/README.md#地面查看不飞行)。只订阅已有图像时：

```bash
source /opt/ros/humble/setup.bash
ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 python3 /data/src/platform/camera/preview.py
```

`preview.py` 本身不启动相机、模型或飞行。

## 安装外参

`config/mount.yaml`：`base_link → camera_link` 平移 **[0.090, 0.020, 0.020] m**，即前 9 cm、左 2 cm、上 2 cm；RPY 为 **[0,7,0]°**，在 FLU 中表示镜头向下俯 7°。这是安装角补偿，不要再额外转动镜头。基准为机体左侧深度镜头（正面照片右侧）。RGB 偏置、双目基线及光学轴旋转沿驱动厂家标定。

平移为手量值，7° 是[远处纸箱投影对照](../../engineering/object_search/log/easyplanner_20261030_145219/analysis/README.md)的工程估计；[地面近/远核对](../../engineering/perception/log/mount_checks_20261030/README.md)及后续搜索接近已完成，最新结果见[18:19 实飞](../../engineering/object_search/log/easyplanner_20261030_181953/README.md)。修改安装后重启相机入口加载 TF。被遮挡的投射器不参与当前 RGB＋雷达方案。

[帧率与资源摘要](log/README.md)。
