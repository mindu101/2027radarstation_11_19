<!-- 来源：根据本仓库当前源码、配置、启动脚本和已执行的测试整理；不包含未实现或未验证的功能。 -->
# 2027 雷达站（ET3 CA016）

ROS 1 Noetic 雷达站工程：激光雷达感知、宿主海康相机检测、相机-激光雷达-无线电融合、
本机显示与裁判小地图上报。工程可在当前仓库独立运行，参考代码和模型已导入仓库。

> **先看能力边界**：本工程目前实现的是“感知 → 融合 → 本机显示 → 裁判小地图上报”主链路。
> `radar_station_2027/messenger.cpp` 中的完整雷达主动功能（双倍易伤触发、装甲加固、
> 密钥、`0x020C/0x020E` 解析、`0x0297` 哨兵交互、`0x0A02~0x0A06`）**尚未移植**，
> 不能当作完整比赛雷达站直接上场。详见 [已知缺口](#已知缺口与未完成项)。

---

## 1. 当前实际能力

| 模块 | 状态 | 说明 |
| --- | --- | --- |
| 激光雷达背景/前景/聚类/跟踪 | 已实现 | 合成点云集成测试通过；未做真实满载 10Hz 压测 |
| 雷达位姿 `fixed` / `external` | 已实现 | 手工外参或外部 TF 话题 |
| 雷达位姿 `gicp` | 已实现 | 增量 GICP 配准；当前 `config/RM2026.pcd` 已换为 2026-12-01 采图 PCD（189,350 点），项目节点实测 `gicp_aligned: True`；官方场地未验证 |
| 雷达采图/建图工具 | 已实现 | `scripts/lidar-capture.sh`：增量 GICP 拼接、Qt 可视化、走动人员过滤；合成移动场景与实机采图通过，移动轨迹精度未用外部真值核对 |
| 海康相机采集 + YOLO + ByteTrack + PnP | 已移植 | 宿主机运行；实机取帧验证过，场地精度未验证 |
| 相机内参标定 | 已实现 | 棋盘自动拍 90 张、逐点误差、YAML 导入 |
| 相机外参标定 | 已实现 | 多候选 PnP、RANSAC 误点提示、自动同步合并文件 |
| 相机-雷达手眼标定 | 已实现 | 相机+雷达刚性连接、标定板固定；GICP 位姿序列 + solvePnP，`cv2.calibrateHandEye` 求 `T_lidar_cam`；合成数据测试通过，实机待标 |
| 相机观测桥（宿主 → 容器） | 已实现 | 轮询 `.logs/camera/state.json`，发布 ROS 观测 |
| 无线电只读接收 | 已实现 | `0x0A01` 位置、`0x0A02~0x0A06` 扩展状态与密钥；裁判下行由 `referee_link` 处理 |
| 雷达内部 KF 开关 | 已实现 | `kalman_filter.use_internal_kf`；默认 false，旧配置省略按 true |
| 单串口独立启动 | 已实现 | 无线电/裁判口分别挂载、分别启停 |
| 相机桥未知类别 | 已实现 | `class_id=-1` 可序列化；共有类别 254 返回未知 |
| 相机-激光雷达-无线电融合 | 已实现 | 无线电 → 相机+激光雷达 → 仅相机/仅雷达；合成测试通过 |
| 链路模式切换 | 已实现 | `et3.yaml` 的 `fusion.input_mode: camera_lidar / camera_radio`；`start.sh` 自动选择 |
| 相机+无线电模式 | 已实现 | 无雷达链路；无线电优先，相机回退；`camera_radio.launch` |
| RViz 显示 | 已实现 | 激光雷达、相机观测、融合结果标记 |
| Qt 相机+融合监控界面 | 已实现 | `camera-dashboard.sh`；右侧默认显示 `live_cloud` 实时扫描，可选 `pcd_map` / `camera_frame` / `field_image` |
| 裁判 `0x0305` 小地图上报 | 已实现 | 从融合结果反变换到官方赛场坐标；精确字节测试通过 |
| 裁判下行与比赛状态 | 已实现 | `referee_link` 解析 `0x0001/0002/0003/0104/0105/0201/020C/020E/0301`，发布 `RefereeState` |
| 自主决策与主动指令 | 已实现 | 易伤/密码/装甲加固决策，发送 `0x0121`、`0x0297`；伪串口回归通过 |
| 无线电扩展状态 | 已实现 | `0x0A02~0x0A06` 解析为 `RadioState` 与密钥消息 |
| 实场验证 | **部分完成** | 实机采图 + 新图 GICP 对齐通过；移动轨迹精度、官方场地、相机/融合与新 map 的坐标一致性、识别准确率、断线恢复仍待验 |

---

## 2. 目录结构

```text
src/
├── lidar/
│   ├── localization/          # T_map_lidar：fixed / external / gicp
│   │   ├── config/et3.yaml     # 全局运行配置
│   │   ├── config/RM2026.pcd  # 当前 GICP 地图（2026-12-01 采图替换）
│   │   └── config/backup/     # 旧 RM2026.pcd / 旧配置备份
│   ├── foreground_Kdtree/     # 背景差分、双频前景
│   ├── cluster/               # 双频聚类与尺寸筛选
│   ├── kalman_filter/         # 雷达轨迹关联、确认、输出
│   └── radar_common/          # 共享消息与工具头文件
├── camera/
│   ├── pipeline/              # 宿主 C++：Aravis + YOLO + ByteTrack + PnP
│   │   ├── config/camera_pipeline.yaml
│   │   ├── include/ src/ third_party/ models/
│   ├── bridge/                # 容器桥：state.json → 相机观测；camera_radio.launch
│   └── calibration/           # 内/外参标定工具
│       ├── config/laboratory.yaml
│       └── data/              # intrinsics / extrinsics / lidar_extrinsics / 合并 profile
├── interface/
│   ├── vision_interface/      # 相机观测、融合结果、MatchInfo
│   └── radio_interface/       # T-DT 风格无线电 Position
├── radio/
│   └── serial_receiver/       # 只读无线电接收 + referee_link 裁判收发/决策
└── fusion/
    └── kalman_filter/         # 相机-激光雷达-无线电融合

scripts/                       # 容器、相机流程、标定、采图、启动入口
  ├── lidar-capture.sh         # 雷达采图/建图入口（编译 + 启动 mapper + GUI）
  ├── lidar_capture.py         # 英文 PyQt5 建图前端
  ├── lidar_capture_mapper.cpp # 增量 GICP 建图节点（可输出位姿日志）
  ├── camera-lidar-calibration.sh    # 手眼标定入口（采图 + 求解）
  └── camera_lidar_calibration.py    # 棋盘 PnP、时间同步、手眼求解、profile 写回
tests/                         # 集成测试、相机标定、手眼标定测试
docker/                        # compose 与串口挂载
.logs/lidar_capture/           # 采图输出：PCD / YAML / PNG（Git 忽略）
.logs/camera_lidar_calib/      # 手眼标定：棋盘 CSV / 雷达位姿 CSV（Git 忽略）
```

所有新建/移植文件开头都注明了参考来源；复制自 `radar_station` / T-DT 的代码在注释中标注了原路径。

---

## 3. 数据流

![定位流程示意图，融合异常时回退到单目相机](docs/position-flow.svg)

[编辑流程图（draw.io）](docs/position-flow.drawio) · [软件架构总图](docs/software-architecture.svg) · [各模块输入输出图](docs/module-io.svg)

总图按当前 `camera_lidar` 配置绘制，虚线表示可选串口链路。输入输出图按模块列出 ROS 话题、消息类型、共享文件和坐标单位。相对话题名默认以 `/radar/` 为前缀。

```text
/ws_points_raw (ws_scan)
  → localization: T_map_lidar，固定 / 外部 / GICP；背景（实时采集或场地 PCD）
      → /radar/cloud_map
          → foreground_Kdtree: 背景差分、双频前景
              → cluster: 聚类与尺寸筛选
                  → kalman_filter: 关联、确认、实测位置输出
                      → /radar/tracks

宿主海康相机
  → et3_camera_pipeline: YOLO 车辆/装甲板 + ByteTrack + PnP
      → .logs/camera/state.json
          → et3_camera_bridge: /radar/camera/observations

无线电串口（只读）
  → serial_receiver: /radar/radio/position, field_positions, match_info,
                     match_status, match_result

/radar/tracks + /radar/camera/observations + /radar/radio/position
  → fusion: 无线电优先 → 相机+雷达 → 仅相机/仅雷达
      ├─ /radar/fusion/targets
      ├─ /radar/fusion/markers
      └─ referee_link: 裁判下行/状态/决策 + 0x0305/0x0121/0x0297（独立串口）
```

采图/建图是独立工具，不参与在线链路：

```text
/ws_points_raw (ws_scan)
  → lidar_capture_mapper: 增量 GICP 拼接、体素稳定过滤
      → .logs/lidar_capture/*.pcd
          → 可替换 localization.gicp_map_pcd（config/RM2026.pcd）
```

> 静态背景 `/radar/background` 由 `et3.yaml` 的 `localization.background_source` 决定：
> 默认 `live` 在配准成功后用实时扫描现场采集 `background_duration` 秒（默认 4 s）；
> `map_pcd` 直接加载 `background_pcd`（默认与 GICP 相同的 `config/RM2026.pcd`）作为背景。
> `live` 模式的背景和 GICP 地图不是同一个点云。

---

## 4. 运行

桌面用户可执行 `./control.sh` 打开统一控制台，或用 `./control.sh --install` 安装当前用户的应用菜单入口。启动、建图、标定、检查、日志与耗时统计见 [控制台使用说明](RUN2.md#0-桌面控制台)。按 F12 可以保存当前控制台截图。

脚本速查、采图 PCD 导入和后续处理见 [RUN2.md](RUN2.md)。最短流程：

```bash
cd /home/mindu/ET3_CA016

# 首次：相机标定
./scripts/camera_calibration.py capture
./scripts/camera_calibration.py intrinsics
./scripts/camera_calibration.py reference
./scripts/camera_calibration.py extrinsics
./scripts/camera_calibration.py import

# 编译并启动
./scripts/container.sh build
./start.sh

# 状态 / 停止
./start.sh status
./start.sh stop
```

当前 `et3.yaml` 的 `localization.mode` 为 `gicp`，`gicp_map_pcd` 指向已替换的 `config/RM2026.pcd`；
原图与旧配置备份在 `src/lidar/localization/config/backup/`。

开机时保持雷达静止，目标区清空到背景采集完成（GICP 配准后约 4 秒）。`./start.sh` 默认启动 RViz 和 Qt 监控界面，`stop` 同时关闭监控界面。只看雷达时用 `./start.sh --no-camera`。

常用选项：

```bash
./start.sh --headless          # 不开 RViz 和 Qt 监控界面
./start.sh --no-camera         # 只跑激光雷达
./start.sh restart --no-build  # 不重新编译，重启并重新加载背景
```

### 雷达采图 / 建图

```bash
./scripts/lidar-capture.sh              # 编译并启动建图节点 + 英文界面
./scripts/lidar-capture.sh check        # 只检查 /ws_points_raw 是否有点云
./scripts/lidar-capture.sh status
./scripts/lidar-capture.sh stop         # 停止（不保存）
```

- 没有点云时会尝试用原雷达驱动 `radar.sh up` 拉起；不想自动启动就加 `--no-driver`。
- 界面里点 **Start mapping**，缓慢移动雷达覆盖场地；点 **Save map PCD** 保存。
- 输出：`.logs/lidar_capture/lidar_map_*.pcd`，同目录还有 `.yaml`（元数据）和 `.png`（视图截图）。
- 过滤参数：体素必须在至少 `--min-hits` 帧（默认 3）出现、且首末观测跨度至少
  `--min-span` 秒（默认 1.5）才保留；路过的人会被剔除，长时间站着不动的人可能保留。
- 保存的 PCD 在 `map` 帧。替换 `src/lidar/localization/config/RM2026.pcd` 前先备份，
  然后保持 `localization.mode: gicp` 即可作为 `gicp_map_pcd` 使用。
- 首次运行会在容器内编译 `lidar_capture_mapper.cpp`（约 10–20 s），日志：
  `.logs/live/lidar_capture_mapper_build.log`。

### 链路模式

`et3.yaml` 的 `fusion:` 段：

```yaml
fusion:
  input_mode: camera_lidar   # 当前仓库配置：相机 + 雷达（+ 可选无线电）
  # input_mode: camera_radio # 相机 + 无线电，无雷达链路
```

修改后直接运行 `./start.sh`：

- `camera_lidar`：原雷达链路（当前 GICP 地图在该模式下生效）；
- `camera_radio`：不启动雷达驱动和定位/前景/聚类/跟踪，启动 `camera_radio.launch`（相机桥 + 串口 + 融合）；也可直接运行
  `./scripts/start-camera-radio.sh [start|restart|stop|status]`。
- 无线电有效时融合优先使用无线电，过期/缺失时使用相机。
- 日志：`.logs/live/camera_radio.log`；RViz 配置：`src/camera/bridge/rviz/camera_radio.rviz`。

当前配置是 `camera_lidar`，`./start.sh` 会跑雷达链路。只跑雷达链路可以用：

```bash
./scripts/container.sh launch rviz:=true \
  radio_receiver:=false referee_report:=false \
  camera_bridge:=false fusion:=false
```

分开调试：

```bash
./scripts/container.sh build
./scripts/container.sh launch rviz:=true
./scripts/container.sh shell
./scripts/container.sh test

./scripts/camera-pipeline.sh build|start|stop|restart|status|test
./scripts/camera-dashboard.sh start|stop|status
```

监控右侧默认显示 ET3 的实时扫描（`dashboard.minimap.source: live_cloud`）。驱动 `/scan_frame` 输出 `/ws_points_raw`，定位节点剔除无效回波和盲区点，将每帧转换到 `map` 后发布 `/radar/cloud_map`。RViz 和监控读取相同的扫描。点云过期 1 秒后监控清屏，重新收到新帧后恢复。红点是雷达轨迹，绿点是相机检测，黄圈是融合目标。控制台总览读取监控窗口生成的抽样预览。

`pcd_map` 保留静态地图查看功能，也可以切换到 `camera_frame` 或 `field_image`。在 `camera_radio` 模式，`live_cloud` 自动切换到场地图。测试用 `/qa/raw` 与实机话题分离。

**融合关联**。同帧同编号的相机观测只取一条，先比较装甲分类置信度，再比较车辆检测置信度。按雷达轨迹的 `last_seen` 查相机历史，默认时间差不超过 0.25 秒、距离不超过 0.9 米。匈牙利算法进行一对一分配，换轨代价为 0.10 米。短时失去相机时允许沿用原轨迹，仍受观测超时和漏检次数限制。滤波器缓存最近 40 次量测，迟到量测按时间插入并重算后续状态，重复的 `last_seen` 不会再次更新。无线电优先级不变。这些参数是起始值，需根据现场同步误差与标定质量验证。

两个串口：

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...      # 只读无线电
export ET3_REFEREE_TTY=/dev/serial/by-id/...    # 裁判上报
./start.sh
```

> 串口挂载已拆成 `docker/serial-radio.compose.yaml`（只读无线电，`:r`）和
> `docker/serial-referee.compose.yaml`（裁判口，`:rw`）。只设置 `ET3_RADIO_TTY`
> 或只设置 `ET3_REFEREE_TTY` 时只加载对应文件，可以单口启动；不设置任何串口变量时，
> `start.sh` 不会启动无线电/裁判节点，适合只有相机和激光雷达的实验室。
> `./scripts/verify-deploy.sh` 会校验四种挂载组合和工作区路径。
> 裁判下行解析仍未实现，但挂载与打开方式已为后续接收预留。

---

## 5. 坐标系与标定

### 坐标系

| 名称 | 定义 | 来源 |
| --- | --- | --- |
| `ws_scan` | 雷达自身坐标系 | 雷达驱动 frame_id |
| `map` | 融合与显示坐标系 | `localization` 的 `mode` |
| 官方赛场 | 裁判小地图坐标（厘米） | `0x0A01` / `0x0305` |
| 相机光学系 | X 右、Y 下、Z 前 | 相机外参 |

相机外参约定：

```text
p_camera = R * p_map + t
```

`world_rvec` / `world_tvec` 即 `R, t`，方向 `map → camera`，平移单位米。

### 雷达位姿三种模式

`et3.yaml` 的 `localization:` 段：

- `mode: fixed`：使用 `translation` 和 `rotation_rpy_deg`，变换
  `p_map = Rz(yaw)·Ry(pitch)·Rx(roll)·p_lidar + translation`。
- `mode: external`：等待 `/radar/localization/external_transform` 一次，锁定。
- `mode: gicp`：移植 T-DT 的自动配准：
  1. 加载 `gicp_map_pcd`（当前为 2026-12-01 采图替换的 `config/RM2026.pcd`，189,350 点）；
  2. 积累 `gicp_accumulate_frames` 帧；
  3. 按方位/俯仰栅格保留最远点，按 `gicp_crop_min/max` 裁剪，按 `gicp_voxel_size` 降采样；
  4. PCL GICP 配准，`fitness < gicp_fitness_threshold` 后锁定；
  5. 发布 `map ← ws_scan` 静态 TF；`background_source: live` 时之后才开始背景采集。

观察 GICP：

```bash
rostopic echo /radar/localization/gicp_fitness
rostopic echo /radar/localization/gicp_aligned
```

当前 `et3.yaml` 的 `localization.mode` 是 `gicp`，目标是采图替换后的 `config/RM2026.pcd`。
`map` 原点由该 PCD 决定，也就是**采图按下 Start 时雷达的位姿**；同一 PCD 不变则原点固定。
GICP 收敛后 `has_extrinsics_ = true`，单次运行内不再更新；配准完成后如果物理移动雷达，
需要重启重新配准。旧地图和旧配置备份在
`src/lidar/localization/config/backup/`。

> `background_source: live` 时，GICP 地图只参与配准，背景是配准成功后由实时扫描
> 现场采集 `background_duration` 秒（默认 4 s）得到的，二者不是同一个点云。
> `background_source: map_pcd` 时直接用 `background_pcd` 建背景，跳过实时采集，启动即可用，
> 参考 T-DT_Radar/src/lidar/dynamic_cloud 的场地点云 KD-tree 做法。

背景差分先检查当前格的一个真实背景点。只有实际距离在 `background_distance` 内才提前判为背景，
其余点继续查完整 KD-tree。大范围点云超出 PCL 的 32 位体素索引时，改用稀疏三维格计算重心。

低频簇默认开启 `cluster.compensate_low_motion`。至少 4 帧且每帧至少 3 个点时，
按各帧中心拟合平面匀速运动。拟合通过速度、位移和残差检查后，将点对齐到该簇最后一次观测，
再做尺寸筛选。拟合不可靠或补偿后框的水平对角线没有缩短时沿用原框。高频单帧不参与补偿。

### 相机-雷达手眼标定

参考点外参与手眼标定的棋盘位姿共用 PnP 求解器。共面参考点先转入局部平面，检查 IPPE 的两个解，
并与 SQPnP、迭代法的候选一起做 LM 精化。非共面点使用 EPnP 替代 IPPE。
按全点重投影 RMS 选择正深度解。手动选点超过验收门限时，若至少有 6 个点且 RANSAC
找到足够多的内点，终端会提示可疑点编号。验收仍检查全部点，失败时保留之前的标定文件。

手眼标定用于相机和雷达刚性连接、标定板固定、整体移动的场景，求
`p_lidar = X * p_cam` 的 `X = T_lidar_cam`。

```bash
# 1. 释放相机，启动雷达 mapper（输出位姿日志）并打开棋盘采集窗口
./scripts/camera-lidar-calibration.sh capture

# 2. 保持标定板固定，换到新姿态后停稳，确认整块棋盘入画
#    LiDAR: tracking 时点击 Steady / Capture（或按空格），看到 Saved #N (paired) 再移动
#    按 Q/ESC 结束；脚本会自动求解

# 3. 结果
#    src/camera/calibration/data/lidar_extrinsics.yaml
#    .logs/camera_lidar_calib/lidar_poses_*.csv / board_poses_*.csv
```

- 雷达位姿由 `lidar_capture_mapper` 的 `--pose-log` 输出（wall time + `T_map_lidar`），
  相机端使用 `data/intrinsics.yaml` 的内参和棋盘 `solvePnP` 得到 `T_cam_board`。
- 每一帧满足 `T_map_lidar * X * T_cam_board = T_map_board`（常数）；
  `cv2.calibrateHandEye` 求解眼睛在手上的 `T_cam2gripper`，即 `X = T_lidar_cam`。
- 输出包含样本数、棋盘重投影 RMS、`T_map_lidar X T_cam_board` 的一致性、
  相对运动跨度和两组独立求解的差异。结果通过质量检查后才写出。至少采集 8 组有效样本，建议采集 15 组以上不同姿态。
- 默认跳过雷达位姿日志开头 1 秒。相机优先用 Aravis 缓冲区的系统时间，雷达优先用点云头时间。
  配对默认要求前后雷达位姿距相机时间各不超过 0.10 秒。
- 默认只录入手动触发后通过棋盘检测、重投影检查并与雷达位姿配对的帧。
  窗口会实时显示雷达跟踪状态；若红色提示跳变或位姿断更，退回上一个正常的姿态，等跟踪恢复再点。
  要恢复移动中自动采样，使用 `capture --auto`。
- 只采数据：`capture --no-solve`；单独求解：
  `solve --board-data ... --lidar-poses ...`。
- 标定板尺寸/内参来自 `config/laboratory.yaml` 和 `data/intrinsics.yaml`（当前 11×8、2 cm）。
- **海康直连**：按原图方向标定，写回时不要加 `--camera-rotate-180`。
- **仅 ROS2 旋转输入**：`camera_pipeline.yaml` 设置 `camera.rotate_180: 1`（去畸变后旋转 180°，
  同时镜像主点）；手眼 `apply` 必须加 `--camera-rotate-180`，把 `X_raw` 转成倒装相机
  的约定 `X_rot = X_raw · Rz(180°)`。采集预览可加 `--rotate-180`，只影响显示/截图，
  棋盘 PnP 仍用原始像素。

可选的 profile 写回（会备份 `extrinsics.yaml` 和 `laboratory.yaml`）：

```bash
./scripts/camera-lidar-calibration.sh apply --yes \
  --lidar-map-pose 0 0 0 0 0 0
```

- 该命令把 `X` 转成项目相机流程的 `map → camera`（`p_camera = R p_map + t`），
  `map` 取指定运行位姿下的雷达系；`--lidar-map-pose` 是 `T_map_lidar` 的
  x y z roll pitch yaw（米/度），默认全零即 `map = lidar`。固定雷达站可以先跑一次
  雷达链路读 `/radar/extrinsics`，把实际站位填进来。
- 当前相机流程使用**固定的 map→camera**。如果运行中相机随雷达移动，需要把 `X`
  与实时 `T_map_lidar` 逐帧组合，现有相机流程没有做这一步；手眼结果本身仍然有效。
- 合成数据测试：`python3 tests/camera_lidar_calibration.py`。

### 当前标定文件状态（重要）

`src/camera/calibration/data/extrinsics.yaml` 和 `laboratory.yaml` 现在由相机-雷达
手眼标定写回（`source: lidar_hand_eye`），内参来自 `data/intrinsics.yaml`。现有旧文件缺少通过校验的外参质量指标，相机流程会保留图像检测，暂停地图投影。这些旧文件记录的坐标约定包括：

- 旧外参采用旋转 180° 的约定；海康直连使用新标定的未旋转外参；
- 固定雷达站的 `T_map_lidar`（写入时的 `--lidar-map-pose`）。

雷达站或相机安装姿态变化后需要重新 `apply`。`config/laboratory.yaml` 里的参考点仍是
旧数据，参考点法外参需要重新标定。`camera_pipeline.yaml` 的 `projection_height_m: 0.0`
仍按地面 z=0；新采图地图的 z=0 是雷达高度（当前图地面约 z=-2.6 m），使用相机目标投影前
要把 `projection_height_m` 改到地面高度。

当前 `RM2026.pcd` 是实验室采图，`map` **不是**官方赛场坐标，原点是采图起点。
相机参考点/外参、`camera_pipeline.yaml` 的 `projection_height_m`、`et3.yaml` 的 `fusion.field_to_map_*` 都是按旧地图/旧高度标定的；同时使用相机/融合前需要重新对应或标定。
采图地图的 z=0 是采图时雷达高度（当前图地面约在 z=-1.45 m），不是地面 z=0。
只跑雷达定位时不需要这些同步。

如果回到旧图：把 `config/backup/RM2026.pcd.20261201_220135` 和
`config/backup/radar.yaml.20261201_220135` 复制回原路径即可。

---

## 6. 话题

| 话题 | 内容 |
| --- | --- |
| `/ws_points_raw` | 雷达驱动原始点云（输入） |
| `/radar/cloud_map` | 转到 `map` 的点云 |
| `/radar/background`、`/radar/background_ready` | 静态背景与就绪标志 |
| `/radar/foreground/high`、`/radar/foreground/low` | 双频前景 |
| `/radar/detections/high`、`/radar/detections/low` | 聚类观测框 |
| `/radar/tracks` | 激光雷达实测轨迹 |
| `/radar/markers/high`、`/low`、`/tracks` | 激光雷达 RViz 标记 |
| `/radar/extrinsics` | 发布的 `T_map_lidar` |
| `/radar/localization/gicp_fitness`、`gicp_aligned` | GICP 配准状态 |
| `/lidar_capture/cloud`、`/lidar_capture/pose`、`/lidar_capture/status` | 采图建图的点云、位姿、状态 |
| `/lidar_capture/enable`、`/lidar_capture/reset` | 开始/暂停采图、清空地图 |
| `/lidar_capture/save` | `std_srvs/Trigger`：保存稳定地图 PCD |
| `/radar/camera/observations` | 相机逐目标观测（map 米） |
| `/radar/radio/position` | T-DT 6 槽敌方位置（厘米） |
| `/radar/radio/field_positions` | 官方 `0x0A01` 原始场地快照 |
| `/radar/radio/match_info` | 己方颜色 / 比赛时间 |
| `/radar/radio/match_status`、`match_result` | `0x0001` / `0x0002` |
| `/radar/radio/status` | 无线电链路诊断 |
| `/radar/fusion/targets` | 12 槽融合结果（位置、速度、来源、观测龄） |
| `/radar/fusion/markers` | 融合结果 RViz 标记 |
| `/radar/referee_link/state` | 比赛状态汇总（血量、易伤、密钥、标记、飞镖等） |
| `/radar/referee_link/status` | 裁判链路诊断与未支持命令记录 |
| `/radar/referee_link/markers` | 官方赛场坐标显示 |
| `/radar/referee_link/interaction` | 收到 `0x0301` 机器人交互 |
| `/radar/referee_link/armor_fortify_request` | 请求装甲加固（counter + 中心点） |
| `/radar/radio/state` | 无线电 `0x0A02~0x0A05` 扩展状态 |
| `/radar/radio/password` | 无线电 `0x0A06` 密钥 |

---

## 7. 配置

| 文件 | 作用 |
| --- | --- |
| `src/lidar/localization/config/et3.yaml` | 全局运行配置：`map`/`ws_scan`、雷达位姿/背景/前景/聚类/跟踪、融合、相机桥、无线电、裁判、监控界面 |
| `src/camera/pipeline/config/camera_pipeline.yaml` | 相机采集、模型、标定文件、输出目录 |
| `src/camera/calibration/config/laboratory.yaml` | 棋盘、内参、外参参考点、自动拍摄参数 |
| `docker/compose.yaml`、`docker/serial-radio.compose.yaml`、`docker/serial-referee.compose.yaml` | 容器与独立串口挂载 |

所有时间参数单位为秒，距离单位为米，角度单位为度；YAML 中有逐项注释。

采图/建图参数见 `./scripts/lidar-capture.sh --help`（`--min-hits`、`--min-span`、
`--map-voxel`、`--match-voxel`、`--max-range` 等）。

---

## 8. 测试与验证

当前仓库内已执行并通过：

```bash
./scripts/container.sh test          # ROS 集成测试，独立 Master
/usr/bin/python3 tests/camera_calibration.py
python3 tests/camera_lidar_calibration.py   # 手眼标定合成数据
```

可选的 EGA 点云基准在装有 PCL 和 ROS 2 Jazzy 的宿主机运行。按时间顺序读取最多 145 帧，
用前 20 帧生成 3 cm 体素背景，其余帧对照完整 KD-tree，逐点检查 18 cm 阈值下的前景分类。
计时只覆盖背景查询，不评估检测准确率或整条 ROS 链路的延迟。可用 `--frames 1000` 延长回放。

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p .logs
g++ -std=c++17 -O3 -Isrc/lidar/radar_common/include tests/lidar_background.cpp \
  $(pkg-config --cflags --libs pcl_filters pcl_kdtree) -o .logs/lidar_background
bag="$HOME/EGA_Radar_Algorithm/recordings/replay_sample/rosbag_livox_lidar/rosbag_livox_lidar_0.db3"
set -o pipefail
/usr/bin/python3 tests/ega_lidar.py "$bag" | .logs/lidar_background
```

集成测试覆盖：

- 雷达背景、前景、聚类、双频去重、低频移动补偿与抖动回退、确认、漏检保持与超时；
- 固定/外部雷达外参；
- GICP 自动定位（合成场地点云恢复 `T_map_lidar`）；
- 无线电帧拆包、CRC、`0x0201` 蓝/红双方颜色、`0x0A01` 六槽映射；
- 相机桥空场冷启动、四格阵营映射、共有类别 254、`class_id=-1` 混合帧、观测时间戳过期；
- 实机海康空场运行：`state.json` 持续更新、观测时间保持 0、桥连续发布空数组；
- 双频确认在 KF 开启/关闭/省略三种配置下都只确认一条轨迹；
- 跨源一对一匹配、同帧重复身份、延迟到达与按序到达的一致性、旧帧去重；
- 雷达内部 KF 开启/关闭两种模式都能确认并发布轨迹；
- 相机桥类别映射与快照超时；
- 融合优先级、来源超时、连续漏检帧数；
- `camera_radio` 模式忽略激光雷达轨迹、无线电优先于相机；
- 融合结果 `0x0305` 精确字节上报；
- 裁判下行 `0x0003/0x0105/0x020C/0x020E` 汇总到 `RefereeState`；
- 计时易伤触发后发送 `0x0121`，`0x0A06` 密钥与装甲加固请求进入后续 `0x0121`；
- `0x0297` 向哨兵发送对方位置；
- 无线电 `0x0A02~0x0A06` 状态与密钥。

采图/建图验证（独立于集成测试）：

- 合成移动场景（移动雷达 + 横向行人）：墙面体素覆盖率 99.9%，行人残留 0 点，位姿误差 <1 cm；
- 实机采图生成 189,350 个稳定点（542 帧），建图 GICP fitness 0.0072；
- 项目 localization 加载替换后的 `RM2026.pcd`，实测 `/radar/localization/gicp_aligned = True`；
- 采图 GUI 的启动、保存服务（PCD + YAML + PNG）离屏联调通过。

标定测试覆盖：

- 实时棋盘角点叠加；
- 自动拍摄条件；
- 内参求解；
- 共面/非共面外参、SQPNP、误点拒绝；
- YAML 一键导入与失败回滚；
- 相机-雷达手眼标定：合成 `T_map_lidar/T_cam_board` 恢复 `T_lidar_cam`，
  并验证 `apply` 写回的 `map -> camera` 等于 `X^-1`。

已做但尚未自动化的验证：

- 宿主机海康 MV-CA016-10UC 实际取帧、写出 `.logs/camera/state.json`；
- 相机流程加载标定文件后 `calibrated: true`。

**未验证**：实机移动采图的轨迹精度（无外部真值）、官方场地外参/GICP、相机/融合与
新采图 `map` 的坐标一致性、相机-雷达手眼实机标定、相机模型识别准确率、满负载 10Hz
性能、长时间断线恢复。

---

## 9. 已知缺口与未完成项

对照 `radar_station_2027/messenger.cpp`，本轮已实现：

- 裁判下行 `0x0001/0002/0003/0104/0105/0201/020C/020E/0301`；
- `RefereeState` 比赛状态汇总与链路诊断；
- 计时/血量/飞镖触发的易伤计数、密钥重试、装甲加固请求；
- `0x0121` 自主决策、`0x0297` 哨兵位置、`0x0305` 小地图；
- 无线电 `0x0A02~0x0A06` 与密钥消息。

仍未完成/待验证：

1. **无线电短帧 `rf_tx_frame`**：无线电口按规定只读，本节点不发送；如后续硬件允许写，需要单独通道。
2. **真实裁判设备**：伪串口回归通过，真实裁判系统的联通性、字节时序和比赛结果未验证。
3. **非空真实融合**：实验室没有测试车，带身份和位置真值的融合、移出/再出现仍待验。
4. **实场标定与 GICP**：当前外参仍是模拟值；`RM2026.pcd` 已替换为实验室采图（非官方场地）。
   实机移动采图精度、官方场地配准、相机/融合与新 `map` 的坐标系一致性仍待验。
5. **工程化**：原始数据录制/回放、看门狗、TensorRT 不兼容引擎恢复、操作面板。
6. **T-DT 差异项**：完整 `MatchInfo`、`RadarWarn/Radar2Sentry`、按区域投影高度、数字分类器等，按实际需要选做。
7. **相机-雷达手眼**：模块与合成测试完成，尚未在实机刚体上采数据；相机流程仍是固定
   map→camera，移动刚体时需要逐帧组合 `X` 与实时 `T_map_lidar`。

---

## 10. 开发记录

* **11月19日**：划分架构，接入基础雷达代码。
* **11月20日**：独立工程目录，核心雷达链路联调。
* **11月21日**：宿主相机检测与容器桥接；相机-激光雷达-无线电融合；无线电己方颜色；
  融合结果裁判小地图上报；相机标定工具增强；GICP 雷达位姿模式移植。
* **12月1日**：新增雷达采图/建图工具（增量 GICP、英文 Qt 界面、走动人员过滤）；
  用采图 PCD 替换 `RM2026.pcd`，项目 localization 实测 GICP 对齐。
* **12月2日**：整理采图地图的坐标系与背景机制（`map` 原点=采图起点；
  `/radar/background` 为配准后实时采集）。
* **12月3日**：新增相机-雷达手眼标定（mapper 位姿日志 + 棋盘 PnP +
  `cv2.calibrateHandEye`），提供采集/求解/写回 profile 入口和合成测试。
