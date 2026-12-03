<!-- 来源：根据当前仓库的 start.sh、scripts/container.sh、scripts/camera-pipeline.sh、scripts/camera_calibration.py、referee_link.py、fusion.yaml 和已执行的测试整理。 -->

# 运行说明（RUN）

本文按当前仓库的实际状态编写。命令默认在仓库根目录执行：

```bash
cd /home/mindu/ET3_CA016
```

如果仓库在别的路径，把上面的目录换成实际路径即可；容器挂载使用相对路径，不依赖本机绝对目录。

---

## 1. 快速开始

链路模式由 `src/fusion/kalman_filter/config/fusion.yaml` 的 `input_mode` 决定：

```yaml
input_mode: camera_lidar   # 相机 + 雷达（+ 可选无线电）
# input_mode: camera_radio # 相机 + 无线电，无雷达；无线电优先
```

修改后直接运行 `./start.sh`，入口会自动选择对应链路。

```bash
./scripts/container.sh build     # 第一次或改 C++ 后
./start.sh                       # 按 YAML 模式启动
./start.sh status                # 查看状态
./start.sh stop                  # 停止本工程链路（保留驱动）
```

首次使用必须先导入相机标定，否则相机位置为 `null`，融合不会使用相机观测：

```bash
./scripts/camera_calibration.py status
./scripts/camera_calibration.py import   # 已有内参/外参文件时
```

---

## 2. 前置条件

### 宿主机

- Docker / Docker Compose。
- 桌面环境（要打开 RViz 时）。
- NVIDIA GPU、CUDA、TensorRT；相机检测在宿主机运行，需要 `OpenCV`、`Aravis 0.8`。
- 海康 USB3 相机（当前验证型号 MV-CA016-10UC）。
- Python 3、`cv2`、`numpy`、`yaml`、`gi`（Aravis 标定采集用）。
- 外部雷达驱动工程：默认 `/home/mindu/radar/radar_docker`；换机时用 `ET3_RADAR_DOCKER` 指定。

### 容器

- 镜像：`radar-et3:noetic`（ROS Noetic、雷达驱动、PCL、Eigen、RViz）。
- 工作区挂载到容器 `/work/et3_ws`，使用相对路径，跟随仓库所在目录。

### 常用环境变量

| 变量                       | 作用                               | 默认                             |
| -------------------------- | ---------------------------------- | -------------------------------- |
| `ET3_RADIO_TTY`            | 只读无线电设备；设置后启动接收节点 | 未设置                           |
| `ET3_REFEREE_TTY`          | 裁判读写设备；设置后启动裁判链路   | 未设置                           |
| `ET3_RADAR_DOCKER`         | 外部雷达驱动工程目录               | `/home/mindu/radar/radar_docker` |
| `ET3_ROS_MASTER_URI`       | 一键启动使用的 ROS Master          | `http://127.0.0.1:11321`         |
| `ET3_CAMERA_READY_TIMEOUT` | 相机等待新快照的秒数               | `45`                             |
| `ET3_CAMERA_BUILD_JOBS`    | 宿主相机程序编译并行度             | `2`                              |
| `ET3_SOFTWARE_RENDERING`   | 设为 `0` 关闭 RViz 软件渲染        | `1`                              |
| `ET3_DIALOUT_GID`          | 串口设备所属组 GID                 | `20`                             |
| `ET3_TEST_PORT`            | 集成测试使用的独立 Master 端口     | `11339`                          |

### 设备占用

同一时刻只能有一个程序打开海康相机。**运行标定前先停止相机检测**：

```bash
./scripts/camera-pipeline.sh stop
```

---

## 3. 首次标定

### 3.1 查看当前缺什么

```bash
./scripts/camera_calibration.py status
```

会显示内参、外参参考图、世界参考点、外参文件和合并文件的路径与状态，并给出下一步命令。

### 3.2 相机内参

```bash
./scripts/camera_calibration.py capture
./scripts/camera_calibration.py intrinsics
```

- `capture` 预览会实时画棋盘角点和连线；找到完整棋盘后自动保存，默认每 1 秒一张、共 90 张，拍满自动结束。
- 棋盘规格、单格边长、曝光、帧率、预览/检测宽度都在
  `src/camera/calibration/config/laboratory.yaml` 的 `capture` / `intrinsics` 段。
- 当前配置为 11×8 内角点、2 cm 单格；如果实际板子不同，先改 `board_columns`、`board_rows`、`square_size_meters`。
- 重新采集前建议清空 `src/camera/calibration/data/board/` 旧图。
- `intrinsics` 读取同分辨率、不同姿态的棋盘图，生成 `data/intrinsics.yaml`，并打印有效视图数和重投影误差。

### 3.3 相机外参

1. 保存参考图：

```bash
./scripts/camera_calibration.py reference
```

调整相机视野，让实验室参考点清晰可见；空格或回车保存到 `data/reference.png`，Q 取消。

2. 编辑 `src/camera/calibration/config/laboratory.yaml`，按**点击顺序**填写参考点在 lidar `map` 坐标系下的坐标，单位米：

```yaml
extrinsics:
  world_points_meters:
    - [0.0, 0.0, 0.0]
    - [2.0, 0.0, 0.0]
    - [2.0, 1.5, 0.0]
    - [0.0, 1.5, 0.0]
```

至少 4 个、建议 6 个以上；有不同高度的点会更稳定。YAML 不允许 Tab 缩进。

3. 运行外参标定：

```bash
./scripts/extrinsic_calibration.sh
# 等价于 ./scripts/camera_calibration.py extrinsics
```

- 点选窗口可自由缩放；左键依次点参考点，右键/退格撤销，回车确认，Q 取消。
- 顶部显示下一个点的 map 坐标；刚点击的点显示像素和 map 坐标；`ROI (4x)` 跟随鼠标放大。
- 成功后打印逐点重投影误差，并自动更新相机流程读取的合并文件
  `src/camera/calibration/data/laboratory.yaml`，不需要再手动 `import`。

### 3.4 当前标定文件是模拟外参（重要）

`src/camera/calibration/data/extrinsics.yaml` 和合并文件当前包含一组“相机在 map 原点上方 3 米、镜头垂直向下”的**模拟外参**，只用于验证数据通路。它会让 `state.json` 的 `calibrated` 为 `true`，但位置没有实际意义。接实机验证位置前必须按 3.3 重新标定，或替换为自己的外参文件后执行：

```bash
./scripts/camera_calibration.py import
```

### 3.5 雷达位姿（可选）

`src/lidar/localization/config/radar.yaml` 的 `localization.mode` 有三种：

| 模式       | 含义                                                                                            |
| ---------- | ----------------------------------------------------------------------------------------------- |
| `fixed`    | 使用 `translation` + `rotation_rpy_deg`；默认全零表示 `map = ws_scan`（雷达坐标系）             |
| `external` | 等待一次 `/radar/localization/external_transform`（`TransformStamped`，父 `map`、子 `ws_scan`） |
| `gicp`     | 自动配准到 `gicp_map_pcd`（默认 `config/RM2026.pcd`，来自 T-DT），收敛后发布 `map <- ws_scan`   |

实验室常用：

- 只有相机和雷达、没有场地点云：保持 `fixed` 全零，相机参考点按雷达坐标系测量。
- 想验证自动配准：

```yaml
localization:
  mode: gicp
  gicp_map_pcd: config/RM2026.pcd
  gicp_initial_translation: [0.0, 0.0, 0.0]  # 可选粗初值，米
  gicp_initial_rpy_deg: [0.0, 0.0, 0.0]      # 可选粗初值，度
```

```bash
rostopic echo /radar/localization/gicp_fitness
rostopic echo /radar/localization/gicp_aligned
```

`gicp_aligned: true` 后才会发布 TF；`background_source: live` 时之后才开始背景采集，
`background_source: map_pcd` 时背景已在启动时从 `background_pcd` 加载完毕。使用 `RM2026.pcd` 时 `map` 是官方赛场坐标，相机参考点也要按赛场坐标填写。

### 3.6 模型

```bash
./scripts/verify-models.sh
```

校验 `src/camera/pipeline/models/` 下的 ONNX/engine 与 `SHA256SUMS`。模型文件被 Git 忽略，换机时需要从 `radar_station/models` 复制：

```bash
cp /home/mindu/radar_station/models/{car,armor}.{onnx,engine} \
   src/camera/pipeline/models/
```

如果 engine 与当前 TensorRT 不兼容，先备份/删除对应 `.engine`，再次启动会从 ONNX 重新生成（首次较慢）。

---

## 4. 一键启动与停止

```bash
./scripts/container.sh build     # 首次或修改 C++/消息后
./start.sh
```

`start.sh` 依次执行：

1. 检查/恢复雷达专用网卡与直连路由；
2. 停止旧的工程链路，按需重新编译容器内 ROS 节点；
3. 启动或复用外部雷达驱动，等待真实点云；
4. 启动本工程 ROS 链路（定位、前景、聚类、跟踪、串口、融合、桥）；
5. 启动宿主相机流程，等待新的 `state.json`；
6. 检查容器相机桥是否发布观测；
7. 打开 RViz（未加 `--headless` 时）。

启动检查通过后脚本退出，链路在后台继续运行。

### 常用参数

```bash
./start.sh --headless            # 不开 RViz
./start.sh --no-camera           # 只跑激光雷达，不启动相机
./start.sh --no-build            # 不重新编译
./start.sh restart --no-build    # 不编译，重启并重新加载背景
./start.sh status                # 驱动、容器、相机快照与链路检查
./start.sh stop                  # 停止相机和 ROS 链路，保留雷达驱动
```

### 串口节点如何启用

`start.sh` 根据环境变量决定是否启动串口节点：

| 环境变量               | 启动的节点                                  |
| ---------------------- | ------------------------------------------- |
| 都不设置               | 不启动无线电接收和裁判节点（只有相机+雷达） |
| 只设 `ET3_RADIO_TTY`   | 只启动无线电只读接收                        |
| 只设 `ET3_REFEREE_TTY` | 只启动裁判读写链路                          |
| 两个都设               | 接收 + 裁判完整启动                         |

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...
export ET3_REFEREE_TTY=/dev/serial/by-id/...
./start.sh
```

两个变量指向同一设备时启动脚本会拒绝。Compose 挂载：无线电 `:r`（只读），裁判口 `:rw`（读写）。

> 手动 `./scripts/container.sh launch` 不会根据环境变量推导串口节点，默认两个都启动；只调试无串口链路时显式传：
> `./scripts/container.sh launch radio_receiver:=false referee_report:=false`

---

## 4.1 链路模式切换（YAML）

`src/fusion/kalman_filter/config/fusion.yaml`：

| `input_mode`   | 启动内容                                              | 说明                           |
| -------------- | ----------------------------------------------------- | ------------------------------ |
| `camera_lidar` | 雷达驱动 + 定位/前景/聚类/跟踪 + 相机桥 + 串口 + 融合 | 默认；雷达和相机共同参与       |
| `camera_radio` | 相机桥 + 串口 + 融合（无雷达、无驱动、无背景采集）    | 无线电有效时优先；否则使用相机 |

切换后重新运行：

```bash
./start.sh
```

`start.sh` 会读取该字段：

- `camera_lidar`：走原来的雷达链路；
- `camera_radio`：转交 `scripts/start-camera-radio.sh`，不检查雷达网卡/驱动/点云。

### camera_radio 模式

```bash
./start.sh                       # 自动选择
./start.sh --headless
./start.sh restart --no-build
./start.sh status
./start.sh stop
```

等价的独立入口：

```bash
./scripts/start-camera-radio.sh [start|restart|stop|status] [--headless] [--no-build]
```

- 串口节点仍按 `ET3_RADIO_TTY` / `ET3_REFEREE_TTY` 决定是否启动；都不设置时是纯相机链路。
- 融合优先级：无线电 > 相机。无线电缺失/过期时回退到相机。
- 相机类别到阵营的映射仍由 `camera_bridge.yaml` 决定；无线电槽位需要己方颜色，颜色来自 `0x0201`（无线电或裁判口），或 `fusion.yaml` / `camera_bridge.yaml` 的 `default_self_color`。没有裁判颜色时，把两处 `default_self_color` 设为 `0`（蓝）或 `2`（红）。
- 相机单帧 JPEG 快照在 `.logs/camera/frame-*.jpg`，可用于和融合标记对照。
- RViz 使用 `src/camera/bridge/rviz/camera_radio.rviz`，显示网格和 `/radar/fusion/markers`。
- 日志：`.logs/live/camera_radio.log`；编译日志：`.logs/live/camera_radio_build.log`。
- 不启动 `localization/foreground/cluster/kalman`，因此 `/ws_points_raw`、`/radar/tracks`、`/radar/localization/*` 不会出现；融合只输出 `SOURCE_RADIO` 或 `SOURCE_CAMERA`。

## 5. 分开调试

### 5.1 宿主相机流程

```bash
./scripts/camera-pipeline.sh build
./scripts/camera-pipeline.sh start     # 等到新的 state.json 才算成功
./scripts/camera-pipeline.sh status
./scripts/camera-pipeline.sh test      # ByteTrack 空帧/低置信度离线回归
./scripts/camera-pipeline.sh stop
```

- 相机进程在独立会话中运行，关闭启动终端后仍存活。
- `camera.source` 可在 `src/camera/pipeline/config/camera_pipeline.yaml` 选择 `aravis`（海康相机）或 `ros2`（订阅 `/camera_lidarstation`，消息类型默认 `sensor_msgs/msg/Image`）；ROS2 模式需要宿主机有 `rclcpp`/`sensor_msgs` 环境。
- `start` 最多等待 45 秒（`ET3_CAMERA_READY_TIMEOUT` 可改）直到 `state.json` 序号变化；失败会停止进程并打印本次日志。
- 空场时 `state.json` 的 `targets` 为空、`observation_timestamp_ms` 保持 0，这是正常的；桥会发布空观测数组。
- 日志：`.logs/camera/pipeline.log`；快照：`.logs/camera/state.json`。

### 5.1.1 Qt 相机 + 融合监控界面

```bash
./scripts/camera-dashboard.sh start
./scripts/camera-dashboard.sh status
./scripts/camera-dashboard.sh stop
```

- 在 `et3` 容器内用 PyQt5 运行，使用宿主 X11；需要先启动相机/融合链路。
- 左侧显示相机画面、检测框（`track_id`、类别映射后的 `B3/R3`、地图位置）。
- 右侧内容由 `src/camera/bridge/config/camera_dashboard.yaml` 的 `minimap.source` 决定：
  - `pcd_map`（当前配置）：渲染 `radar.yaml` 的 `localization.gicp_map_pcd`（当前为 `config/RM2026.pcd`，也可在 `minimap.pcd_path` 覆盖）；红色圆点是 `/radar/tracks` 的 LiDAR 轨迹，绿色圆点是 `state.json` 的相机检测位置。YOLO 检测框仍在左侧相机画面。
  - `camera_frame`：显示最新的 `.logs/camera/frame-*.jpg`，不读取 `field.jpg`。
  - `field_image`：用 `field.jpg` 显示场地小地图，叠加 `/radar/fusion/targets` 的融合位置和速度箭头。
- `lidar.track_topic` 可改红色轨迹话题；`camera.state_file` / `camera.frame_dir` 可改相机数据路径。
- `pcd_map` / `camera_frame` 在没有 ROS master 时也能打开（PCD 和相机帧从文件读取）；红色 LiDAR 轨迹需要 master 和 `/radar/tracks`，绿色相机位置需要相机流程更新 `state.json`。
- 日志：`.logs/live/camera_dashboard.log`。

`state.json` 关键字段：

| 字段                       | 含义                                   |
| -------------------------- | -------------------------------------- |
| `sequence`                 | 快照序号                               |
| `timestamp_ms`             | 写快照时间                             |
| `observation_timestamp_ms` | 最后一次真实目标观测的帧时间；空场为 0 |
| `calibrated`               | 是否加载到有效外参                     |
| `targets[].class_id`       | 装甲板模型类别；-1 表示未识别          |
| `targets[].position`       | map 坐标，米；`null` 表示无外参或无效  |

### 5.2 容器 ROS

```bash
./scripts/container.sh build
./scripts/container.sh launch          # 前台，Ctrl+C 停止本次 launch
./scripts/container.sh launch rviz:=true
./scripts/container.sh shell           # 已 source 好环境的容器终端
./scripts/container.sh stop            # 停止 camera/et3 容器
```

`radar.launch` 常用参数：

| 参数                       | 作用             |
| -------------------------- | ---------------- |
| `rviz:=true`               | 打开 RViz        |
| `radio_receiver:=false`    | 不启动无线电节点 |
| `referee_report:=false`    | 不启动裁判链路   |
| `camera_bridge:=false`     | 不启动相机桥     |
| `fusion:=false`            | 不启动融合       |
| `config:=/path/radar.yaml` | 换雷达配置       |
| `namespace:=radar`         | 改命名空间       |
| `rviz_config:=...`         | 指定 RViz 配置   |

裁判场地视图：

```bash
./scripts/container.sh launch rviz:=true \
  rviz_config:=/work/et3_ws/src/radio/serial_receiver/rviz/referee.rviz
```

VS Code 开发容器（可选）：

```bash
./open-vscode.sh
```

### 5.3 标定工具

```bash
./scripts/camera_calibration.py status
./scripts/camera_calibration.py capture
./scripts/camera_calibration.py intrinsics
./scripts/camera_calibration.py reference
./scripts/camera_calibration.py extrinsics
./scripts/camera_calibration.py import
```

参见第 3 节。重新标定前停止 `camera-pipeline`。

---

## 6. 串口与裁判链路

### 6.1 只读无线电接收

`serial_receiver` 打开 `ET3_RADIO_TTY` 映射的 `/dev/ttyUSB0`（只读），解析：

- `0x0A01`：6 槽敌方位置（T-DT `Position`）；
- `0x0A02`：血量；
- `0x0A03`：允许发弹量；
- `0x0A04`：队伍经济/增益；
- `0x0A05`：47 字节增益原始数据；
- `0x0A06`：密钥。

同时保留 `0x0001/0x0002/0x0201` 的兼容解析（如果它们出现在无线电口）。

### 6.2 裁判链路

`referee_link` 打开 `ET3_REFEREE_TTY` 映射的 `/dev/ttyUSB1`（读写），负责：

- 下行：`0x0001/0002/0003/0104/0105/0201/020C/020E/0301`；
- 状态汇总：`/radar/referee_link/state`；
- 主动发送：`0x0305` 小地图、`0x0121` 决策、`0x0297` 哨兵位置；
- 诊断：`/radar/referee_link/status`（含未支持命令）；
- 场地显示：`/radar/referee_link/markers`。

### 6.3 自主决策

相关参数在 `src/radio/serial_receiver/config/referee_map.yaml`：

```yaml
enable_decisions: true
double_vulnerability_timer_seconds: [300.0, 180.0]
double_vulnerability_outpost_hp: 1000.0
double_vulnerability_base_hp: 5000.0
dart_trigger_enabled: true
enable_sentry_positions: true
sentry_robot_number: 7
command_period_seconds: 0.10
sentry_period_seconds: 0.05
```

触发条件与参考 `messenger.cpp` 一致：

- 比赛阶段为 4 时，剩余时间低于 300/180 秒、己方前哨/基地血量低于阈值、飞镖目标切换；
- `0x020E` 的可易伤次数增加时递增发送计数；
- `0x0121` 的 `radar_cmd = min(本地触发计数, 可易伤次数)`；
- `0x0A06` 密钥到达后重试 3 次；密钥可更改时发送随机 6 字节密码；
- 非比赛阶段清零本地易伤计数。

### 6.4 装甲加固请求

向裁判链路发布 `ArmorFortify`，单位厘米：

```bash
rostopic pub -1 /radar/referee_link/armor_fortify_request \
  et3_serial_receiver/ArmorFortify \
  "{enabled: true, counter: 1, center_x_cm: 100, center_y_cm: 200}"
```

`counter` 单调递增；`enabled: false` 表示取消。下一条 `0x0121` 会携带该计数和中心点。

### 6.5 约束

- 无线电口按规定只读，参考工程的无线电短帧 `rf_tx_frame` **不由本工程发送**；`0x0A06` 需要由无线电链路本身提供。
- 裁判口的 `:rw` 与 `O_RDWR` 已就绪，但真实裁判设备的时序和联通性仍需现场验证。

---

## 7. 话题与日志

### 7.1 主要话题（命名空间默认 `/radar`）

| 话题                                               | 内容                        |
| -------------------------------------------------- | --------------------------- |
| `/ws_points_raw`                                   | 雷达原始点云（输入）        |
| `/radar/cloud_map`                                 | 转到 map 的点云             |
| `/radar/background`、`/radar/background_ready`     | 静态背景/就绪               |
| `/radar/foreground/high`、`/low`                   | 双频前景                    |
| `/radar/detections/high`、`/low`                   | 聚类观测                    |
| `/radar/tracks`                                    | 雷达实测轨迹                |
| `/radar/markers/high`、`/low`、`/tracks`           | 雷达 RViz 标记              |
| `/radar/extrinsics`                                | `T_map_lidar`               |
| `/radar/localization/gicp_fitness`、`gicp_aligned` | GICP 状态                   |
| `/radar/camera/observations`                       | 相机观测（map 米）          |
| `/radar/radio/position`                            | 无线电 6 槽位置（厘米）     |
| `/radar/radio/field_positions`                     | 官方 `0x0A01` 快照          |
| `/radar/radio/state`                               | 无线电扩展状态              |
| `/radar/radio/password`                            | `0x0A06` 密钥               |
| `/radar/radio/match_info`                          | 己方颜色/比赛时间           |
| `/radar/radio/match_status`、`match_result`        | 比赛状态/赛果               |
| `/radar/radio/status`                              | 无线电诊断                  |
| `/radar/referee_link/state`                        | 比赛状态汇总                |
| `/radar/referee_link/match_status`、`match_result` | 裁判链路解析的比赛状态/赛果 |
| `/radar/referee_link/status`                       | 裁判链路诊断                |
| `/radar/referee_link/interaction`                  | 收到 `0x0301`               |
| `/radar/referee_link/markers`                      | 官方场地显示                |
| `/radar/fusion/targets`                            | 12 槽融合结果               |
| `/radar/fusion/markers`                            | 融合 RViz 标记              |

在容器内查看：

```bash
./scripts/container.sh shell
rostopic echo /radar/fusion/targets
rostopic echo /radar/referee_link/state
rostopic echo /radar/referee_link/status
```

### 7.2 日志

| 路径                                | 内容                          |
| ----------------------------------- | ----------------------------- |
| `.logs/live/launch.log`             | 相机+雷达模式的一键启动日志   |
| `.logs/live/camera_radio.log`       | 相机+无线电模式的 ROS 日志    |
| `.logs/live/camera_radio_build.log` | 相机+无线电模式的容器编译日志 |
| `.logs/live/build.log`              | 一键启动的容器编译日志        |
| `.logs/camera/pipeline.log`         | 宿主相机流程日志              |
| `.logs/camera/state.json`           | 相机检测快照                  |
| `.logs/camera/pipeline.pid`         | 相机进程 PID                  |
| `.logs/tests/`                      | 集成测试各节点日志            |

---

## 8. 配置速查

| 文件                                                | 关键内容                                                                            |
| --------------------------------------------------- | ----------------------------------------------------------------------------------- |
| `src/lidar/localization/config/radar.yaml`          | `map`/`ws_scan`、雷达位姿、背景、前景、聚类、内部 KF                                |
| `src/camera/pipeline/config/camera_pipeline.yaml`   | 相机序列号/曝光/帧率、标定文件、模型、输出目录、`projection_point`                  |
| `src/camera/calibration/config/laboratory.yaml`     | 棋盘、内参、外参参考点、自动拍摄参数                                                |
| `src/camera/bridge/config/camera_bridge.yaml`       | `state.json` 路径、类别映射、超时                                                   |
| `src/fusion/kalman_filter/config/fusion.yaml`       | `input_mode`（camera_lidar/camera_radio）、来源超时、漏检帧数、融合门限、场地到 map |
| `src/radio/serial_receiver/config/radio.yaml`       | 无线电设备、波特率、重连、诊断                                                      |
| `src/radio/serial_receiver/config/referee_map.yaml` | 裁判链路设备、场地变换、上报周期、决策阈值                                          |

单位：时间秒、距离米、角度度；方差为 m²；裁判上报坐标厘米。

---

## 9. 测试与验收

```bash
./scripts/container.sh build          # 容器编译
./scripts/container.sh test           # ROS 集成测试（独立 Master）
./scripts/camera-pipeline.sh test     # ByteTrack 空帧/低置信度回归
/usr/bin/python3 tests/camera_calibration.py
./scripts/verify-models.sh            # 模型哈希
./scripts/verify-deploy.sh            # 工作区挂载 + 串口 Compose 组合
```

当前通过标准：

- 集成测试输出 `ALL INTEGRATION CHECKS PASSED`，包含 `camera_radio mode ignores lidar tracks` 和 `camera_radio mode uses radio position before camera`；
- `camera-pipeline.sh test` 输出 `PASS: bytetrack empty-buffer and low-confidence regression`；
- 标定测试输出 `PASS: ...`；
- 模型 4 个文件哈希匹配；
- 部署校验 5 项 PASS。

集成测试使用独立端口（默认 11339，`ET3_TEST_PORT` 可改），不会碰真实驱动和串口。

---

## 10. 常见问题

### 相机

- **`Camera not found` / 启动超时**：检查 `lsusb`、`arv-tool-0.8 list`、`/dev/bus/usb` 权限；程序会每秒重试，启动脚本默认 45 秒后失败。修改 `ET3_CAMERA_READY_TIMEOUT` 可延长。
- **相机被占用**：标定和相机流程不能同时运行；先 `camera-pipeline.sh stop`。
- **`state.json` 的 `position` 为 `null`**：没有加载有效外参；先完成第 3 节并 `import`。
- **`calibrated: true` 但位置明显错**：可能仍是模拟外参，或外参与雷达 `map` 不一致；重新标定并确认参考点坐标系。
- **空场没有目标**：正常；`targets` 为空、`observation_timestamp_ms=0`，桥发布空数组。
- **融合没有相机观测**：检查 `state.json` 序号是否推进、`/radar/camera/observations` 是否有消息、相机桥是否启动。
- **camera_radio 模式没有无线电位置**：需要 `0x0201` 给出己方颜色（或设置 `fusion.yaml` 的 `default_self_color`），否则无线电槽位无法映射；没有无线电时融合会只用相机。

### 启动/停止

- **启动完成后仍报“另一个启动/停止操作正在执行”**：检查是否有旧相机进程占锁；相机已用 `setsid` 并关闭锁 FD，正常情况下不会发生。可 `ps -ef | grep et3_camera_pipeline` 后手动停止。
- **一键启动失败但容器还在**：看 `.logs/live/launch.log` 和 `.logs/live/build.log`；`./start.sh stop` 清理。
- **换目录后编译了旧代码**：容器挂载使用相对路径；用 `./scripts/verify-deploy.sh` 检查挂载源是否指向当前仓库。

### 串口/裁判

- **串口打不开**：确认设备路径、`ET3_DIALOUT_GID`（默认 20）、设备权限；`/dev/serial/by-id/...` 比 `/dev/ttyUSB*` 稳定。
- **裁判不上报**：确认 `ET3_REFEREE_TTY` 与无线电不是同一设备；看 `/radar/referee_link/status` 和对应模式的日志（`launch.log` 或 `camera_radio.log`）。
- **不触发 `0x0121`**：需要 `game_progress==4`、已收到 `0x0201` 机器人编号、且满足易伤/密钥/加固条件；检查 `enable_decisions` 和 `/radar/referee_link/state`。
- **收不到 `0x0003/0x020C/0x020E`**：确认这些帧来自裁判口而不是无线电口；裁判口必须是 `:rw` 且节点以 `O_RDWR` 打开。
- **无线电只读**：不要尝试向无线电口写短帧；本工程不发送 `rf_tx_frame`。

### 雷达位姿

- **GICP 不收敛**：检查 `gicp_map_pcd` 是否存在、是否与现场一致；给 `gicp_initial_translation`/`gicp_initial_rpy_deg` 一个粗初值；用 `gicp_fitness` 观察。
- **`map` 与场地不一致**：`fixed` 全零表示 `map=ws_scan`；要用官方场地坐标，改 `radar.yaml` 或使用正确的 PCD，并同步相机参考点和 `fusion.yaml` 的 `field_to_map_*`。

### 模型

- **缺少模型**：`verify-models.sh` 会提示；从 `radar_station/models` 复制。
- **engine 不兼容**：备份/删除 `.engine`，重启会从 ONNX 重建；记录 TensorRT 版本。
- **识别不到车**：确认模型类别表 `camera_bridge.yaml` 与实际权重标签一致；当前 254 为两表共有，返回未知。

---

## 11. 当前限制

1. **相机外参仍是模拟值**：当前 `data/extrinsics.yaml` 为俯视 3 米的通路测试外参，必须重新标定后用于位置验收。
2. **真实裁判设备未验证**：裁判链路目前用伪串口完成回归，真实裁判系统的时序和联通性待现场验证。
3. **无测试车**：带身份和真值的非空融合、移出/再出现仍待验。
4. **无线电短帧**：无线电口只读，参考工程的 `rf_tx_frame` 未发送。
5. **工程化**：原始数据录制/回放、看门狗、TensorRT 不兼容引擎自动恢复、操作面板尚未完成。
6. **场地/配准**：`RM2026.pcd` 需与真实场地核对；GICP 实场收敛未验证。
7. **多高度区域**：当前只有全局 `projection_height_m` 和 `bottom_center/center` 锚点，未实现按区域取高度。

## 单独测试无线电和裁判串口

在项目根目录运行。首次使用或修改了 ROS 消息定义时，先执行 `./scripts/container.sh build`。

```bash
./scripts/container.sh test-serial
```

脚本位于 `tests/serial_io.py`。它在容器内启动独立的 ROS master、正式无线电接收节点和正式裁判收发节点。系统创建两对虚拟串口（PTY），每对的一端由测试脚本持有，另一端交给对应节点。写入一端的字节能从另一端读出，所以脚本既可以模拟设备发消息，也可以检查节点真正写出的字节。运行时无需相机、雷达或 USB 串口。

| 测试方向       | 脚本怎样模拟                                        | 通过条件                                                                                             |
| -------------- | --------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| 无线电 → ROS   | 将一帧固定的 `0x0A01` 位置数据拆成两段写入无线电口  | 收到的六槽坐标依次为 (100,200)、(0,0)、(300,400)、(500,600)、(0,0)、(700,800)，单位厘米              |
| 裁判系统 → ROS | 向另一串口写入 `0x0201` 身份帧                      | 裁判状态话题报告机器人 ID 9、红方                                                                    |
| ROS → 裁判系统 | 模拟融合模块发布四辆车的位置，例如地图上的 (1,2) 米 | 从裁判口读到首个 `0x0305` 小地图帧，全部 57 字节与固定参考样本相同，涵盖米转厘米、坐标顺序和校验字节 |

三项各打印一行 `PASS`，全部通过时命令退出码为 0。等待超时或数据不符时，脚本打印 `FAIL` 和失败环节，并以非零状态退出。参考帧来自仓库现有集成测试，预期值不依赖本次运行的节点编码器。无线电节点在项目中只接收。此测试覆盖串口软件链路，真实接线、设备波特率匹配和现场通信质量需要接入设备验证。

## 对接真实无线电与裁判设备

插入两个设备后，在宿主机项目根目录执行 `ls -l /dev/serial/by-id/`，按设备身份分别填写实际路径。首次使用时先执行 `./scripts/container.sh build`。联调期间这两个端口交给测试启动的项目节点，若整套工程正在使用它们，请先结束占用。

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/替换为无线电接收设备
export ET3_REFEREE_TTY=/dev/serial/by-id/替换为裁判系统设备
./scripts/container.sh test-serial-live --timeout 60
```

此入口启动临时容器和独立 ROS master，用项目的无线电接收、融合、裁判收发三个节点工作。两个宿主机设备分别映射到容器的 /dev/ttyUSB0 和 /dev/ttyUSB1。波特率读取 radio.yaml 和 referee_map.yaml，仓库默认均为 115200。联调范围是双口接收和小地图发送，测试启动配置关闭主动比赛指令和哨兵位置发送。

1. 让无线电设备提供真实位置广播，裁判系统提供真实下行数据（含本站身份）。脚本显示两个节点各自通过协议校验的帧数。仅显示 connected 表示已打开设备。
2. 项目融合节点接收有效无线电位置，裁判节点取得己方颜色和新鲜、可上报的位置后，按正式流程向裁判口发 0x0305。整帧写入成功才增加“小地图完整写出”计数。未收到位置、位置过期或阵营未知时，该计数可能一直为零。
3. 三项满足后显示 PASS，退出码为 0。到时未满足则退出码为 1。可同时查看裁判端小地图或接收日志确认对端接受了上报；本机写入计数只证明本机完成了写入。

该测试直接使用设备发来的数据。只想离线回归时才使用上一节的 test-serial。

分两种情况，不要混在一起：

| 用途                                                              | 需要先放场地点云 PCD 吗                              |
| ----------------------------------------------------------------- | ---------------------------------------------------- |
| **相机-雷达手眼标定** `camera-lidar-calibration.sh capture/solve` | **不需要**                                           |
| **项目 GICP 定位** `./start.sh`（`camera_lidar` 模式）            | **需要**，路径由 `radar.yaml` 的 `gicp_map_pcd` 指定 |

## 手眼标定不需要地图

标定用的是：

- 刚体移动时，采图 mapper 现场累积的 `T_map_lidar` 位姿序列；
- 相机对固定棋盘的 `solvePnP`。

mapper 会自己从 `/ws_points_raw` 建临时地图，完全不走 `RM2026.pcd`。标定求出来的 `X = T_lidar_cam` 与场地地图无关，换任何一张场地图都不影响。

## 跑项目定位才需要地图

`src/lidar/localization/config/radar.yaml` 里现在是：

```yaml
mode: gicp
gicp_map_pcd: config/RM2026.pcd
```

所以 `config/RM2026.pcd` 必须存在。当前状态：

- `src/lidar/localization/config/RM2026.pcd`：已经是 2026-12-01 采图得到的 189,350 点地图；
- 原官方图备份：`src/lidar/localization/config/backup/RM2026.pcd.20261201_220135`；
- 原官方图另一份：`/home/mindu/T-DT_Radar/config/RM2026.pcd`。

工作区里**没有名为 2027 的 PCD**。项目叫“2027 雷达站”，但工程原来用的地图文件叫 `RM2026.pcd`（来自 T-DT）。如果你说的“2027 那个 PCD”是另一张官方 2027 场地图，需要你自己把它放进来：

```bash
cd /home/mindu/ET3_CA016
# 先备份当前采图地图
cp src/lidar/localization/config/RM2026.pcd \
   src/lidar/localization/config/backup/RM2026.pcd.captured-$(date +%Y%m%d_%H%M%S)

# 放入 2027 地图（文件名随意，下面示例仍用 RM2026.pcd）
cp /path/to/2027_map.pcd src/lidar/localization/config/RM2026.pcd
```

或者不覆盖文件，直接把 `radar.yaml` 改成指向你的 2027 地图：

```yaml
gicp_map_pcd: /work/et3_ws/path/to/2027_map.pcd
```

然后 `./start.sh` 时雷达链路会加载它。注意：只要换 `gicp_map_pcd`，`map` 坐标系的定义就跟着换，相机参考点、`fusion.yaml` 的 `field_to_map_*` 以及 `apply` 时的 `--lidar-map-pose` 都要按这张新图重新对应。





 之前上一个任务激光雷达采图的脚本是什么来着

  Thought for 7s

上一个任务是 scripts/lidar-capture.sh，它负责雷达采图/建图；主要文件：

- scripts/lidar-capture.sh — 宿主机入口
- scripts/lidar_capture.py — 英文 PyQt5 建图界面
- scripts/lidar_capture_mapper.cpp — 增量 GICP 建图节点

常用命令：

cd /home/mindu/ET3_CA016

./scripts/lidar-capture.sh              # 启动建图窗口（默认）
./scripts/lidar-capture.sh status
./scripts/lidar-capture.sh stop         # 停止（不保存）

界面里点 Start mapping，缓慢移动雷达，点 Save map PCD。输出在：

.logs/lidar_capture/lidar_map_*.pcd
.logs/lidar_capture/lidar_map_*.yaml
.logs/lidar_capture/lidar_map_*.png

常用参数：

--min-hits 3       # 行人过滤严格度
--min-span 1.5     # 体素观测时间跨度
--map-voxel 0.06
--out-dir .logs/lidar_capture
--no-driver        # 不自动拉起雷达驱动

你之前最新采的那张是：

.logs/lidar_capture/lidar_map_20261201_215707.pcd   # 189,350 点

注意别和相机-雷达手眼标定的入口混淆，那个是：

./scripts/camera-lidar-calibration.sh capture
