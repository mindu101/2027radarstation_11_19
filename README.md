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
| 雷达位姿 `gicp` | 已实现 | 移植 T-DT 的 GICP 场地点云配准；合成场地点云测试通过 |
| 海康相机采集 + YOLO + ByteTrack + PnP | 已移植 | 宿主机运行；实机取帧验证过，场地精度未验证 |
| 相机内参标定 | 已实现 | 棋盘自动拍 90 张、逐点误差、YAML 导入 |
| 相机外参标定 | 已实现 | 参考点 PnP、SQPNP 共面点、误点检查、自动同步合并文件 |
| 相机观测桥（宿主 → 容器） | 已实现 | 轮询 `.logs/camera/state.json`，发布 ROS 观测 |
| 无线电只读接收 | 已实现 | `0x0A01` 位置、`0x0A02~0x0A06` 扩展状态与密钥；裁判下行由 `referee_link` 处理 |
| 雷达内部 KF 开关 | 已实现 | `kalman_filter.use_internal_kf`；默认 false，旧配置省略按 true |
| 单串口独立启动 | 已实现 | 无线电/裁判口分别挂载、分别启停 |
| 相机桥未知类别 | 已实现 | `class_id=-1` 可序列化；共有类别 254 返回未知 |
| 相机-激光雷达-无线电融合 | 已实现 | 无线电 → 相机+激光雷达 → 仅相机/仅雷达；合成测试通过 |
| 链路模式切换 | 已实现 | `fusion.yaml input_mode: camera_lidar / camera_radio`；`start.sh` 自动选择 |
| 相机+无线电模式 | 已实现 | 无雷达链路；无线电优先，相机回退；`camera_radio.launch` |
| RViz 显示 | 已实现 | 激光雷达、相机观测、融合结果标记 |
| 裁判 `0x0305` 小地图上报 | 已实现 | 从融合结果反变换到官方赛场坐标；精确字节测试通过 |
| 裁判下行与比赛状态 | 已实现 | `referee_link` 解析 `0x0001/0002/0003/0104/0105/0201/020C/020E/0301`，发布 `RefereeState` |
| 自主决策与主动指令 | 已实现 | 易伤/密码/装甲加固决策，发送 `0x0121`、`0x0297`；伪串口回归通过 |
| 无线电扩展状态 | 已实现 | `0x0A02~0x0A06` 解析为 `RadioState` 与密钥消息 |
| 实场验证 | **未完成** | 外参、GICP、识别准确率、断线恢复均未在真实场地验证 |

---

## 2. 目录结构

```text
src/
├── lidar/
│   ├── localization/          # T_map_lidar：fixed / external / gicp
│   │   ├── config/radar.yaml
│   │   └── config/RM2026.pcd  # 来自 T-DT 的场地点云，GICP 用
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
│       └── data/              # intrinsics / extrinsics / 合并 profile
├── interface/
│   ├── vision_interface/      # 相机观测、融合结果、MatchInfo
│   └── radio_interface/       # T-DT 风格无线电 Position
├── radio/
│   └── serial_receiver/       # 只读无线电接收 + referee_link 裁判收发/决策
└── fusion/
    └── kalman_filter/         # 相机-激光雷达-无线电融合

scripts/                       # 容器、相机流程、标定、启动入口
tests/                         # 集成测试与标定测试
docker/                        # compose 与串口挂载
```

所有新建/移植文件开头都注明了参考来源；复制自 `radar_station` / T-DT 的代码在注释中标注了原路径。

---

## 3. 数据流

```text
/ws_points_raw (ws_scan)
  → localization: T_map_lidar，固定 / 外部 / GICP；背景采集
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

---

## 4. 运行

详见 [RUN.md](RUN.md)，最短流程：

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

常用选项：

```bash
./start.sh --headless          # 不开 RViz
./start.sh --no-camera         # 只跑激光雷达
./start.sh restart --no-build  # 不重新编译，重启并重采背景
```

### 链路模式

`src/fusion/kalman_filter/config/fusion.yaml`：

```yaml
input_mode: camera_lidar   # 相机 + 雷达（+ 可选无线电）
# input_mode: camera_radio # 相机 + 无线电，无雷达；无线电优先
```

修改后直接运行 `./start.sh`：

- `camera_lidar`：原雷达链路；
- `camera_radio`：不启动雷达驱动和定位/前景/聚类/跟踪，启动 `camera_radio.launch`（相机桥 + 串口 + 融合）；也可直接运行
  `./scripts/start-camera-radio.sh [start|restart|stop|status]`。
- 无线电有效时融合优先使用无线电，过期/缺失时使用相机。
- 日志：`.logs/live/camera_radio.log`；RViz 配置：`src/camera/bridge/rviz/camera_radio.rviz`。

分开调试：

```bash
./scripts/container.sh build
./scripts/container.sh launch rviz:=true
./scripts/container.sh shell
./scripts/container.sh test

./scripts/camera-pipeline.sh build|start|stop|restart|status|test
```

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

`src/lidar/localization/config/radar.yaml`：

- `mode: fixed`：使用 `translation` 和 `rotation_rpy_deg`，变换
  `p_map = Rz(yaw)·Ry(pitch)·Rx(roll)·p_lidar + translation`。
- `mode: external`：等待 `/radar/localization/external_transform` 一次，锁定。
- `mode: gicp`：移植 T-DT 的自动配准：
  1. 加载 `gicp_map_pcd`（默认包内 `config/RM2026.pcd`，来自 T-DT）；
  2. 积累 `gicp_accumulate_frames` 帧；
  3. 按方位/俯仰栅格保留最远点，按 `gicp_crop_min/max` 裁剪，按 `gicp_voxel_size` 降采样；
  4. PCL GICP 配准，`fitness < gicp_fitness_threshold` 后锁定；
  5. 发布 `map ← ws_scan` 静态 TF，之后才开始背景采集。

观察 GICP：

```bash
rostopic echo /radar/localization/gicp_fitness
rostopic echo /radar/localization/gicp_aligned
```

当前默认是 `fixed` 且外参全零，即 `map = ws_scan`，适合实验室联调。

### 当前标定文件状态（重要）

`src/camera/calibration/data/` 中现有的 `laboratory.yaml` 和 `extrinsics.yaml` 是
**用于验证通路的假外参**：相机被假设在 `map` 原点上方 3 米、镜头垂直向下。
检测框会输出 `position`，但位置没有实际意义。

接实机前必须重新标定：

```bash
./scripts/camera_calibration.py status
./scripts/extrinsic_calibration.sh
```

如果使用 `gicp` + `RM2026.pcd`，`map` 就是官方赛场坐标；相机参考点和
`fusion.yaml` 的 `field_to_map_*` 都要按这个约定配置（后者保持零）。
如果实验室保持 `fixed` 全零，相机参考点按雷达坐标系测量即可。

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
| `src/lidar/localization/config/radar.yaml` | `map`/`ws_scan`、雷达位姿、背景、前景、聚类、跟踪参数 |
| `src/camera/pipeline/config/camera_pipeline.yaml` | 相机采集、模型、标定文件、输出目录 |
| `src/camera/calibration/config/laboratory.yaml` | 棋盘、内参、外参参考点、自动拍摄参数 |
| `src/camera/bridge/config/camera_bridge.yaml` | `state.json` 路径、类别映射、超时 |
| `src/fusion/kalman_filter/config/fusion.yaml` | `input_mode`、来源超时、漏检帧数、融合门限、场地到 map 变换 |
| `src/radio/serial_receiver/config/radio.yaml` | 只读无线电设备、波特率、重连、诊断 |
| `src/radio/serial_receiver/config/referee_map.yaml` | `referee_link` 裁判设备、场地变换、上报周期与决策阈值 |
| `docker/compose.yaml`、`docker/serial-radio.compose.yaml`、`docker/serial-referee.compose.yaml` | 容器与独立串口挂载 |

所有时间参数单位为秒，距离单位为米，角度单位为度；YAML 中有逐项注释。

---

## 8. 测试与验证

当前仓库内已执行并通过：

```bash
./scripts/container.sh test          # ROS 集成测试，独立 Master
/usr/bin/python3 tests/camera_calibration.py
```

集成测试覆盖：

- 雷达背景、前景、聚类、双频去重、确认、漏检保持与超时；
- 固定/外部雷达外参；
- GICP 自动定位（合成场地点云恢复 `T_map_lidar`）；
- 无线电帧拆包、CRC、`0x0201` 蓝/红双方颜色、`0x0A01` 六槽映射；
- 相机桥空场冷启动、四格阵营映射、共有类别 254、`class_id=-1` 混合帧、观测时间戳过期；
- 实机海康空场运行：`state.json` 持续更新、观测时间保持 0、桥连续发布空数组；
- 双频确认在 KF 开启/关闭/省略三种配置下都只确认一条轨迹；
- 融合跨源投票选择空间最近的相机槽；
- 雷达内部 KF 开启/关闭两种模式都能确认并发布轨迹；
- 相机桥类别映射与快照超时；
- 融合优先级、来源超时、连续漏检帧数；
- `camera_radio` 模式忽略激光雷达轨迹、无线电优先于相机；
- 融合结果 `0x0305` 精确字节上报；
- 裁判下行 `0x0003/0x0105/0x020C/0x020E` 汇总到 `RefereeState`；
- 计时易伤触发后发送 `0x0121`，`0x0A06` 密钥与装甲加固请求进入后续 `0x0121`；
- `0x0297` 向哨兵发送对方位置；
- 无线电 `0x0A02~0x0A06` 状态与密钥。

标定测试覆盖：

- 实时棋盘角点叠加；
- 自动拍摄条件；
- 内参求解；
- 共面/非共面外参、SQPNP、误点拒绝；
- YAML 一键导入与失败回滚。

已做但尚未自动化的验证：

- 宿主机海康 MV-CA016-10UC 实际取帧、写出 `.logs/camera/state.json`；
- 相机流程加载标定文件后 `calibrated: true`。

**未验证**：真实场地外参精度、GICP 在真实场地的收敛、相机模型识别准确率、
满负载 10Hz 性能、长时间断线恢复。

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
4. **实场标定与 GICP**：当前外参仍是模拟值，`RM2026.pcd` 需与真实场地核对。
5. **工程化**：原始数据录制/回放、看门狗、TensorRT 不兼容引擎恢复、操作面板。
6. **T-DT 差异项**：完整 `MatchInfo`、`RadarWarn/Radar2Sentry`、按区域投影高度、数字分类器等，按实际需要选做。

---

## 10. 开发记录

* **11月19日**：划分架构，接入基础雷达代码。
* **11月20日**：独立工程目录，核心雷达链路联调。
* **11月21日**：宿主相机检测与容器桥接；相机-激光雷达-无线电融合；无线电己方颜色；
  融合结果裁判小地图上报；相机标定工具增强；GICP 雷达位姿模式移植。
