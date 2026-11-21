<!-- 来源：根据本项目源码、启动脚本和本地验收记录整理。 -->
## 2027 雷达站代码

### 开发记录

* **11月19日**：1. 划分整体架构；2. 接入基础雷达代码
* **11月20日**：1. 新建独立工程目录；2. 完成核心代码编写与联调
* **11月21日**：1. 宿主相机检测流程与容器桥接；2. 相机-激光雷达-无线电融合；3. 无线电己方颜色与融合结果裁判上报

---

## 雷达链路（ROS 1 Noetic）

工程包含 ROS 1 雷达感知链路、只读串口接收、宿主海康相机检测、相机-激光雷达-无线电融合以及独立的实验室相机标定工具。整体思路参考了 T-DT 的背景 KD-tree 与欧式聚类方案，以及原 `radar_learning` 的最远点背景采集方法，并将原本的 ROS 2 参考实现适配为现有 Docker 可用的 ROS 1 节点。此外，我们把原 `cluster.cpp` 中的 $\alpha\text{–}\beta$ 跟踪剥离了出来，换成了独立的标准卡尔曼滤波器（KF）。

```text
/ws_points_raw (ws_scan, 10Hz)
  → localization: 计算 T_map_lidar、发布静态 TF、执行启动背景采集
      ├─ /radar/background（锁存话题，采集完成后固定）
      └─ /radar/cloud_map
           → foreground_Kdtree: 近点剔除、背景 KD-tree 差分、双频分流输出
               ├─ high: 全距离单帧前景，跟随输入频率（约 10Hz）
               └─ low: 远距离前景滑动窗口累积（1~5Hz）
                    → cluster: 两路独立聚类、尺寸/离地高度筛选、输出不同颜色观测框
                         → kalman_filter: 时序重排、高频优先去重、卡尔曼关联、多帧确认
                              → /radar/tracks（实测位置框 / ID）

宿主海康相机（Aravis）
  → et3_camera_pipeline: YOLO 车辆/装甲板 + ByteTrack + PnP
      → .logs/camera/state.json
           → et3_camera_bridge（容器）: /radar/camera/observations
无线电串口（只读）
  → serial_receiver: /radar/radio/position + /radar/radio/match_info
      ├─ /radar/radio/field_positions（官方场地快照，本机显示）
      └─ /radar/radio/match_status

/radar/tracks + /radar/camera/observations + /radar/radio/position
  → fusion: 无线电优先 → 相机+激光雷达 → 仅相机/仅激光雷达
      ├─ /radar/fusion/targets（12 槽融合结果）
      ├─ /radar/fusion/markers（RViz）
      └─ referee_map: 0x0305 裁判小地图上报（独立串口）

```

为了精简链路，原本的 `custom_handler` 已合并进 `foreground_Kdtree`。`src/lidar/radar_common` 仅存放共享消息定义和工具头文件，不作为独立节点运行。各功能包分别命名为 `et3_localization`、`et3_foreground`、`et3_cluster`、`et3_kalman` 和 `et3_radar_msgs`，避免与工作空间内其他工程发生包名冲突。

---

## 在现有雷达 Docker 环境中编译与运行

所有的编译、节点运行、集成测试以及 RViz 可视化都在容器内完成。`docker/compose.yaml` 继承了 `/home/mindu/radar/radar_docker/compose.dev.yaml` 的开发配置，直接复用现有的 `radar-et3:noetic` 镜像，并将本工程目录挂载至容器内的 `/work/et3_ws`。脚本会启动一个独立的容器服务 `et3-ca016-et3-1`，既不会重启你正在使用的 VS Code 开发容器，也不会改动任何参考工程的文件，且没有引入额外的 apt 或 pip 依赖。

考虑到部分环境下容器可能未映射显卡设备，RViz 默认开启 Mesa 软件渲染以避免驱动报错；如果宿主机有完整的 GPU 映射，可以通过设置 `ET3_SOFTWARE_RENDERING=0` 切回硬件加速。

```bash
cd /home/mindu/ET3_CA016
./scripts/container.sh build
./scripts/container.sh test
./scripts/container.sh launch
# 在桌面终端中启动 RViz（脚本会自动复制当前用户的 Xauthority cookie，无需使用不安全的 xhost +）
./scripts/container.sh launch rviz:=true

```

**运行注意事项：**

* 启动本链路前，请先按原雷达工程的方式启动 ET3 雷达驱动，确保 `/ws_points_raw` 正在 `[http://127.0.0.1:11321](http://127.0.0.1:11321)` 上正常发布（本工程不会重复拉起驱动）。
* `launch` 命令在前台运行，按 `Ctrl+C` 即可停止本次启动的所有节点；运行 `./scripts/container.sh stop` 可彻底停止该开发容器；执行 `shell` 则会打开一个已经自动 `source` 好工作空间的容器终端。
* 编译日志可自行重定向保存至 `.logs/build.log`，测试日志默认存放在 `.logs/tests/` 目录下。
* 如果需要切换 ROS Master，可在运行脚本前设置 `ET3_ROS_MASTER_URI`，`launch` 会自动从中提取对应端口。集成测试默认使用独立的 Master（端口 `11339`，可通过 `ET3_TEST_PORT` 修改），测试过程完全隔离、不向驱动发消息也不控制任何硬件，结束后会自动清理所有测试进程（测试期间请勿手动占用该端口）。

---

## 第一次接实机必须设置的参数

所有可调参数统一集中在 `src/lidar/localization/config/radar.yaml` 中，每个参数都附有详细的中文单位与物理意义注释。参数在节点启动时读取，修改后需重启节点生效；也可以通过传入 `config:=/work/et3_ws/你的配置.yaml` 来加载自定义配置文件。所有 ROS 话题均支持标准的 `remap` 改名。

1. **`lidar_frame` 与 `input_topic**`：需与实际雷达驱动保持一致，当前默认值为 `ws_scan` 和 `/ws_points_raw`。
2. **`translation` 与 `rotation_rpy_deg**`：表示从雷达坐标系到地图坐标系（`map`）的外参变换。`map` 坐标系定义地面为 $Z=0$ 且 $Z$ 轴竖直向上；`translation` 是雷达原点在 `map` 下的坐标，旋转遵循 $R_z(\text{yaw}) R_y(\text{pitch}) R_x(\text{roll})$ 顺序（单位为度）。**注意：默认的全零配置仅用于程序空跑测试，接实机前务必替换为真实标定结果。**
3. **`far_distance_threshold`、`accumulation_window_sec` 与 `accumulated_hz**`：用于控制远距离目标的增强策略。滑动窗口时长与输出频率相互独立——例如设置 1.2 秒窗口、2Hz 输出时，每次发布都会保留最近 1.2 秒内的历史点云，且发布后不会清空窗口。窗口越长远处的点云越密集，但相应的移动拖影和延迟也会增大。
4. **机器人尺寸、框底高度及聚类参数**：目前的 `min_size` / `max_size`（依次对应包围框对齐 `map` 坐标轴后的水平长边、水平短边和高度）以及两路聚类距离、最小点数，均属于实验室调试的起始经验值，尚未经过真实赛场车辆数据验证，实机联调时需重点微调。
5. **低频确认与丢失超时**：如果将低频输出设为 1Hz，那么 `low_confirmation_gap` 必须大于 1 秒，`low_lost_timeout` 也要相应拉长（当前默认分别为 1.5 秒和 3.0 秒）。如果实机存在明显掉帧，需要进一步放宽这两个阈值。

> **补充说明**：`min_range=0.1` 始终代表**点到雷达原点的三维空间距离**，而非离地高度。即便点云已经转换到了 `map` 坐标系下，过滤时也会先减去雷达在 `map` 中的安装位置再计算距离，因此不会误删 `map` 原点附近的机器人。

---

## 背景建模与定位接口

* **启动背景采集**：链路启动并接收到第一帧非空点云后，系统会自动开始为期 `background_duration` 秒的背景采集（且要求至少收满 `background_min_frames` 帧）。算法会在雷达坐标系下按方位角和俯仰角划分网格分桶，每个桶内只保留整个采集周期内的最远点，随后将其变换到 `map` 坐标系并做体素降采样。采集完成后，节点会锁存发布一次背景点云，紧接着下游的 KD-tree 前景提取才会正式启动。**背景一旦建立便不再动态更新，如需重新采集，重启整条链路即可。**
* **采集环境建议**：最远点策略虽然能过滤掉短暂走过的动态遮挡，但如果在整个采集期间有机器人一直静止挡在雷达前面，它依然会被当成静态背景录进去。因此，启动采集时请尽量保持场地视野内没有目标；同理，背景固定后新搬进场地的静止障碍物也会被识别为前景，单靠几何尺寸筛选并不能百分百区分物体类别。
* **未来场地定位预留接口**：将配置项 `localization/mode` 设为 `external` 后，节点会监听 `/radar/localization/external_transform` 话题（消息类型为 `geometry_msgs/TransformStamped`，要求父坐标系为 `map`、子坐标系为 `ws_scan` 或对应配置名，内容为 $T_{\text{map\_lidar}}$，建议由外部定位节点锁存发布）。系统在收到首个合法外参后便会将其锁定，随后才启动背景采集，运行期间将忽略后续发来的外参，以此防止背景点云与跟踪轨迹发生坐标系混用。目前暂不实现基于场地地图的点云配准、GICP 或自动标定功能。

---

## 双频融合与目标确认机制

* **双频触发与窗口滑动**：高频分支覆盖全距离范围；低频分支仅累积超出远距离阈值的**前景点**，且完全由输入点云的时间戳驱动触发——一旦输入流停止，低频节点不会反复发布旧数据。滑动窗口严格按 $(\text{最新时间} - \text{window}, \text{最新时间}]$ 清理过期点云，即便收到空前景帧也会正常推进时间窗口。
* **状态估计模型**：两路雷达观测汇入同一套雷达目标轨迹集合；相机与无线电在融合层参与最终位置选择（见下文“相机-激光雷达-无线电融合”）。滤波器采用 $[x, y, v_x, v_y]$ 恒速运动模型，根据相邻两帧的真实时间差动态构造过程噪声矩阵，并使用数值稳定性更好的 Joseph 形式更新协方差。预测位置和协方差用于内部关联。对外发布的三维坐标和尺寸直接取自最近一次有效检测框。
* **防重影仲裁（时序重排 + 高频优先）**：所有观测框先进入一个 `reorder_delay`（默认 120ms）的缓冲队列按采集时间重排；若两路时间戳相同，则优先处理高频观测。当低频累积框准备送入滤波器时，系统会检查它之前的 `nms_time_window`（默认 100ms）内是否存在任意高频框——只要两者在 XY 平面上的中心距离小于 `nms_distance_threshold`（默认 0.7m），就判定为同一目标的重影并直接丢弃该低频框（此去重规则在全距离范围内生效，采用的是平面距离抑制而非 3D IoU NMS）。
* **独立确认与防重复计数**：连续命中次数阈值 `min_confirm_hits=3` 由高频和低频两路各自独立统计，任一来源率先达标即可将轨迹转正。高频的空帧不会清零低频的连续计数（反之亦然），只有当某一路在自己的有效检测周期内确实漏检，或者超出了对应的确认时间间隔时，才会重置该路的计数；此外，被高频框抑制掉的低频观测不会算作低频漏检。每个累积点都保留了原始采集时间，观测框也会携带最新的支持点时间，确保滑动窗口内重复出现的历史旧点不会反复刷高确认次数、拉偏速度估计或无故延长轨迹寿命，从而杜绝单次误检靠窗口复发蒙混过关。
* **独立寿命与数据关联**：双频两路的轨迹寿命分开计算，只要任一路的最近命中时间仍在有效期内，轨迹就会继续保留；即使完全没有新观测输入，发布定时器也会定期清理超时轨迹及其 RViz Marker。低频观测在滤波器中配置了更大的观测噪声协方差，以削弱历史累积拖影对速度估计的拉扯。目标关联采用欧式距离与马氏距离双门限过滤，再按代价矩阵执行一对一贪心匹配。需要注意，密集目标交叉或长时间遮挡后重现时仍可能发生 ID 跳变，这里的 ID 仅为几何跟踪编号，不代表敌我阵营或具体兵种。
* **时间异常保护**：对于零时间戳、坐标系（`frame_id`）错误、重复帧或时间倒序的异常点云，节点会打印告警并直接丢弃；超过重排缓冲窗口才迟到的观测同样会被丢弃。如果在播放 rosbag 循环或发生 ROS 时间回拨时，请务必重启整条链路以重建背景和轨迹，系统不会将新时间轴的数据混入旧状态中。

---

## 话题列表与可视化说明

检测与轨迹位置均使用 `map` 坐标系。`CloudWindow` 携带窗口起始时间和逐点时间戳。`DetectionArray` 记录数据来源、时间窗口、包围框尺寸和最新支持点时间。

`TargetStateArray.header.stamp` 是本次发布时刻，每个目标的 `last_seen` 才是其最近有效检测框的最新支持点时间。漏检期间沿用实测坐标和观测时间。按最近命中的检测来源计数，连续漏检超过 `maximum_missed_frames`（默认 4 帧）后，话题和 RViz 停止输出该目标。任一路重新匹配到有新支持点的观测时清零计数。内部轨迹仍按原时间门限清理，断流时同样生效。雷达消息保留既有字段，`predicted` 固定为 false，`velocity` 和 `covariance` 全零表示未提供估计。

| 话题名称 | 数据内容与用途说明 |
| --- | --- |
| `/radar/cloud_map` | 经外参变换到 `map` 坐标系下的当前帧点云 |
| `/radar/background`、`/radar/background_ready` | 锁存发布的静态背景点云及背景初始化完成标志 |
| `/radar/foreground/high`、`/radar/foreground/low` | 附带逐点时间元数据的双频动态前景点云 |
| `/radar/foreground/high_cloud`、`/radar/foreground/low_cloud` | 标准的 `PointCloud2` 格式双频前景，供 RViz 直接订阅显示 |
| `/radar/detections/high`、`/radar/detections/low` | 经过聚类与尺寸筛选后的两路地面机器人候选框 |
| `/radar/tracks` | 已确认的有效机器人轨迹（最近有效观测的原始坐标） |
| `/radar/markers/high`、`/radar/markers/low`、`/radar/markers/tracks` | RViz 可视化标记：双频观测框、实测位置框及 ID 文本 |
| `/radar/camera/observations` | 宿主相机流程经 `camera_bridge` 发布的逐目标观测（map 米、类别、置信度） |
| `/radar/radio/position` | T-DT 式 6 槽敌方无线电位置（厘米，官方赛场坐标） |
| `/radar/radio/match_info` | 己方颜色与比赛剩余时间（`0x0201` / `0x0001` 解析） |
| `/radar/fusion/targets` | 12 槽融合结果：位置、速度、来源（radio / camera+lidar / camera / lidar）与观测龄 |
| `/radar/fusion/markers` | RViz 融合结果文本标记，颜色区分来源 |

RViz 配置文件位于 `src/lidar/localization/rviz/radar.rviz`，默认配色方案如下：

* **静态背景**：灰色
* **高频实时点云与观测框**：青色
* **远区低频累积点云与观测框**：橙色
* **已确认轨迹**：绿色框位于最近一次有效观测的位置，文字标注轨迹 ID。

启动 RViz 时会调用本工程封装的 `et3_rviz` 启动器，它复用了现有雷达 Docker 中的 Qt 原生窗口修复补丁，并屏蔽了旧版 RViz 阻塞启动的 EOL 提示弹窗（已在当前桌面环境下实测渲染正常）。默认配置监听 `/radar` 命名空间，若在 `launch` 时修改了 `namespace` 或 `map_frame`，需同步调整 `.rviz` 配置文件。

---

## 相机-激光雷达-无线电融合

融合节点 `et3_fusion` 位于 `src/fusion/kalman_filter/`，消息包位于 `src/interface/`，结构沿用 T-DT 的
`include/ src/ launch/ config/` 组织方式。每个文件顶部都注明了参考来源。

**数据来源与优先级**（每个目标槽 0~5 蓝方、6~11 红方，槽位对应 1/2/3/4/5/7 号机器人）：

1. **无线电有效期内 → 直接使用最新无线电位置**。有效期由 `radio_observation_timeout_seconds` 控制。
   无线电坐标先按己方颜色镜像，再按 `field_to_map_*` 变换到 lidar 的 `map` 坐标系。
2. **无线电缺失或过期 → 相机和激光雷达融合位置**。激光雷达轨迹与相机目标槽通过时间窗口 +
   距离门限投票关联（对应 T-DT 的 `radar_match`），两类观测进入同一个 `[x, vx, y, vy]` 卡尔曼滤波器。
3. **激光雷达也缺失 → 使用相机位置**；相机缺失但激光雷达仍有效时也可以只使用激光雷达。
4. 三个来源都无效 → 该槽 `valid=false`。

**漏检与超时**：每个来源独立统计连续漏检帧数，超过 YAML 中的 `*_maximum_missed_frames` 后停止使用
该来源；断流则按 `*_observation_timeout_seconds` 超时。漏检期间保留最近一次实测坐标和原始观测时间，
不做虚假预测。融合结果里的 `observation_age_seconds` 就是当前时刻与该观测时间的差。

**配置**：`src/fusion/kalman_filter/config/fusion.yaml`。时间单位秒，距离单位米，方差单位 m²。
`prediction_horizon_seconds` 默认 0.4 s（T-DT 原值）；`radio_uses_latest_measurement_directly=true`
表示无线电有效时不做前向外推。场地到 map 的旋转/平移必须与
`src/radio/serial_receiver/config/referee_map.yaml` 保持一致。

**本机显示与裁判上报**：融合结果发布到 `/radar/fusion/targets`，RViz 标记发布到
`/radar/fusion/markers`；`referee_map.py` 订阅同一结果并按 `0x0305` 上报到独立串口。

**边界**：12 槽上报需要知道目标属于哪个机器人编号，因此没有和任何相机目标槽关联上的激光雷达轨迹
只会留在 `/radar/tracks` 本机显示，不进入融合结果；相机未识别出类别时同理。相机类别到机器人编号
的映射在 `camera_bridge.yaml`，必须与 `fusion.yaml` 的 `robot_numbers` 一致。

## 验证结果与当前边界

工程内配备的 `tests/integration.py` 基于真实的 ROS 节点、消息通信及独立 Master 运行，完整覆盖了外参变换、背景建模、近点过滤、全距离高频与远区累积、稀疏目标多帧确认、RViz Marker 输出、双频乱序到达、单帧历史点防重计、断流超时清理、三维实测坐标逐帧核对、漏检时坐标保持、非法参数拦截以及外部定位预留接口等测试场景，且测试过程不会修改正式配置文件。

**验证状态（2026-11-21）**：

* Noetic 容器下的 Release 编译、安装及全套集成测试均已通过；在 10Hz 输入下，3Hz 低频输出稳定保持 `0.4s / 0.3s / 0.3s` 的触发节奏；RViz 实测可正常渲染背景点云、双频前景与检测框、滤波轨迹及速度箭头。
* 新增测试覆盖：`0x0201` 己方颜色、`0x0A01` 到 T-DT 6 槽的映射、相机桥的类别映射与快照超时、融合优先级（无线电→相机+激光雷达→仅相机/仅激光雷达）、来源超时和连续漏检帧数限制、融合结果按 `0x0305` 的精确字节上报。
* 宿主相机流程已在本机海康 MV-CA016-10UC 上完成取帧与 `state.json` 输出验证；尚未导入实验室标定文件，因此 map 坐标一栏为 `null`，融合层不会使用该观测。
* **边界说明**：上述测试基于合成点云验证算法逻辑与消息链路正确性，尚未启动真实 ET3 雷达驱动进行实机满载点数下的 10Hz 性能压测，也未在真实比赛场地验证外参与识别准确率。正式上车前，请务必使用实机点云重新标定外参，并微调背景过滤距离、聚类尺寸门限及滤波器噪声参数。
## VS Code 与 C++ 智能感知

在主机执行以下命令，直接打开本工程的 Dev Container 窗口：

```bash
/home/mindu/ET3_CA016/open-vscode.sh
```

窗口左下角应显示 **开发容器: ET3 CA016 · ROS Noetic**，工作目录是容器内的 `/work/et3_ws`，对应主机 `/home/mindu/ET3_CA016`。也可先在 VS Code 打开主机目录，再运行命令 **Dev Containers: Reopen in Container**。使用容器窗口编辑 C++，智能感知才能找到容器内的 ROS、PCL、Eigen 和生成的消息头文件。

开发容器使用与运行容器相同的 `radar-et3:noetic` 基础镜像，单独增加非 root 的 `vscode` 用户。第一次创建会自动构建工程并生成 `build/compile_commands.json`、`devel/include/et3_radar_msgs/`，同时安装微软 C/C++ 扩展。关闭编辑器只停止开发容器，不停止真实雷达驱动或运行容器。

- **Ctrl+Shift+B**：增量编译并刷新智能感知，新增消息或修改 CMake 后使用。
- **终端 → 新建终端**：自动加载 Noetic、原驱动和当前工程的 ROS 环境。
- 配置采用实际编译命令，工作区关闭 clangd 以避免与微软 C/C++ 的重复诊断。智能感知内存上限设为 1536MB，最多缓存两个解析进程。
- 已关闭 CMake Tools 的打开即配置功能，避免宿主机 CMake 把容器编译缓存改写为 `/home/mindu/...`。如果已有这类冲突，初始化脚本会先把旧 `build` 备份到 `.logs/build-before-container-*`，然后重新生成，不删除源码。
- `build`、`devel`、`install` 和 `.logs` 不参与文件监视及普通搜索，减少生成文件的索引负担。

2026-11-21：已在 VS Code 远程容器窗口打开 `cluster.cpp`，容器内全量编译通过，微软 C/C++ 扩展和语义解析进程已启动。首次索引 PCL/Eigen 可能需要等待片刻。


## 真实雷达一键启动

在主机桌面终端运行：

```bash
/home/mindu/ET3_CA016/start.sh
```

脚本先检查雷达专用网卡 IPv4 与直连路由；重新插线导致地址丢失或 VPN 接管路由时，调用原工程网络脚本恢复（可能需要在终端输入 sudo 密码）。随后依次完成容器内增量编译、检查或启动原 ET3 驱动、验证真实非零点云、启动雷达处理节点、串口接收与 RViz，并等待背景采集和双频输出就绪。重复运行会重启本工程处理链路并重新采集背景；不会另外创建重复的同名节点。采集期间保持雷达固定、目标区域尽量空置。

```bash
/home/mindu/ET3_CA016/start.sh status                # 检查真实点云及处理输出
/home/mindu/ET3_CA016/start.sh restart --no-build    # 不编译，重采背景并启动
/home/mindu/ET3_CA016/start.sh --headless            # 不打开 RViz
/home/mindu/ET3_CA016/start.sh stop                  # 只停止本工程处理链路，保留驱动
```

启动日志位于 `.logs/live/launch.log`，编译日志位于 `.logs/live/build.log`。驱动 healthy 但在当前 Master 丢失注册时，脚本会重启驱动恢复连接；收不到真实点云则报错退出，不宣告成功。检查过程包含外层超时，防止 ROS Master 不可用时无限等待。

外参和筛选门限继续使用 `src/lidar/localization/config/radar.yaml`，脚本不会猜测或覆盖安装外参。链路就绪且没有轨迹，只代表没有已确认的候选目标，不等于启动失败。

## 实验室相机标定

在宿主机从仓库根目录运行。工具使用系统 Python 3、NumPy、PyYAML、OpenCV 的 Python 和 C++ 库、CMake。海康相机采集另需 PyGObject 和 Aravis 0.8。ROS Noetic 容器负责雷达和串口节点。

在 `src/camera/calibration/config/laboratory.yaml` 中填写棋盘格内角点数、实测单格边长（米）和参考点。配置中的相对路径以这份 YAML 的目录为基准。以下命令都接受 `--config 文件路径`。

```bash
./scripts/camera_calibration.py capture      # 棋盘图，自动拍 90 张
./scripts/camera_calibration.py intrinsics   # 内参
./scripts/camera_calibration.py reference    # 外参参考图
./scripts/camera_calibration.py extrinsics   # 外参点选
./scripts/camera_calibration.py import       # 合并内/外参

# 不确定当前进度时先看状态和下一步命令
./scripts/camera_calibration.py status
# 外参也可以走独立入口
./scripts/extrinsic_calibration.sh
```

采集窗口会实时检测棋盘：找到完整棋盘时在画面上画出角点圆圈和连接线，并显示角点数量；没有检测到时显示红色提示。窗口支持自由拖动和缩放，右上角显示预览 FPS。

**自动拍摄**：检测到完整棋盘后自动保存，每张最小间隔 1 秒，累计 90 张后自动结束，画面左上角显示 `AUTO 已拍/90`。拍摄过程中移动棋盘改变姿态；90 张拍完后运行 `intrinsics` 求解内参。参数在 `laboratory.yaml` 的 `auto_capture_*` 中调整。仍然可以按空格手动补拍，按 R 保存实验室参考图，按 Q 退出。

棋盘检测默认使用相机原始分辨率，只有未找到棋盘时才用小图门限快速判断，因此角点精度不受影响、空画面也不会明显拖慢预览。重新采集前建议清空 `src/camera/calibration/data/board` 下的旧图，避免和上一轮混用。

相机原曝光约 55.9ms 时只有约 18 FPS，`laboratory.yaml` 默认已改为 20ms、30fps。实验室偏暗时增大 `exposure_microseconds`，偏亮时减小；设为负数启用自动曝光，设回 `null` 则沿用相机当前设置。内参求解读取同一分辨率、不同姿态的棋盘照片，生成 OpenCV YAML，记录有效视图数和重投影误差。外参求解使用按顺序填写的实验室参考点；如果没有预填像素坐标，会打开参考图，按 `world_points_meters` 的顺序左键逐点选择，鼠标附近有 4× 放大的 `ROI (4x)` 窗口方便对点，退格撤销，回车确认。求解成功后会按点序号打印逐点重投影误差，并自动更新 `profile` 合并文件，不需要再单独执行 `import`。参考点坐标使用米，变换方向为 `p_camera = R * p_map + t`，相机的 X 向右、Y 向下、Z 向前。

已有标定文件时，只需配置 `intrinsics.file` 和 `extrinsics.file`，执行 `import` 即可生成 `profile` 指定的合并文件；宿主相机流程直接读取该文件，做到“一键导入”。内参读取 `camera_matrix` 及 `distortion_coefficients` 或 `dist_coeffs`。如果内参文件没有图像尺寸（如 T-DT 的 `camera_params.yaml`），在 `intrinsics.imported_image_size` 填写原标定照片的宽和高，单位像素。文件本身带有宽高时，以文件为准。外参读取表示 map 到相机的 `world_rvec` 和 `world_tvec`，其平移单位为米。读取失败会保留上次导入结果。

## 无线电串口接收

启动链路时，`radio` 节点默认持续监听 `src/radio/serial_receiver/config/radio.yaml` 中配置的串口。串口设备应在 Noetic 容器内可见。可用 `./scripts/container.sh launch radio_config:=/work/et3_ws/自定义串口配置.yaml` 切换配置，或用 `radio:=false` 关闭串口监听。

移植前检查过 T-DT 的 `src/interface/radio_interface`：其中只有消息定义，没有接收实现；因此本工程按 `radar_station_2027` 的串口帧格式实现持续只读监听，并补充 `0x0201`（己方颜色）与 `0x0A01`（T-DT 6 槽位置）解析。

`/radar/radio/status` 发布链路诊断，包括等待首帧、正常接收、超时和断线，以及累计的有效帧数和错误帧数。收端按本地 2027 参考程序的帧格式处理分段读取、连续多帧和校验失败。断线重连后清空旧连接的半帧。比赛状态帧（`0x0001`）另外发布到 `/radar/radio/match_status`，包含比赛类型、阶段、剩余秒数和裁判同步时间。结算帧（`0x0002`）发布到 `/radar/radio/match_result`。两个话题按实际收帧触发，消息头保留本机接收时刻。

```bash
/usr/bin/python3 tests/camera_calibration.py
./scripts/container.sh test
```

### 官方无线电场地数据与裁判小地图

`0x0A01` 是官方无线电的场地快照。接收节点保留 1、3、4、7 号位置，清空保留槽，并转换为 T-DT 的 6 槽敌方数组（1/2/3/4/5/7）。RViz 使用米，裁判接口 `0x0305` 使用厘米，己方暂无数据的槽填零。`0x0201` 的机器人编号用于识别己方颜色：1~99 为蓝方，100 段为红方。

裁判小地图现在上报**融合结果**而不是无线电快照：`referee_map.py` 订阅 `/radar/fusion/targets`，按 `fusion.yaml` 的 `field_to_map_*` 参数反变换回官方赛场坐标，再按 `0x0305` 发送。无线电接收口仍为只读，上报使用独立串口；两个口不能指向同一设备。融合结果过期后，本机删除标记并停止上报；收到时钟等其他报文不会延长坐标有效期。

有两个串口时，在宿主机将 `ET3_RADIO_TTY` 和 `ET3_REFEREE_TTY` 分别设为对应的 `/dev/serial/by-id/...` 路径，再从原有入口启动。Compose 将它们分别映射到容器的 `/dev/ttyUSB0`（只读）和 `/dev/ttyUSB1`（只写）。`ET3_DIALOUT_GID` 默认为 20，若设备所属组不同，应设为实际组号。使用两个 PTY 的集成测试可在未接裁判设备时运行。

本机裁判场地视图使用独立的场地坐标系。启动方式如下。

```bash
./scripts/container.sh launch rviz:=true rviz_config:=/work/et3_ws/src/radio/serial_receiver/rviz/referee.rviz
```

### 海康相机检测（宿主机）

相机检测不放在容器里：`radar-et3:noetic` 镜像没有 OpenCV/CUDA/TensorRT，但宿主机具备海康 U3V 相机、Aravis、OpenCV、CUDA 和 TensorRT。流程源码位于 `src/camera/pipeline/`，由 `scripts/camera-pipeline.sh` 构建和运行，模型默认使用仓库内 `src/camera/pipeline/models/` 的 `car/armor.onnx` 与 `.engine`（来自 `radar_station/models`，不纳入 git）。

```bash
./scripts/camera-pipeline.sh build     # 宿主编译（OpenCV/Aravis/CUDA/TensorRT）
./scripts/camera-pipeline.sh start     # 后台运行，写 .logs/camera/state.json
./scripts/camera-pipeline.sh status
./scripts/camera-pipeline.sh stop
```

正常的 `./start.sh` 在雷达就绪后自动启动相机流程；只跑激光雷达时加 `--no-camera`。容器内的 `et3_camera_bridge` 轮询 `state.json` 并发布 `/radar/camera/observations`；相机流程停止或快照过期时发布空观测，融合层按时间超时回退。`src/camera/hikrobot` 的 MVS 原始取流节点保留作调试用途，不参与融合默认链路。

检测框底边中点按 `output.projection_height_m` 反投影到 map 地面。没有外参时 `position` 为 `null`，融合层不会使用该观测。相机采集参数（序列号、Bayer 转换、曝光、帧率）、模型路径、标定文件路径和输出目录都在 `src/camera/pipeline/config/camera_pipeline.yaml` 中。
