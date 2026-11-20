## 2027雷达站代码

### 11月19
    1.划分架构
    2.插入雷达代码
## 11月20
    1.新建文件夹
    2.vibe coding

## 雷达链路（ROS 1 Noetic）

仅实现雷达；`src/fusion` 保持原样。参考 T-DT 的背景 KD-tree / 欧式聚类思路，以及原 `radar_learning` 的最远点背景采集，将 ROS 2 参考实现适配为现有 Docker 可用的 ROS 1 节点。原 `cluster.cpp` 中的 α–β 跟踪已移出，使用独立的真正 KF。

```text
/ws_points_raw (ws_scan, 10Hz)
  → localization: T_map_lidar、静态 TF、启动背景采集
      ├─ /radar/background（锁存，完成后固定）
      └─ /radar/cloud_map
           → foreground_Kdtree: 近点剔除、背景 KD-tree、双频输出
               ├─ high: 全距离单帧前景，跟随输入约 10Hz
               └─ low: 远距离前景滑动窗口，1~5Hz
                    → cluster: 两路独立聚类、尺寸/离地高度筛选、不同颜色观测框
                         → kalman_filter: 时间重排、高频优先、关联、确认、KF
                              → /radar/tracks + RViz 位置框 / ID / 速度箭头
```

`custom_handler` 不再需要，其功能并入 `foreground_Kdtree`。`src/lidar/radar_common` 只存共享消息和工具头文件，不增加运行节点。包名分别为 `et3_localization`、`et3_foreground`、`et3_cluster`、`et3_kalman`、`et3_radar_msgs`，避免与其他工程同名包冲突。

## 在现有雷达 Docker 环境编译与运行

所有编译、ROS 节点、测试和 RViz 都在容器中执行。`docker/compose.yaml` 继承 `/home/mindu/radar/radar_docker/compose.dev.yaml` 的开发服务，使用已有 `radar-et3:noetic` 镜像，将本目录挂载到 `/work/et3_ws`。新增独立服务 `et3-ca016-et3-1`，不重启正在使用的 VS Code 容器，也不修改参考工程。没有新增 apt/pip 依赖。RViz 默认使用 Mesa 软件渲染，避免容器未映射显卡设备导致的驱动错误；有完整 GPU 映射时可设置 `ET3_SOFTWARE_RENDERING=0`。

```bash
cd /home/mindu/ET3_CA016
./scripts/container.sh build
./scripts/container.sh test
./scripts/container.sh launch
# 桌面终端中启动 RViz；脚本复制当前用户的 Xauthority cookie，不使用 xhost +
./scripts/container.sh launch rviz:=true
```

先按原雷达工程的方式启动 ET3 驱动，确保 `/ws_points_raw` 在 `http://127.0.0.1:11321` 上发布。此工程不重复启动驱动。`launch` 在前台运行，Ctrl+C 停止本次启动的节点；`./scripts/container.sh stop` 停止新开发容器。`shell` 打开已 source 工作空间的容器终端。编译日志可自行重定向到 `.logs/build.log`；测试日志在 `.logs/tests/`。

要改 ROS master，可在执行脚本前设置 `ET3_ROS_MASTER_URI`；使用其他端口时 `launch` 会从 URI 提取端口。测试始终使用独立 master（默认 11339，可设 `ET3_TEST_PORT`），不向驱动发布消息、不控制硬件，测试结束自动关闭所启动进程。测试期间不要另外占用该测试端口。

## 第一次接实机必须设置的参数

统一配置：`src/lidar/localization/config/radar.yaml`。参数均有中文单位和意义注释，启动时读入；修改后重启生效。可传 `config:=/work/et3_ws/你的配置.yaml` 加载另一套配置。所有 ROS 话题都可以通过标准 remap 改名。

1. `lidar_frame` / `input_topic` 与实际驱动一致；当前默认 `ws_scan`、`/ws_points_raw`。
2. `translation`、`rotation_rpy_deg` 是雷达坐标到地图坐标的外参。`map` 取地面 Z=0、Z 轴向上。`translation` 是雷达原点在 map 下的位置，旋转顺序为 `Rz(yaw) Ry(pitch) Rx(roll)`，角度单位为度。默认全零只是可启动示例，不能当作实机标定结果。
3. `far_distance_threshold`、`accumulation_window_sec`、`accumulated_hz` 控制远处特化。窗口长度与输出频率独立；例如 1.2 秒窗口、2Hz 输出，每次仍保留最近 1.2 秒点云，发布后不清空。窗口越长点越密，但移动拖影和延迟越大。
4. 机器人尺寸/框底高度与两路聚类距离、最小点数。它们是实验室起始值，尚无实机数据证明适合比赛车辆。`min_size/max_size` 顺序是水平长边、水平短边、高度，包围框对齐 map 坐标轴。
5. 若低频设为 1Hz，`low_confirmation_gap` 应大于 1 秒，`low_lost_timeout` 更长；默认分别为 1.5 秒、3 秒。若有显著掉帧需进一步放宽。

`min_range=0.1` 始终表示雷达原点到点的三维距离，非地面高度。点已转换到 map 后会先减去雷达在 map 下的位置再算距离，不会错误剔除 map 原点附近的机器人。

## 背景与定位接口

启动后从首个非空点云开始采集 `background_duration` 秒，且至少接收 `background_min_frames` 帧。按雷达坐标下的方位角/俯仰角分桶，每桶取整个采集期间最远点；变换到 map 后可做体素降采样。完成后锁存发布一次背景，KD-tree 前景剔除才开始工作。背景此后不更新；需要重采时重启整条链路。

最远点策略只能减少临时遮挡的影响，采集期间始终静止且挡住背景的机器人仍可能进入背景。因此尽量保持背景采集区域无目标。固定背景也意味着后来放入的静止物体仍会作为前景，几何筛选不能保证识别物体类别。

未来场地定位接口：设置 `localization/mode: external`，向 `/radar/localization/external_transform` 发布 `geometry_msgs/TransformStamped`，要求父 `map`、子 `ws_scan`（或对应配置），内容仍是 `T_map_lidar`。推荐由定位节点锁存发布。接收首个合法外参后固定下来，再采集背景；运行中忽略后续外参，避免背景和轨迹混用坐标。当前不实现场地地图配准、GICP 或自动标定。

## 双频融合与确认语义

- 高频覆盖全距离，低频只累积超过远距离阈值的**前景**。低频频率随点云时间触发；输入停止时不会反复发布旧点云。窗口按 `(最新时间-window, 最新时间]` 清理，空前景帧也推进窗口。
- 两路进入同一雷达轨迹集合，相机不参与。用 `[x,y,vx,vy]` 恒速 KF，按真实时间间隔构造过程噪声，Joseph 形式更新协方差。Z 和尺寸保存最近观测，垂直速度为 0。
- 观测先等待 `reorder_delay`（默认 120ms）进行时间排序，同采集时间高频先处理。低频框若与其时间之前 `nms_time_window=100ms` 内任一高频框的 XY 中心距离小于 `nms_distance_threshold=0.7m`，就丢弃该低频框；该规则作用于全部距离。这里按需求实现的是距离抑制，不是 3D IoU NMS。
- `min_confirm_hits=3` 由每个来源独立连续计数，任一来源达到即确认。高频空帧不会清空低频计数，反之亦然；本来源确实漏检才重置本来源计数。超过本来源确认间隔重新计数。被高频抑制的低频观测不作为低频漏检处理。
- 每个累积点保留原始采集时间，观测框携带最新支持点时间。重叠窗口中相同的历史点不能重复增加确认次数、反复拉动速度或延长寿命。单次误检不会仅靠窗口反复发布就确认。
- 两路寿命独立，任一路最近命中仍在有效寿命内就保留轨迹。无任何观测输入时，发布定时器仍会清理过期轨迹及 Marker。低频观测噪声比高频大，减少历史拖影对速度的影响。
- 关联采用欧式距离和马氏距离双门限，再按代价进行一对一贪心分配。密集交叉或遮挡后重新出现仍可能换 ID，ID 只是几何轨迹编号，不代表敌我或兵种。

零时间戳、错误 frame、重复/倒序帧会告警并丢弃。超过重排缓冲而迟到的观测也会丢弃。录包循环或 ROS 时间回拨时应重启整条链路，重新建立背景和轨迹；不会把新时间轴悄悄混到旧状态里。

## 话题与可视化

所有后级消息位于 `map` 坐标系，时间戳使用原始点云采集时间。`CloudWindow` 携带窗口起点和逐点时间，`DetectionArray` 携带来源、窗口、尺寸和支持时间。`TargetStateArray` 携带位置、速度、4×4 行主序协方差、最近命中和预测状态，供未来独立融合节点订阅。

| 话题 | 内容 |
|---|---|
| `/radar/cloud_map` | 变换后的当前点云 |
| `/radar/background`、`background_ready` | 锁存背景与初始化状态 |
| `/radar/foreground/high`、`low` | 带时间元数据的双频点云 |
| `/radar/foreground/high_cloud`、`low_cloud` | RViz 可直接订阅的 PointCloud2 |
| `/radar/detections/high`、`low` | 两路机器人候选 |
| `/radar/tracks` | 已确认轨迹，按发布时刻外推的状态 |
| `/radar/markers/high`、`low`、`tracks` | 观测框、滤波框、ID、速度箭头 |

RViz 配置在 `src/lidar/localization/rviz/radar.rviz`：背景灰色，高频点/框青色，远处累积点/框橙色，确认轨迹绿色、预测轨迹黄色，箭头表示 `velocity * prediction_horizon` 的位移。RViz 使用本工程的 `et3_rviz` 启动器，复用了现有雷达 Docker 的 Qt 原生窗口修复，并关闭旧版 RViz 的阻塞式 EOL 弹窗；已在当前桌面实际检查渲染。默认配置订阅 `/radar`，若改 launch 的 `namespace` 或 `map_frame`，需相应修改 RViz 配置。

## 验证与边界

`tests/integration.py` 使用真实 ROS 节点、消息和独立 master，覆盖外参/背景/近点过滤/全距离高频/远处累积/稀疏目标确认/Marker、双频到达顺序颠倒、单帧历史点重复、断流超时、KF 速度和协方差、错误参数以及场地定位预留接口。正式参数不被测试改写。

合成点云验证的是算法与消息行为，不代表已经验证实机点数下的 10Hz 性能、真实外参或比赛场景准确率。实机使用前应以实际点云调整外参、背景距离、聚类/尺寸门限和噪声参数。


2026-11-20 验证结果：Noetic 容器 Release 编译、安装和集成检查通过；3Hz 在 10Hz 输入下保持 0.4/0.3/0.3 秒节奏；RViz 实际显示背景、双频点云/框、轨迹和速度箭头。原始驱动未启动，未对实机或比赛场地作性能/精度结论。
