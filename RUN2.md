# RUN2：脚本操作手册与后续处理

汇总当前仓库里常用脚本的用法、产物位置，以及采图后如何把 PCD 导入定位链路。
配置以全局 [et3.yaml](src/lidar/localization/config/et3.yaml) 为准；相机相关的
`camera_pipeline.yaml`、`laboratory.yaml` 仍保持独立（格式/用途不同）。

> 命令默认在仓库根目录执行：
>
> ```bash
> cd /home/mindu/ET3_CA016
> ```

---

## 0. 脚本速查

| 脚本                                  | 用途                              | 常用命令                                            |
| ------------------------------------- | --------------------------------- | --------------------------------------------------- |
| `start.sh`                            | 一键启动雷达/相机/融合链路        | `./start.sh`、`./start.sh restart --no-build`       |
| `scripts/start-camera-radio.sh`       | 相机+无线电模式（无雷达）         | `./scripts/start-camera-radio.sh`                   |
| `scripts/container.sh`                | 容器内编译/启动/测试入口          | `./scripts/container.sh build`、`test`              |
| `scripts/lidar-capture.sh`            | 雷达采图建 PCD                    | `./scripts/lidar-capture.sh`                        |
| `scripts/camera-pipeline.sh`          | 宿主机相机检测进程                | `./scripts/camera-pipeline.sh start`                |
| `scripts/camera-dashboard.sh`         | Qt 相机/融合监控界面              | `./scripts/camera-dashboard.sh start`               |
| `scripts/camera_calibration.py`       | 相机内参/参考点外参               | `./scripts/camera_calibration.py status`            |
| `scripts/extrinsic_calibration.sh`    | 相机外参快捷入口                  | `./scripts/extrinsic_calibration.sh`                |
| `scripts/camera-lidar-calibration.sh` | 相机-雷达手眼标定                 | `./scripts/camera-lidar-calibration.sh capture`     |
| `scripts/station_pose.py`             | 读取当前 `T_map_lidar`            | 容器内运行                                          |
| `scripts/station_config.py`           | 同步站位到 GICP 初值/相机 profile | `python3 scripts/station_config.py --pose-file ...` |
| `scripts/live_check.py`               | 实机数据流检查                    | 容器内运行                                          |
| `scripts/stop_pipeline.py`            | 只停本工程处理链路                | 容器内运行                                          |
| `scripts/verify-deploy.sh`            | 校验 Compose 挂载/串口组合        | `./scripts/verify-deploy.sh`                        |
| `scripts/verify-models.sh`            | 校验相机模型文件                  | `./scripts/verify-models.sh`                        |
| `scripts/configure-intellisense.sh`   | 生成 C++ 索引                     | Dev Container 内运行                                |
| `scripts/ros-shell.sh`                | Dev Container 交互 shell          | Dev Container 终端                                  |
| `open-vscode.sh`                      | 打开 Dev Container 工作区         | `./open-vscode.sh`                                  |

---

## 1. 日常启动与停止

### 1.1 一键启动 `start.sh`

```bash
./start.sh                        # 编译 + 确保真实点云 + 启动链路 + 相机 + RViz
./start.sh --headless             # 不开 RViz
./start.sh --no-build             # 不重新编译
./start.sh --no-camera            # 只跑雷达链路，不启动相机
./start.sh restart --no-build     # 重启处理链路并重新加载配置/背景
./start.sh status                 # 驱动、容器、相机、链路检查
./start.sh stop                   # 只停本工程处理节点，保留雷达驱动和 Master
```

行为要点：

- 读取 `et3.yaml` 的 `fusion.input_mode`：

  - `camera_lidar`：启动雷达驱动、定位/前景/聚类/跟踪、相机桥、融合；
  - `camera_radio`：自动转到 `scripts/start-camera-radio.sh`。

- 串口节点由环境变量决定，不设置就不启动：

  ```bash
  export ET3_RADIO_TTY=/dev/serial/by-id/...      # 只读无线电
  export ET3_REFEREE_TTY=/dev/serial/by-id/...    # 裁判上报
  ```

- 链路就绪后自动执行站位同步：容器内 `station_pose.py` → 宿主机
  `station_config.py`，把当前 `T_map_lidar` 写回 `et3.yaml` 的 GICP 初值和相机 profile。

- 背景来源由 `localization.background_source` 决定：

  - `map_pcd`：启动即加载 `background_pcd`，不需要空场；
  - `live`：等待 `background_duration` 秒实时采集，期间场地尽量空置。

### 1.2 相机+无线电模式

```bash
./scripts/start-camera-radio.sh [start|restart|stop|status] [--headless] [--no-build]
```

前置：`et3.yaml` 中 `fusion.input_mode: camera_radio`。该模式不启动雷达、定位和采图。

### 1.3 只操作容器

```bash
./scripts/container.sh build     # 容器内 catkin_make
./scripts/container.sh shell     # 容器内交互 shell
./scripts/container.sh launch    # 直接 roslaunch radar.launch
./scripts/container.sh stop      # 停止 et3 和 camera 容器
```

手动调试雷达链路时常用：

```bash
./scripts/container.sh launch rviz:=true \
  radio_receiver:=false referee_report:=false \
  camera_bridge:=false fusion:=false
```

可传的 launch 参数：`rviz:=true|false`、`radio_receiver:=`、`referee_report:=`、
`camera_bridge:=`、`fusion:=`、`config:=/path/et3.yaml`、`namespace:=radar`。

### 1.4 开发环境

```bash
./open-vscode.sh                 # 宿主机：用 Dev Container 打开工作区
./scripts/ros-shell.sh           # Dev Container 集成终端
./scripts/configure-intellisense.sh   # 容器内 /work/et3_ws 下生成 compile_commands.json
```

---

## 2. 雷达采图 → 生成 PCD → 导入定位

这是最常做的后续处理。采图工具独立于在线链路，不会改节点。

### 2.1 采图

```bash
./scripts/lidar-capture.sh                 # 启动 mapper + Qt 映射窗口
./scripts/lidar-capture.sh status          # 查看 mapper / GUI / 驱动
./scripts/lidar-capture.sh check           # 检查 /ws_points_raw 是否有真实点云
./scripts/lidar-capture.sh check-mapper    # 等待 mapper 状态话题
./scripts/lidar-capture.sh stop            # 停止（未保存的图会丢失）
```

常用参数：

| 参数                               | 默认                             | 说明                                       |
| ---------------------------------- | -------------------------------- | ------------------------------------------ |
| `--topic`                          | `/ws_points_raw`                 | 原始点云话题                               |
| `--out-dir`                        | `.logs/lidar_capture`            | PCD/YAML/PNG 输出目录                      |
| `--min-hits`                       | `3`                              | 体素至少被 N 帧观测到才保留（过滤行人）    |
| `--min-span`                       | `1.5`                            | 体素至少要持续观测的秒数                   |
| `--map-voxel`                      | `0.06`                           | 地图体素边长，米                           |
| `--match-voxel` / `--source-voxel` | `0.2` / `0.15`                   | GICP 目标/源体素                           |
| `--min-range` / `--max-range`      | `0.5` / `30`                     | 距离裁剪，米                               |
| `--fitness-threshold`              | `0.15`                           | GICP 跟踪 fitness 阈值                     |
| `--carve`                          | 关                               | 自由空间雕刻（高级）                       |
| `--no-driver`                      | 关                               | 不自动拉起雷达驱动                         |
| `--skip-check`                     | 关                               | 跳过启动前的点云检查                       |
| `--no-gui`                         | 关                               | 只跑 mapper，不开窗口                      |
| `--start-enabled`                  | 关                               | 启动即开始建图（默认暂停）                 |
| `--pose-log PATH`                  | 空                               | 输出 `map<-ws_scan` 位姿 CSV（手眼标定用） |
| `--driver-root DIR`                | `/home/mindu/radar/radar_docker` | 雷达驱动工程                               |

窗口操作：

1. 确认左侧状态里能看到原始点云；
2. 点 **Start mapping**，缓慢移动雷达（建议先停在工作站位再按 Start，使地图原点尽量落在工作位置）；
3. 观察 **GICP fitness**、**Stable points**；
4. 点 **Save map PCD** 保存；**Clear map** 清空重来；
5. 关闭窗口或 `./scripts/lidar-capture.sh stop` 结束。

无人值守采图：

```bash
./scripts/lidar-capture.sh --no-gui --start-enabled \
  --out-dir .logs/lidar_capture --pose-log .logs/lidar_capture/pose.csv

# 采完后触发保存（std_srvs/Trigger；返回保存路径）
docker compose -f docker/compose.yaml exec -T et3 bash -lc '
  source /opt/ros/noetic/setup.bash
  rosservice call /lidar_capture/save
'
```

注意：`--out-dir` 和 `--pose-log` 必须位于仓库内（容器挂载为 `/work/et3_ws`），
否则脚本会回退到 `.logs/lidar_capture` 或直接拒绝。无 GUI 保存只写 `.pcd`；
`.yaml` 元数据和 `.png` 截图由 GUI 保存时生成。

### 2.2 产物

默认输出到 `.logs/lidar_capture/`：

```text
lidar_map_YYYYmmdd_HHMMSS.pcd    # 地图点云（x y z）
lidar_map_YYYYmmdd_HHMMSS.yaml   # 元数据：点数、fitness、参数、范围、采集时间
lidar_map_YYYYmmdd_HHMMSS.png    # 窗口截图，便于快速目检
```

导入前先看 `.yaml`：

| 字段                           | 含义                                                     |
| ------------------------------ | -------------------------------------------------------- |
| `stable_points`                | 稳定地图点数                                             |
| `gicp_fitness`                 | 建图时跟踪 fitness，越小越好（正常 < 0.15）              |
| `frames`                       | 参与建图的帧数                                           |
| `bounds_m`                     | 地图包围盒，确认没有异常离群点                           |
| `fallback_display_cloud: true` | 保存服务不可用，存的是降采样显示云，精度较低，建议重保存 |
| `frame_id`                     | 地图坐标系名（通常 `map`）                               |
| `note`                         | 地图原点 = 按下 Start 时雷达的位姿                       |

> 地图原点由采图开始时的雷达位姿决定。换图后 `map` 坐标系整体改变，
> 相机参考点和融合的 `field_to_map_*` 都要按新图重新对应。

### 2.3 导入定位链路（重点）

以最新的 `lidar_map_20261204_184829.pcd` 为例：

```bash
# 1. 先停处理链路（雷达驱动保留）
./start.sh stop

# 2. 备份当前 PCD
stamp=$(date +%Y%m%d_%H%M%S)
cp src/lidar/localization/config/RM2026.pcd \
   src/lidar/localization/config/backup/RM2026.pcd.$stamp

# 3. 用新地图替换（也可以保留原文件名以外的新名字，见下）
cp .logs/lidar_capture/lidar_map_20261204_184829.pcd \
   src/lidar/localization/config/RM2026.pcd

# 4. 编辑 et3.yaml 的 localization 段：
#    mode: gicp
#    gicp_map_pcd: config/RM2026.pcd
#    background_source: map_pcd        # 用新地图做背景
#    background_pcd: config/RM2026.pcd # 必须与 gicp_map_pcd 一致
#    gicp_initial_translation: [0.0, 0.0, 0.0]
#    gicp_initial_rpy_deg: [0.0, 0.0, 0.0]

# 5. 重启并检查
./start.sh restart --no-build
rostopic echo -n1 /radar/localization/gicp_fitness
rostopic echo -n1 /radar/localization/gicp_aligned
```

关键点：

- **`background_pcd` 必须一起换**。当前默认 `background_source: map_pcd`，
  如果只换 `gicp_map_pcd` 而不换 `background_pcd`，前景差分仍拿旧地图做背景，
  会导致大量静态点被判成前景。

- **先清零 GICP 初值**。旧地图的 `gicp_initial_*` 对新图没有意义；配准成功后
  `start.sh` 会自动把新的初值写回 `et3.yaml`（备份在 `.logs/station/et3.yaml.*`）。

- 如果 GICP 不收敛：

  - 把已知的大致位姿填进 `gicp_initial_translation` / `gicp_initial_rpy_deg`；
  - 检查新图是否和现场一致、是否采到了离群点；
  - 适当放宽 `gicp_fitness_threshold`（当前 0.45）或调整 `gicp_voxel_size`。

- 也可以用绝对路径，或保留新文件名：

  ```yaml
  localization:
    gicp_map_pcd: /work/et3_ws/.logs/lidar_capture/lidar_map_20261204_184829.pcd
    background_pcd: /work/et3_ws/.logs/lidar_capture/lidar_map_20261204_184829.pcd
  ```

  相对路径按 `et3_localization` 包目录解析（`src/lidar/localization/`）。

- 只想用实时采集背景时，改为 `background_source: live`，这样不需要 `background_pcd`。

- 新图点数较多时，启动会多做一次体素降采样：
  `background_voxel_size`（背景，默认 0.03）和 `gicp_voxel_size`（配准，默认 0.1）。

### 2.4 换图后的连锁处理

| 需要检查                 | 原因                            | 处理                                                                        |
| ------------------------ | ------------------------------- | --------------------------------------------------------------------------- |
| 相机外参/profile         | `map` 原点随新图改变            | `start.sh` 会用当前站位自动重算；也可跑 `camera-lidar-calibration.sh apply` |
| `laboratory.yaml` 参考点 | 参考点是旧 `map` 坐标           | 重新采集参考图并标定 `extrinsics`                                           |
| `fusion.field_to_map_*`  | 官方赛场坐标到 `map` 的映射变了 | 按新图重新填写                                                              |
| 裁判小地图               | 依赖融合坐标                    | 换图后先确认融合目标位置正确                                                |

### 2.5 回滚地图

```bash
./start.sh stop
cp src/lidar/localization/config/backup/RM2026.pcd.<stamp> \
   src/lidar/localization/config/RM2026.pcd
# 再把 et3.yaml 的 gicp_map_pcd/background_pcd 和 gicp_initial_* 改回旧值
./start.sh restart --no-build
```

---

## 3. 相机标定

配置文件：`src/camera/calibration/config/laboratory.yaml`。

### 3.1 内参 + 参考点外参

```bash
./scripts/camera_calibration.py status          # 先看缺什么、下一步命令

./scripts/camera_calibration.py capture         # 采集棋盘图（自动拍 90 张）
./scripts/camera_calibration.py intrinsics      # 解内参

./scripts/camera_calibration.py reference       # 保存外参参考图（空格/回车保存，Q 取消）
# 编辑 laboratory.yaml 的 extrinsics.world_points_meters，
# 按点击顺序填写至少 4 个 map 坐标 [x, y, z]，单位米
./scripts/camera_calibration.py extrinsics      # 点参考点并解外参，自动同步 profile
./scripts/extrinsic_calibration.sh              # 等价快捷入口

./scripts/camera_calibration.py import          # 已有内参/外参时重新合并 profile
```

产物：

- `data/intrinsics.yaml`：内参；
- `data/extrinsics.yaml`：map → camera；
- `data/laboratory.yaml`：合并 profile，相机流程实际读取它；
- `data/backup/`：覆盖前的备份。

改完 profile 后重启相机流程：

```bash
./scripts/camera-pipeline.sh restart
```

### 3.2 相机-雷达手眼标定

适用于相机和雷达刚性连接、标定板固定、整体移动的场景。

```bash
./scripts/camera-lidar-calibration.sh capture   # mapper + 相机采板，自动求解
./scripts/camera-lidar-calibration.sh solve     # 手动重解
./scripts/camera-lidar-calibration.sh apply \
  --lidar-map-pose X Y Z ROLL PITCH YAW \
  --yes                     # 海康直连：按原图方向写回 profile
./scripts/camera-lidar-calibration.sh status
```

- `capture`：雷达 mapper 以无窗口模式启动并输出位姿 CSV 到
  `.logs/camera_lidar_calib/`；保持标定板固定，缓慢移动相机+雷达刚体；
  `--no-solve` 可只采集。
- `apply`：把 `T_lidar_cam` 换算成当前站位的固定 camera profile；
  仅在 ROS2 输入旋转时加 `--camera-rotate-180`，对应 `camera_pipeline.yaml` 的 `camera.rotate_180: 1`。
- 结果为 `src/camera/calibration/data/lidar_extrinsics.yaml`。
- 换地图或移动站位后，`start.sh` 会自动用这份手眼结果重算 profile。

---

## 4. 相机检测与监控

### 4.1 相机检测进程（宿主机）

```bash
./scripts/camera-pipeline.sh build      # 编译
./scripts/camera-pipeline.sh start      # 启动并等待新 state.json
./scripts/camera-pipeline.sh stop
./scripts/camera-pipeline.sh restart
./scripts/camera-pipeline.sh status     # PID、state.json 年龄
./scripts/camera-pipeline.sh test       # ByteTrack 回归
```

- 配置文件：`src/camera/pipeline/config/camera_pipeline.yaml`；
- 图像源 `camera.source: aravis | ros2`；
- 产物：`.logs/camera/state.json`、`.logs/camera/frame-*.jpg`、`.logs/camera/pipeline.log`；
- 容器内 `camera_bridge.py` 轮询 `state.json`，发布 `/radar/camera/observations`。

### 4.2 监控界面

```bash
./scripts/camera-dashboard.sh start
./scripts/camera-dashboard.sh status
./scripts/camera-dashboard.sh stop
```

- 需要桌面 `DISPLAY` 和 `xauth`；日志 `.logs/live/camera_dashboard.log`。
- 右侧显示由 `et3.yaml` 的 `dashboard.minimap.source` 决定：
  - `pcd_map`：渲染 `localization.gicp_map_pcd`（红=雷达轨迹，绿=相机检测）；
  - `camera_frame`：最新 `.logs/camera/frame-*.jpg`；
  - `field_image`：`field.jpg` + 融合叠加。
- `dashboard.minimap.pcd_path` 可单独覆盖要显示的 PCD；
- 改完 `dashboard` 段需要重启 dashboard。

---

## 5. 站位同步（自动/手动）

`start.sh` 在链路就绪后自动做两件事：

1. 容器内 `station_pose.py` 读取 `/radar/extrinsics` 的 `T_map_lidar`；
2. 宿主机 `station_config.py` 更新：
   - `et3.yaml` 的 `gicp_initial_translation` / `gicp_initial_rpy_deg`；
   - 相机 profile（优先使用 `data/lidar_extrinsics.yaml` 的手眼结果）。

手动执行：

```bash
docker compose -f docker/compose.yaml exec -T et3 bash -lc '
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  python3 /work/et3_ws/scripts/station_pose.py
' > .logs/live/station_pose.json

python3 scripts/station_config.py --pose-file .logs/live/station_pose.json
python3 scripts/station_config.py --pose-file .logs/live/station_pose.json --skip-camera
```

- 阈值：`--threshold-translation 0.02`、`--threshold-rotation-deg 0.5`，
  小变化会跳过，避免频繁改文件；
- 修改前备份在 `.logs/station/et3.yaml.<stamp>`；
- 只移动了相机/雷达安装姿态、但站位没变时，仍需重新做手眼或参考点外参。

---

## 6. 检查、测试与验收

### 6.1 部署/资源检查（宿主机）

```bash
./scripts/verify-deploy.sh     # Compose 挂载目录、串口组合
./scripts/verify-models.sh     # 模型文件存在且 SHA256 匹配
```

### 6.2 实机数据流检查（容器内）

```bash
docker compose -f docker/compose.yaml exec -T et3 bash -lc '
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  python3 /work/et3_ws/scripts/live_check.py raw --timeout 10
  python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 15
  python3 /work/et3_ws/scripts/live_check.py camera --timeout 10
'
```

- `raw`：真实点云 + `ws_scan` 坐标系；
- `pipeline`：背景就绪、高频/低频前景、轨迹；
- `camera`：`/radar/camera/image_raw` 图像（需要海康相机节点在运行，例如 `./scripts/container.sh camera`）。

### 6.3 回归测试

```bash
./scripts/container.sh test            # 合成点云/融合/串口全链路（独立 master 11339）
./scripts/container.sh test-serial     # 伪串口回归
```

真实串口联调：

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...
export ET3_REFEREE_TTY=/dev/serial/by-id/...
./scripts/container.sh test-serial-live --timeout 60
```

其他测试/演示脚本：

| 文件                                          | 说明                                            |
| --------------------------------------------- | ----------------------------------------------- |
| `tests/camera_calibration.py`                 | 生成棋盘图，离线验证内外参和 YAML 导入          |
| `tests/camera_lidar_calibration.py`           | 离线验证手眼求解和 profile 转换，无需相机/ROS   |
| `tests/hikrobot_live.py`                      | 实机海康图像验收                                |
| `tests/visual_demo.py --duration 30`          | 向 `/qa/raw` 发布合成场景，供 RViz 观察双频链路 |
| `tests/serial_io.py` / `tests/serial_live.py` | 串口回归/实机联调                               |

---

## 7. 日志与产物位置

| 路径                                    | 内容                             |
| --------------------------------------- | -------------------------------- |
| `.logs/live/launch.log`                 | 雷达链路 roslaunch 日志          |
| `.logs/live/build.log`                  | 容器增量编译日志                 |
| `.logs/live/camera_radio*.log`          | 相机+无线电模式日志              |
| `.logs/live/camera_dashboard.log`       | 监控界面日志                     |
| `.logs/live/station_pose.json`          | 最近一次站位同步输入             |
| `.logs/camera/state.json`               | 相机检测快照（序号/检测框/位置） |
| `.logs/camera/frame-*.jpg`              | 相机快照                         |
| `.logs/camera/pipeline.log`             | 宿主机相机进程日志               |
| `.logs/lidar_capture/*.pcd/.yaml/.png`  | 采图地图及时元数据               |
| `.logs/camera_lidar_calib/*.csv`        | 手眼标定的板位姿/雷达位姿        |
| `.logs/station/et3.yaml.*`              | 自动同步前的配置备份             |
| `.logs/tests/*.log`                     | 回归测试日志                     |
| `src/lidar/localization/config/backup/` | 历史 PCD 和旧配置                |

清理建议：只删不需要的 `.logs/lidar_capture` 旧图和 `.logs/tests`；保留
`config/backup/` 与 `.logs/station/`，换图/回滚时要用。

---

## 8. 常见后续处理清单

### 8.1 换了一张新 PCD

- [ ] 备份旧 `RM2026.pcd`；
- [ ] 复制新 PCD 到 `src/lidar/localization/config/`；
- [ ] `et3.yaml` 同时更新 `gicp_map_pcd` 和 `background_pcd`；
- [ ] 清零 `gicp_initial_translation` / `gicp_initial_rpy_deg`；
- [ ] `./start.sh restart --no-build`；
- [ ] 检查 `gicp_fitness`、`gicp_aligned`；
- [ ] 确认相机 profile 和 `fusion.field_to_map_*` 已按新 `map` 重新对应。

### 8.2 背景全是前景 / 墙壁被当成机器人

优先检查 `localization.background_pcd` 是否还是旧地图；`map_pcd` 模式下它必须与
`gicp_map_pcd` 一致。也可以临时改 `background_source: live` 对比。

### 8.3 相机位置明显不对

- 确认 `camera_pipeline.yaml` 的 `calibration.profile` 指向当前 `laboratory.yaml`；
- 站位同步是否执行成功（看 `start.sh` 输出里的 `[sync]` 行，失败时会提示“沿用现有配置”）；
- 换图后参考点失效，需要重做 `camera_calibration.py reference/extrinsics`；
- 海康直连不用旋转标志；仅在 ROS2 旋转输入时保持 `camera.rotate_180: 1` 与 `camera-lidar-calibration.sh apply --camera-rotate-180` 一致。

### 8.4 相机检测没起来

- `./scripts/camera-pipeline.sh status` 看 PID 和 `state.json` 年龄；
- `tail -40 .logs/camera/pipeline.log`；
- 模型缺失先跑 `./scripts/verify-models.sh`；
- 容器桥没观测：检查 `/radar/camera/observations` 和 `.logs/live/launch.log`。

### 8.5 GICP 不收敛

- 新图与原图差异大时，必须给 `gicp_initial_*` 一个大致值；
- 检查 `gicp_fitness` 是否在阈值 0.45 以下；
- 地图离群点多时重新采图（增大 `--min-hits` / `--min-span`）；
- 确认采图 map 与当前 `map_frame` 定义一致。

### 8.6 串口/裁判异常

- 设备用 `/dev/serial/by-id/...`，比 `/dev/ttyUSB*` 稳定；
- 无线电和裁判必须是两个不同设备；
- 看 `/radar/radio/status`、`/radar/referee_link/status`；
- 联调用 `container.sh test-serial-live --timeout 60`，失败时按输出的帧数统计排查。

---

## 9. 修改配置后要重启什么

| 改动                                          | 操作                                                                        |
| --------------------------------------------- | --------------------------------------------------------------------------- |
| `et3.yaml` 雷达/定位/前景/聚类/跟踪/融合/串口 | `./start.sh restart --no-build`                                             |
| `et3.yaml` 的 `dashboard` 段                  | `./scripts/camera-dashboard.sh stop && ./scripts/camera-dashboard.sh start` |
| `et3.yaml` 的 `fusion.input_mode`             | 重新运行 `./start.sh`（自动选择链路）                                       |
| `camera_pipeline.yaml`                        | `./scripts/camera-pipeline.sh restart`                                      |
| `laboratory.yaml` / 相机 profile              | `./scripts/camera-pipeline.sh restart`                                      |
| C++ 节点代码                                  | `./scripts/container.sh build`，再 `./start.sh restart --no-build`          |
| 相机桥/串口 Python 节点                       | 重新 `./start.sh restart --no-build`（或对应 launch）                       |
