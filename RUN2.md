# RUN2：常用脚本怎么用

这份文档讲怎么启动和停止系统、怎么扫一张新地图并换进去、怎么标定相机，以及出问题时先查哪里。

命令默认在仓库根目录执行：

```bash
cd /home/mindu/ET3_CA016
```

先记住三件事：

- 运行参数基本都在一个文件里：[et3.yaml](src/lidar/localization/config/et3.yaml)。改完要重启才生效，对照表见第 9 节。
- 有两类文件不在 et3.yaml 里：相机检测的 `src/camera/pipeline/config/camera_pipeline.yaml`，和相机标定文件。标定目录里有两个同名的 `laboratory.yaml`：`src/camera/calibration/config/laboratory.yaml` 是标定时用的设置（棋盘尺寸、参考点坐标），`src/camera/calibration/data/laboratory.yaml` 是标定结果，相机运行时读的是它。
- 宿主机上没有 ROS 命令（`rostopic`、`rosservice` 等），要进容器跑。下面凡是写“在容器里跑”的，都用这个写法，把最后一行换成要跑的命令：

```bash
docker compose -f docker/compose.yaml exec -T et3 bash -lc '
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  rostopic list
'
```

想要交互式的 shell，用 `./scripts/container.sh shell`。

---

## 0. 桌面控制台

在应用菜单搜索 **ET3 雷达站控制台**。也可以在工程根目录执行 `./control.sh`。新机器或移动工程目录后执行一次 `./control.sh --install`，即可为当前用户安装或更新菜单入口。界面使用宿主机的系统 Python、PyQt5、QtSvg、NumPy 和 PyYAML。打开控制台不需要 ROS Master，也不会自动打开设备。

| 页面 | 常用操作 |
| --- | --- |
| 系统总览 | 按当前 `fusion.input_mode` 启动、重启、查看状态或停止。可勾选跳过编译、无窗口运行，相机加雷达模式还可关闭相机。默认在右边显示融合监控生成的 ET3 抽样预览，无窗口模式不生成预览 |
| 相机与监控 | 单独启停相机检测、打开或关闭原有融合监控窗口、校验模型、测试跟踪和投影 |
| 建图与定位 | 检查点云、启动采图、打开 GICP 辅助配准。手动同步站位时选择对应 JSON 并确认写入 |
| 标定工具 | 查看文件状态、采集棋盘、求解内外参、采集手眼配对数据。选点和采集继续在原工具窗口里操作 |
| 检查与测试 | 部署检查、容器编译、合成场景全链路测试、虚拟串口测试和离线标定测试 |
| 耗时统计 | 从下拉菜单选择对应的运行日志或仿真日志，点「刷新统计」查看最新样本 |
| 配置与文件 | 打开配置、地图、标定文件、日志、截图目录和手册，启动驱动、恢复网络、管理授权 |

**雷达网络授权**　在「配置与文件」点击「更新授权」，在独立终端输入当前用户的系统密码，输入不回显。密码保存在桌面登录密钥环，需要 `python3-gi` 和 `gir1.2-secret-1`。密钥环解锁后，控制台调用默认本机雷达驱动的 `up` 或 `net-up` 时，sudo 会按需通过专用管道取用密码。控制台日志只记录脚本名和结果。点击「清除授权」可删除该条目，这不会清除系统已有的 sudo 会话缓存。换机、未保存或使用其他驱动目录时，在独立终端按提示授权。直接从交互终端运行原有脚本仍使用手动授权。

相机和串口等环境变量继承自启动控制台的进程，桌面入口不会读取其他终端里刚设置的变量。需要指定串口时，可按下节的方式设置后从该终端运行 `./control.sh`。

**操作与退出**　启动和重启沿用原脚本行为，会先停旧链路，雷达配准后可能自动同步站位。单个控制台一次执行一个前台任务。中断任务只尝试终止本地脚本进程组，已脱离的服务、容器内命令和独立终端可能继续运行。关闭控制台也不会停止后台服务。需要停机时请用对应的停止按钮，并在停止建图前保存地图。

**日志和截图**　「本次会话」汇总脚本输出和打开控制台后检测到的各日志新增内容，保存在 `.logs/control/`。也可以直接看某个源文件末尾，里面可能包含上一次运行的记录。大批量输出只在界面显示有限行，完整原始记录仍在各脚本自己的日志文件里。暂停只冻结显示，清屏不会删除文件。按 F11 切换全屏，按 F12 保存当前控制台 PNG 到 `.logs/control/screenshots/`，独立工具窗口不包含在截图内。

**计时口径**　任务栏中的秒数是脚本执行时间。算法日志约每秒采一次样，统计页取所选文件末尾 256 KiB 中每阶段最近最多 60 条，按升序第 ⌈0.95 × 样本数⌉ 项计算 P95。仿真数据来自独立测试场景，不能用作实机满载性能结论。

- `[VISION]` 的 `predict` 是异步工作线程内车辆模型 predict 调用耗时，`track+armor` 包含跟踪和装甲识别，`projection` 包含目标整理与地图投影。快照兼容原字段，`latency_ms` 仍表示距离最近一次非空检测结果的间隔。
- `[GICP]` 记录配准和 fitness，`[LiDAR]` 记录有效点数、前景点数和前景提取耗时。`[CLUSTER/high]` 与 `[CLUSTER/low]` 分别记录两个窗口的输入点数、候选簇、有效检测和处理耗时。
- `[TRACK]` 分开显示乱序缓冲等待和轨迹更新耗时，`[FUSION]` 记录定时估计阶段、有效槽位、来源、位置和观测年龄。各阶段异步运行，不能直接将这些样本相加作为端到端延迟。

### 脚本速查

| 想做什么 | 命令 |
| --- | --- |
| 启动整套系统 | `./start.sh` |
| 改了配置后重启 | `./start.sh restart --no-build` |
| 停止处理链路（雷达驱动保留） | `./start.sh stop` |
| 看各部分是否正常 | `./start.sh status` |
| 没有雷达，只用相机和无线电 | 把 et3.yaml 的 `fusion.input_mode` 改成 `camera_radio`，再 `./start.sh` |
| 用雷达扫地图 | `./scripts/lidar-capture.sh` |
| 相机内参、参考点外参 | `./scripts/camera_calibration.py status` |
| 相机和雷达的手眼标定 | `./scripts/camera-lidar-calibration.sh capture` |
| 相机检测进程（宿主机） | `./scripts/camera-pipeline.sh start` |
| 监控界面 | `./scripts/camera-dashboard.sh start` |
| 编译、进容器、跑测试 | `./scripts/container.sh build` / `shell` / `test` |
| 检查部署和模型文件 | `./scripts/verify-deploy.sh`、`./scripts/verify-models.sh` |

---

## 1. 启动和停止

### 1.1 一键启动

```bash
./start.sh                        # 编译、检查点云、启动链路、启动相机、打开 RViz 和 Qt 监控界面
./start.sh --headless             # 不开 RViz 和 Qt 监控界面
./start.sh --no-build             # 不重新编译
./start.sh --no-camera            # 不启动相机检测或相机桥，监控窗口只显示点云面板
./start.sh restart --no-build     # 重启处理链路（改了 et3.yaml 后用这个）
./start.sh status                 # 看驱动、容器、相机、数据流是否正常
./start.sh stop                   # 停止处理链路，雷达驱动和 ROS Master 保留
```

`./start.sh` 按顺序做这些事：

1. 检查雷达专用网口。无物理链路时检查 ET3 供电和网线。网卡地址或路由丢了会尝试恢复，可能需要 sudo 密码。
2. 在容器里增量编译（日志在 `.logs/live/build.log`），检查驱动与点云。没有收到符合条件的 ET3 帧就停止启动。
3. 用 roslaunch 启动定位、前景、聚类、跟踪、相机桥和融合，日志在 `.logs/live/launch.log`。
4. 等背景、前景和轨迹都有输出。
5. 把当前雷达站位同步进 et3.yaml 和相机外参，见第 5 节。
6. 启动宿主机上的相机检测进程，并确认 `/radar/camera/observations` 有消息。
7. 自动打开 Qt 监控界面（两个链路模式都支持，`--headless` 除外）。

et3.yaml 里的 `fusion.input_mode` 决定走哪条链路：

- `camera_lidar`（现在的设置）：上面这条完整链路。
- `camera_radio`：`start.sh` 直接转交给 `scripts/start-camera-radio.sh`，不启动雷达和定位。这条路径不认 `--no-camera`。

串口节点由环境变量决定，不设置就不启动无线电和裁判节点：

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...      # 只读无线电
export ET3_REFEREE_TTY=/dev/serial/by-id/...    # 裁判上报，读写
```

两个必须是不同的设备，否则脚本会报错退出。设备进了容器后固定叫 `/dev/ttyUSB0`（无线电）和 `/dev/ttyUSB1`（裁判），所以 et3.yaml 里的 `radio.device`、`referee_link.device` 不用跟着宿主机改。

背景来源由 `localization.background_source` 决定：

- 默认使用 `live`。保持雷达静止，配准后清场约 4 秒，让 ET3 采集背景。采集期间静止的车可能被当成背景，清场后可用 `./start.sh restart --no-build` 重采。
- 选择 `map_pcd` 时直接读 `background_pcd`。这只影响背景差分，实时扫描仍来自 ET3。

### 1.2 相机加无线电模式

这个模式不用雷达，也不用定位。先把 et3.yaml 的 `fusion.input_mode` 改成 `camera_radio`，再运行：

```bash
./scripts/start-camera-radio.sh [start|restart|stop|status] [--headless] [--no-build]
```

`input_mode` 不是 `camera_radio` 时，这个脚本会拒绝启动（`stop` 和 `status` 除外）。

### 1.3 只操作容器

```bash
./scripts/container.sh build     # 容器内编译（catkin_make）
./scripts/container.sh shell     # 进容器的交互 shell
./scripts/container.sh launch    # 只跑 roslaunch radar.launch，不带 start.sh 的检查
./scripts/container.sh stop      # 停止 et3 和 camera 容器
```

手动调试雷达链路时，可以只开一部分节点：

```bash
./scripts/container.sh launch rviz:=true \
  radio_receiver:=false referee_report:=false \
  camera_bridge:=false fusion:=false
```

`radar.launch` 的参数：`rviz`、`radio_receiver`、`referee_report`、`camera_bridge`、`fusion`、`config`（换一份 et3.yaml）、`namespace`（默认 `radar`）。

### 1.4 开发环境

```bash
./open-vscode.sh                      # 宿主机：用 Dev Container 打开工程
./scripts/ros-shell.sh                # Dev Container 里的终端自动加载 ROS 环境
./scripts/configure-intellisense.sh   # Dev Container 里生成 C++ 索引
```

---

## 2. 扫一张新地图，并换进定位

定位需要一张场地点云（PCD）。采图工具是独立的，不会改动在线链路的任何节点。

### 2.1 采图

```bash
./scripts/lidar-capture.sh                 # 启动建图程序和 Qt 窗口
./scripts/lidar-capture.sh status          # 看建图程序、窗口、驱动
./scripts/lidar-capture.sh check           # 检查 /ws_points_raw 有没有真实点云
./scripts/lidar-capture.sh check-mapper    # 等建图程序的状态话题
./scripts/lidar-capture.sh stop            # 停止。没保存的地图会丢
```

脚本会先检查点云，没有的话自动拉起雷达驱动（可能要 sudo 密码）。建图程序第一次运行会编译，之后源码没变就直接用。

窗口里的操作：

1. 先确认左侧能看到原始点云和帧率。
2. 把雷达放在**你想当作地图原点的位置**，再点 **Start mapping**。地图原点就是这一刻雷达所在的位置和朝向。
3. 缓慢移动雷达，盯着 **GICP fitness** 和 **Stable points**。顶部状态为 `tracking weak - move slower` 就放慢，`tracking lost` 就先暂停或点 **Clear map** 重来。
4. 点 **Save map PCD** 保存。**Clear map** 清空重来。
5. 关闭窗口会暂停建图，但建图程序还在后台运行，要彻底结束请用 `stop`。

保存的是“稳定点”：只有在至少 `--min-hits` 帧里出现过、并且持续观测了至少 `--min-span` 秒的体素才会保留，走动的人因此被滤掉。

常用参数，都加在 `./scripts/lidar-capture.sh` 后面：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--topic` | `/ws_points_raw` | 原始点云话题 |
| `--out-dir` | `.logs/lidar_capture` | 输出目录，必须在仓库里 |
| `--min-hits` | `3` | 体素至少被几帧看到才保留 |
| `--min-span` | `1.5` | 体素至少持续观测几秒才保留 |
| `--map-voxel` | `0.06` | 地图体素边长，米 |
| `--match-voxel` / `--source-voxel` | `0.2` / `0.15` | 配准用的目标和当前帧体素，米 |
| `--min-range` / `--max-range` | `0.5` / `30` | 只用这个距离范围内的点，米 |
| `--fitness-threshold` | `0.15` | 超过这个值就认为跟踪不可靠 |
| `--carve` | 关 | 把穿过的空间里的点擦掉，进阶用 |
| `--no-driver` | 关 | 没点云时不自动拉起驱动 |
| `--skip-check` | 关 | 启动前不检查点云 |
| `--no-gui` | 关 | 只跑建图程序，不开窗口 |
| `--start-enabled` | 关 | 启动就开始建图（默认暂停） |
| `--pose-log PATH` | 空 | 把每帧位姿写成 CSV，手眼标定用 |
| `--driver-root DIR` | `/home/mindu/radar/radar_docker` | 雷达驱动工程目录 |

不开窗口采图：

```bash
./scripts/lidar-capture.sh --no-gui --start-enabled
```

采够以后，在容器里调用保存服务，它会返回保存的文件路径：

```bash
rosservice call /lidar_capture/save
```

不开窗口时只会写出 `.pcd`，没有 `.yaml` 说明和 `.png` 截图。

`--out-dir` 和 `--pose-log` 必须在仓库里，因为容器只挂载了仓库。`--out-dir` 在仓库外时脚本会改用 `.logs/lidar_capture`，`--pose-log` 在仓库外时直接报错。

### 2.2 保存下来的文件

默认在 `.logs/lidar_capture/`，每次保存三个文件，文件名里是保存时间：

```text
lidar_map_YYYYmmdd_HHMMSS.pcd    # 地图点云，只有 x y z
lidar_map_YYYYmmdd_HHMMSS.yaml   # 说明：点数、fitness、参数、范围
lidar_map_YYYYmmdd_HHMMSS.png    # 保存时窗口的截图，用来目检
```

换图前先看 `.yaml`：

| 字段 | 看什么 |
| --- | --- |
| `stable_points` | 稳定点数，也就是 PCD 里的点数 |
| `gicp_fitness` | 建图时最后一次配准的误差，越小越好，超过 0.15 说明跟踪不可靠 |
| `frames` | 参与建图的帧数 |
| `bounds_m` | 地图的包围盒，范围明显比场地大说明混进了离群点 |
| `fallback_display_cloud` | 为 `true` 说明保存服务没响应，存下来的是降采样的显示用点云，精度差，建议重新保存 |
| `frame_id` | 一般是 `map` |

`.logs/` 不进 git。要保留的地图，换进定位时会复制到 `src/lidar/localization/config/`，那里才是进 git 的。

### 2.3 把新地图换进定位

下面的 `<新图>` 换成 `.logs/lidar_capture/` 里你要用的文件名。现在 `config/RM2026.pcd` 就是 `lidar_map_20261204_193955.pcd` 的拷贝（160,599 点）。

```bash
# 1. 停处理链路，雷达驱动保留
./start.sh stop

# 2. 备份当前地图
cp src/lidar/localization/config/RM2026.pcd \
   src/lidar/localization/config/backup/RM2026.pcd.$(date +%Y%m%d_%H%M%S)

# 3. 用新图覆盖同名文件
cp .logs/lidar_capture/<新图>.pcd src/lidar/localization/config/RM2026.pcd

# 4. 重启
./start.sh restart --no-build
```

覆盖同名文件的好处是 et3.yaml 里的路径不用改。et3.yaml 里和地图有关的是这几项：

```yaml
localization:
  mode: gicp
  gicp_map_pcd: config/RM2026.pcd      # 配准用的地图
  background_source: live
  background_pcd: config/RM2026.pcd    # 只在 map_pcd 模式使用
  gicp_initial_translation: [0.0, 0.0, 0.0]
  gicp_initial_rpy_deg: [0.0, 0.0, 0.0]
```

要注意几点：

- **选择 `map_pcd` 时建议 `gicp_map_pcd` 和 `background_pcd` 指向同一张图。** 代码不会检查这一点，它们各读各的。只换了其中一个，前景检测拿旧地图当背景，墙和柱子会被当成前景。
- **初值要和新图对得上。** `gicp_initial_*` 是雷达在 map 里的大致位置。新图的原点是你点 Start mapping 时雷达的位置，所以如果当时就放在工作站位，初值填 0 就行；不是的话，填一个大致的位置和朝向。配准成功后，`start.sh` 会自动把精确值写回 et3.yaml（改动超过 0.02 米或 0.5 度才写，旧文件备份在 `.logs/station/`）。
- **检查是否配准成功。** `restart` 末尾显示“启动成功”，说明背景、前景和轨迹都出来了，配准是通的。想单独确认，在容器里跑：

  ```bash
  rostopic echo -n1 /radar/gicp_aligned
  ```

  输出 `data: True` 就是锁定了。话题是 `/radar/gicp_aligned`，不带 `localization`。`/radar/gicp_fitness` 只在锁定之前持续发布，锁定后不再更新，所以这时 echo 它会一直等不到消息。
- **配准不上时：**
  - 在 `gicp_initial_*` 里填更准的位置和朝向。
  - 确认新图和现场一致，没有混进离群点。
  - 把 `gicp_fitness_threshold` 放宽一点（现在 0.45），或调 `gicp_voxel_size`（现在 0.1）。
- 路径也可以写绝对路径，写容器里的路径：`/work/et3_ws/.logs/lidar_capture/<新图>.pcd`。相对路径是相对 `src/lidar/localization/` 的。
- 点数很多时，启动会按 `background_voxel_size`（0.03）和 `gicp_voxel_size`（0.1）降采样，启动会慢一点。

### 2.4 换图以后，哪些东西要跟着改

地图原点变了，所有“在 map 坐标里量出来的东西”都要重新对应：

| 要处理的东西 | 为什么 | 怎么做 |
| --- | --- | --- |
| 相机外参 | 相机在 map 里的位置变了 | 做过手眼标定：`start.sh` 会按当前站位自动重算。只做过参考点标定：要重做，见第 3.1 节 |
| 参考点坐标 | `config/laboratory.yaml` 的 `world_points_meters` 是在旧 map 里量的 | 在新 map 里重新量，再重新标定 |
| `projection_height_m` | map 的 z=0 是点 Start 时雷达的高度，不是地面 | 把 `camera_pipeline.yaml` 里的 `projection_height_m` 改成地面在 map 里的 z 值。按点云密度粗估，当前这张图的地面大约在 z=-0.9，使用前请自己量一下 |
| `field_to_map_*` | 官方赛场坐标到 map 的换算变了 | 按新图重填。`fusion` 和 `referee_link` 两段要填一样的值，现在都是 0 |
| 监控界面的小地图 | 界面启动时才读一次 PCD | 重启监控界面 |

只跑雷达定位和跟踪，不看相机和融合位置的话，这几项可以先不管。

### 2.5 回到旧地图

```bash
./start.sh stop
cp src/lidar/localization/config/backup/RM2026.pcd.<备份时间> \
   src/lidar/localization/config/RM2026.pcd
./start.sh restart --no-build
```

`gicp_initial_*` 也要改回旧图对应的值。旧值在 git 历史里能找到，也可以看 `.logs/station/et3.yaml.*` 里的备份。

---

## 3. 相机标定

有两种标定方法，做一种就够。

- **参考点法**：在现场用卷尺量几个点在 map 里的坐标，再在照片上点出来，解出外参。
- **手眼标定**：相机和雷达固定在一起，对着固定的棋盘板移动，解出相机相对雷达的位置。之后 `start.sh` 每次启动都能按当前雷达站位自动算出相机外参，换地图或挪站位不用重标。

内参（棋盘标定）两种方法都需要，只做一次。

### 3.1 内参和参考点外参

```bash
./scripts/camera_calibration.py status          # 先看缺什么，会给出下一步命令

./scripts/camera_calibration.py capture         # 举着棋盘对相机，检测到完整棋盘自动拍，共 90 张
./scripts/camera_calibration.py intrinsics      # 求内参

./scripts/camera_calibration.py reference       # 拍一张外参参考图：空格或回车保存，Q 取消
# 然后编辑 src/camera/calibration/config/laboratory.yaml 的 extrinsics.world_points_meters，
# 按之后要点击的顺序，填至少 4 个点的 map 坐标 [x, y, z]，单位米
./scripts/camera_calibration.py extrinsics      # 在参考图上依次点这些点，求外参
./scripts/extrinsic_calibration.sh              # 和上一行等价
```

点击时：左键加点，右键或 Backspace 撤销，点完按 Enter 确认，Q 取消。

`./scripts/camera_calibration.py import` 用来把已有的内参和外参重新合并成 `data/laboratory.yaml`。

结果文件在 `src/camera/calibration/data/`：

- `intrinsics.yaml`：内参。
- `extrinsics.yaml`：map 到相机的外参。
- `laboratory.yaml`：内参和外参合并后的结果，相机运行时读它。

参考点法会直接覆盖 `extrinsics.yaml` 和 `laboratory.yaml`，**不会备份**。覆盖之前可以先手动复制一份，或者用 git 恢复。

改完要重启相机检测：

```bash
./scripts/camera-pipeline.sh restart
```

### 3.2 相机和雷达的手眼标定

适合相机和雷达刚性固定在一起的情况。棋盘板固定不动，你拿着相机和雷达整体慢慢移动。

```bash
./scripts/camera-lidar-calibration.sh capture    # 启动建图和相机采集，结束后自动求解
./scripts/camera-lidar-calibration.sh solve      # 手动重新求解
./scripts/camera-lidar-calibration.sh status     # 看当前结果和最近的数据
```

采集前先 `./scripts/lidar-capture.sh stop`，否则会拒绝启动。开始后先保持不动约一秒，让雷达建图初始化。
之后每换一个姿态，等设备停稳且整块棋盘入画，点击预览下方的 **Steady / Capture**（或按空格）。
显示 `Saved (paired)`（带样本编号）再移动；此时相机和雷达已配对。
如果 `LiDAR: JUMP rejected` 或 `LiDAR: no recent pose` 变红，采样按钮会暂时禁用；慢慢退回上一个跟踪正常的姿态，等 `LiDAR: tracking` 再点。按 Q/ESC 结束。
默认移动途中不自动录样；若要恢复自动录样，使用 `capture --auto`。

求完会打印几个质量指标，也会存进 `lidar_extrinsics.yaml`：

- 固定棋盘的一致性阈值为 0.05 米和 2 度，两组独立求解的差值阈值为 0.10 米和 5 度。超限时保留原有文件。
- 至少绕两个方向缓慢转动，尽量让棋盘始终完整入画。若有效样本不足或转动过于单一，求解会退出。
- `--no-solve` 只采集不求解。

求出的结果存在 `src/camera/calibration/data/lidar_extrinsics.yaml`，原始数据存在 `.logs/camera_lidar_calib/`。
`apply` 和启动同步会校验手眼结果。缺少有效质量指标的旧手眼 profile 只用于图像检测，不参与地图坐标投影。

求解只得到相机相对雷达的位置，还要用 `apply` 结合雷达站位算出 map 到相机的外参：

```bash
./scripts/camera-lidar-calibration.sh apply --yes \
  --lidar-map-pose X Y Z ROLL PITCH YAW
```

`--lidar-map-pose` 是雷达在 map 里的位置（米）和姿态（度）。不写就当作雷达在原点。`apply` 会先把旧的 `extrinsics.yaml` 和 `laboratory.yaml` 备份到 `data/backup/`。

**`--camera-rotate-180` 和 `rotate_180` 的关系。** 这个选项只用于相机图像来自 ROS2 话题、并且 `camera_pipeline.yaml` 里设了 `camera.rotate_180: 1` 的情况。现在用的是海康相机直连（`camera.source: aravis`），`rotate_180` 是 0 且不生效，`apply` 不要加这个选项。`start.sh` 自动同步时会按 `camera_pipeline.yaml` 自己判断，不用手动管。

---

## 4. 相机检测和监控界面

### 4.1 相机检测进程

相机检测跑在宿主机上（容器里没有 GPU 和 TensorRT），把结果写到文件，容器里的相机桥再读文件发布成 ROS 话题。

```bash
./scripts/camera-pipeline.sh start      # 启动，等到出现新的 state.json 才算成功
./scripts/camera-pipeline.sh stop
./scripts/camera-pipeline.sh restart
./scripts/camera-pipeline.sh status     # 进程号，以及 state.json 多久没更新
./scripts/camera-pipeline.sh build      # 手动编译。start 发现源码比程序新时会自己编译
./scripts/camera-pipeline.sh test       # 跟踪算法回归测试
```

- 配置文件：`src/camera/pipeline/config/camera_pipeline.yaml`。
- 图像来源：`camera.source` 是 `aravis`（海康相机直连，现在用的）或 `ros2`（订阅 ROS2 图像话题）。
- 输出：`.logs/camera/state.json`（检测结果）、`.logs/camera/frame-*.jpg`（快照）、`.logs/camera/pipeline.log`（日志）。
- 容器里的 `camera_bridge.py` 轮询 `state.json`，发布 `/radar/camera/observations`。

### 4.2 监控界面

```bash
./scripts/camera-dashboard.sh start
./scripts/camera-dashboard.sh status
./scripts/camera-dashboard.sh stop
```

- 需要桌面环境（`DISPLAY`）和 `xauth`，要在桌面终端里运行。日志在 `.logs/live/camera_dashboard.log`。
- `./start.sh`（或 `start-camera-radio.sh`）默认自动打开此界面，并在 `stop` 时关闭；也可以用上述命令单独操作。
- 右侧小地图显示什么，由 et3.yaml 的 `dashboard.minimap.source` 决定：
  - 默认 `live_cloud` 显示 `/radar/cloud_map` 最新帧，监控下方显示点数和帧龄。超时 1 秒自动清屏。红点表示雷达轨迹，绿点表示相机检测，黄圈表示融合目标。点击 Reset view 可重算视野。相机加无线电模式自动改用 `field_image`。
  - `pcd_map` 显示静态场地点云。
  - `camera_frame`：显示最新的相机快照。
  - `field_image`：显示仓库根目录的 `field.jpg`，叠加融合结果。
- `pcd_map` 默认画 `localization.gicp_map_pcd` 指向的地图，想画别的图，填 `dashboard.minimap.pcd_path`。
- 点云下方 `Camera map` 提示绿色点实际显示数量。`no detections` 表示最新快照没有检测轨迹；`behind camera` / `ray parallel to plane` 表示像素无法向前投影到指定地面；`outside view` 给出一个落在地图边界外的 XY 示例。左侧检测框仍保留，便于区分检测问题和地图坐标问题。
- 如果有检测框但坐标不合理，先核对当前地图的相机外参，以及 `camera_pipeline.yaml` 的 `projection_height_m`（不一定是 0）。相机检测启动日志会打印两者的 Z 高度。不要把地图外的坐标强行挪到边缘。
- 改了 `dashboard` 这一段，或者换了地图，都要重启监控界面。

---

## 5. 雷达站位自动同步

雷达每次开机配准成功后，会得出自己在 map 里的位置。`./start.sh` 在链路就绪后自动做两件事：

1. 在容器里运行 `station_pose.py`，读出这个位置，存到 `.logs/live/station_pose.json`。
2. 在宿主机运行 `station_config.py`：
   - 把位置写回 et3.yaml 的 `gicp_initial_translation` 和 `gicp_initial_rpy_deg`，下次启动配准更快；
   - 用 `data/lidar_extrinsics.yaml`（手眼标定结果）和这个位置，重新算相机外参，写进 `data/laboratory.yaml` 和 `data/extrinsics.yaml`。

变化很小（平移不超过 0.02 米，旋转不超过 0.5 度）就跳过，不会每次启动都改文件。et3.yaml 改动前备份在 `.logs/station/et3.yaml.<时间>`，相机外参的备份在 `src/camera/calibration/data/backup/`。

两个情况要知道：

- **只做了参考点标定、没做手眼标定**时，相机这一步会失败，`start.sh` 会输出 `[sync] 警告：站位同步失败`。GICP 初值那一步在它前面，已经完成，所以不影响定位。这种情况下这条警告每次启动都会出现，可以忽略。
- **现在的相机外参还是旧约定。** `data/extrinsics.yaml` 的说明里写着 `camera_rotate_180=1`，但相机已经改成海康直连（`rotate_180` 为 0）。按脚本的逻辑，下次 `./start.sh` 同步时会发现差异很大（约 180 度），自动用手眼结果重算并覆盖，旧文件备份在 `data/backup/`。运行后看一下输出里有没有 `camera profile: updated for current station pose`。

手动同步：

```bash
docker compose -f docker/compose.yaml exec -T et3 bash -lc '
  source /opt/ros/noetic/setup.bash
  source /work/et3_ws/devel/setup.bash
  python3 /work/et3_ws/scripts/station_pose.py
' > .logs/live/station_pose.json

python3 scripts/station_config.py --pose-file .logs/live/station_pose.json
python3 scripts/station_config.py --pose-file .logs/live/station_pose.json --skip-camera   # 只更新 GICP 初值
```

相机或雷达在支架上的安装位置变了，站位同步管不了，要重新做手眼标定或参考点标定。

---

## 6. 检查和测试

### 6.1 部署和资源检查（宿主机）

```bash
./scripts/verify-deploy.sh     # 检查容器挂载和串口配置（不启动容器）
./scripts/verify-models.sh     # 检查相机模型文件齐全，SHA256 对得上
```

### 6.2 实机数据流检查（容器里跑）

```bash
python3 /work/et3_ws/scripts/live_check.py raw --timeout 10
python3 /work/et3_ws/scripts/live_check.py pipeline --timeout 15
python3 /work/et3_ws/scripts/live_check.py camera --timeout 10
```

- `raw`：检查 `/scan_frame` 发布的 `/ws_points_raw`，至少收到 5 帧，坐标系为 `ws_scan`，时间戳新鲜且递增，每帧含有效点。
- `pipeline`：检查 `/radar/cloud_map`、背景就绪、高低频前景和轨迹输出。
- `camera`：有没有 `/radar/camera/image_raw` 图像。这个话题来自容器里的海康相机节点，`./start.sh` 不会启动它（它用的是宿主机上的相机检测进程）。`./scripts/container.sh camera` 会启动这个相机容器并直接跑这项检查。

`./start.sh status` 会把这几项一起跑一遍。

### 6.3 回归测试

```bash
./scripts/container.sh test            # 合成点云、融合、串口的全链路测试
./scripts/container.sh test-serial     # 虚拟串口测试
```

`test` 用独立的 ROS Master（端口 11339），不连实机，也不改正式配置。

真实串口联调：

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...
export ET3_REFEREE_TTY=/dev/serial/by-id/...
./scripts/container.sh test-serial-live --timeout 60
```

设备正被别的程序占用时会拒绝运行，先把占用它的节点停掉。

`tests/` 下其他文件：

| 文件 | 作用 |
| --- | --- |
| `camera_calibration.py` | 生成合成棋盘图，离线验证内外参求解和 YAML 导入 |
| `camera_lidar_calibration.py` | 离线验证手眼求解和外参换算，不需要相机和 ROS |
| `hikrobot_live.py` | 海康相机实机图像验收 |
| `et3_replay.py` | 在独立 Master 回放 ET3 的 ROS 1 录包，验证定位、实时背景、前景、Qt 绘制和断流恢复。容器内运行 `python3 tests/et3_replay.py /路径/input.bag --mode gicp --preview /tmp/replay.png --pcd /tmp/replay.pcd`。录包与地图不对应时改用 `--mode fixed`。 |
| `visual_demo.py` | 向测试 Master 的 `/qa/raw` 发合成点云，在 RViz 里看双频链路；`--duration` 设时长，默认 30 秒 |
| `serial_io.py`、`serial_live.py` | 串口回归和实机联调 |

---

## 7. 日志和产物在哪

| 路径 | 内容 |
| --- | --- |
| `.logs/live/launch.log` | roslaunch 启动日志 |
| `.logs/live/build.log` | 容器编译日志 |
| `.logs/live/camera_radio.log`、`camera_radio_build.log` | 相机加无线电模式的启动和编译日志 |
| `.logs/live/camera_dashboard.log` | 监控界面日志 |
| `.logs/live/lidar_capture.log`、`lidar_capture_mapper.log` | 采图窗口和建图程序的日志 |
| `.logs/live/station_pose.json` | 最近一次读到的雷达站位 |
| `.logs/ros/log/` | ROS 节点日志，每次启动一个目录，有的目录里有 `rosout.log` |
| `.logs/camera/state.json` | 相机检测结果快照 |
| `.logs/camera/frame-*.jpg` | 相机快照 |
| `.logs/camera/pipeline.log` | 宿主机相机进程日志 |
| `.logs/lidar_capture/` | 采图输出的 `.pcd`、`.yaml`、`.png` |
| `.logs/camera_lidar_calib/` | 手眼标定的棋盘位姿和雷达位姿 CSV |
| `.logs/station/` | 站位同步前的 et3.yaml 备份 |
| `src/camera/calibration/data/backup/` | 手眼标定和站位同步前的相机外参备份 |
| `src/lidar/localization/config/backup/` | 旧地图和旧配置 |

`.logs/` 不进 git，可以清理旧的采图文件。`config/backup/`、`data/backup/` 和 `.logs/station/` 回滚时要用，别删。

---

## 8. 出问题时先查什么

### 8.1 换新地图后的检查清单

- [ ] 备份旧的 `RM2026.pcd`。
- [ ] 新图复制到 `src/lidar/localization/config/RM2026.pcd`（或者同时改 `gicp_map_pcd` 和 `background_pcd` 指向新文件）。
- [ ] 把 `gicp_initial_translation` 和 `gicp_initial_rpy_deg` 改成新图下雷达的大致位置，原点就是工作站位时填 0。
- [ ] `./start.sh restart --no-build`。
- [ ] 确认 `/radar/gicp_aligned` 是 `True`。
- [ ] 按第 2.4 节处理相机外参、`projection_height_m`、`field_to_map_*`。

### 8.2 墙壁和柱子被当成机器人

默认 `live` 模式下先确认背景采集时雷达未移动，清场后重启。使用 `map_pcd` 时检查 `background_pcd` 和 `gicp_map_pcd` 的坐标是否一致。

### 8.3 相机算出的位置明显不对

- `camera_pipeline.yaml` 的 `calibration.profile` 要指向 `src/camera/calibration/data/laboratory.yaml`（现在就是）。
- 看 `./start.sh` 输出里的 `[sync]` 行，同步失败会提示“沿用现有配置”，原因见第 5 节。
- 换了地图而相机外参没更新，位置会整体偏。参考点法要重新标定；手眼标定则靠 `start.sh` 同步。
- 竖直方向偏，检查 `projection_height_m`。
- 海康直连不要加 `--camera-rotate-180`，只有 ROS2 图像输入且 `rotate_180: 1` 时才加，见第 3.2 节。

### 8.4 相机检测没起来

- `./scripts/camera-pipeline.sh status` 看进程在不在，`state.json` 有没有在更新。
- `tail -40 .logs/camera/pipeline.log`。
- 提示缺模型就先跑 `./scripts/verify-models.sh`。
- 进程正常但融合没数据：在容器里看 `rostopic echo -n1 /radar/camera/observations`。没有就查相机桥的日志，在 `.logs/ros/log/` 最新目录里，文件名带 `camera_bridge`。

### 8.5 配准不上（`gicp_aligned` 一直不是 True）

在宿主机看 GICP 的日志。定位节点是 `output="screen"`，输出一般在 `.logs/live/launch.log`；更早的运行在 `.logs/ros/log/` 各目录的 `rosout.log` 里：

```bash
grep -h GICP .logs/live/launch.log | tail
grep -rh GICP .logs/ros/log/*/rosout.log | tail
```

两条都没有输出，说明定位节点没有跑起来，先看 `.logs/live/launch.log` 开头有没有报错（比如 PCD 路径写错、读不了）。

- `accumulating`：还在攒帧，正常。
- `fitness 0.xxx`、`not converged or fitness above`：配准误差太大。按第 2.3 节的“配准不上时”处理：先给更准的初值，再检查新图，最后才放宽阈值。
- `too few source points`：雷达点云太稀，检查驱动和点云。
- 地图里离群点多：重新采图，调大 `--min-hits` 和 `--min-span`。

#### 手动辅助 GICP 初始配准

```bash
./scripts/gicp-assist.sh          # 打开辅助配准 Qt 窗口
./scripts/gicp-assist.sh status   # 查询窗口状态
./scripts/gicp-assist.sh stop     # 关闭辅助工具，不停止驱动
```

保持雷达静止，确保驱动正在发布原始点云。工具独立运行，不需要在线 GICP 先成功，也不发布 TF。

1. 等待 `Live buffer` 攒满后自动冻结一组点云，也可点 `Freeze latest scan` 重新抓取。
2. 灰色是当前配置的 PCD，橙色是雷达点云。左侧用左键拖动点云平移，可切换 XY / XZ / YZ；右侧用左键横向拖动点云旋转，可切换 Yaw / Pitch / Roll（按住 Shift 微调）。两个视图都支持右键拖动画面、滚轮缩放。
3. 用顶部 X/Y/Z 与 Roll/Pitch/Yaw 输入框调整六自由度初值（米/度）。`Reset to YAML` 恢复配置，`Zero pose` 全部归零。
4. 点击 `Evaluate current pose` 检查 Fitness 和重叠率；调整到基本重叠后点击 `Run GICP refinement`。如果精配准结果出现错误重叠，用 `Undo refinement` 撤销。指标不能保证全局正确，仍需人工确认墙角等结构是否匹配。
5. 点击 `Save pose as YAML initial guess...` 并确认，才会写入 `gicp_initial_translation` 和 `gicp_initial_rpy_deg`，旧 YAML 备份在 `.logs/station/`。不会修改地图、阈值、相机外参或当前 TF。然后按正常流程重启以使用新初值。


### 8.6 串口和裁判

- 设备路径用 `/dev/serial/by-id/...`，比 `/dev/ttyUSB*` 稳，插拔后不会换号。
- 无线电和裁判必须是两个设备。
- 在容器里看 `rostopic echo -n1 /radar/radio/status` 和 `/radar/referee_link/status`。
- 联调用 `./scripts/container.sh test-serial-live --timeout 60`，失败时看它输出的收发帧数统计。

---

## 9. 改了配置，要重启什么

| 改了什么 | 怎么生效 |
| --- | --- |
| et3.yaml 的雷达、定位、前景、聚类、跟踪、融合、串口各段 | `./start.sh restart --no-build` |
| et3.yaml 的 `dashboard` 段 | `./scripts/camera-dashboard.sh stop`，再 `start` |
| et3.yaml 的 `fusion.input_mode` | 重新 `./start.sh`，它会选对应的链路 |
| `camera_pipeline.yaml` | `./scripts/camera-pipeline.sh restart` |
| 相机标定结果（`data/laboratory.yaml`） | `./scripts/camera-pipeline.sh restart` |
| C++ 节点代码 | `./start.sh restart`（默认会先编译） |
| 相机桥、串口等 Python 节点 | `./start.sh restart --no-build` |
