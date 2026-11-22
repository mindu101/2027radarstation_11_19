<!-- 来源：根据本工程 README.md、start.sh、scripts/camera-pipeline.sh 与 scripts/camera_calibration.py 的实际入口整理。 -->
# 运行说明（RUN）

## 1. 前置条件

- 宿主机：Docker、桌面环境（要开 RViz 时）、NVIDIA GPU + CUDA + TensorRT、OpenCV、Aravis 0.8、海康相机。
- 宿主机 Python：`cv2`、`numpy`、`yaml`、`gi`（Aravis 标定采集用）。
- 容器镜像：`radar-et3:noetic`（雷达驱动与 ROS Noetic）。

## 2. 首次使用：导入标定

已有标定文件时，只需改 `src/camera/calibration/config/laboratory.yaml` 里的
`intrinsics.file` 和 `extrinsics.file`，然后一键导入：

```bash
cd /home/mindu/ET3_CA016
./scripts/camera_calibration.py import
```

生成 `src/camera/calibration/data/laboratory.yaml`。相机流程和融合都直接读这份文件。
没有现成标定时，依次执行：

```bash
./scripts/camera_calibration.py capture      # 检测到完整棋盘自动拍 90 张（间隔 1s）；Q 退出
./scripts/camera_calibration.py intrinsics   # 用 90 张图生成内参 YAML
./scripts/camera_calibration.py reference    # 保存一张外参参考图
./scripts/camera_calibration.py extrinsics   # 在参考图上点参考点，求解外参
./scripts/camera_calibration.py import       # 合并为一键导入文件
```

### 外参标定入口

随时可以先查看当前缺什么、下一步该跑哪个命令：

```bash
./scripts/camera_calibration.py status
```

完整外参流程（注意顺序）：

1. 保存外参参考图。调整相机视野，让实验室参考点清晰可见：

```bash
./scripts/camera_calibration.py reference
```

2. 编辑 `src/camera/calibration/config/laboratory.yaml`，按**点击顺序**填写参考点在
   lidar `map` 坐标系下的坐标，单位米（至少 4 个，建议包含不同高度）：

```yaml
extrinsics:
  world_points_meters:
    - [0.0, 0.0, 0.0]
    - [2.0, 0.0, 0.0]
    - [2.0, 1.5, 0.0]
    - [0.0, 1.5, 0.0]
```

3. 运行外参标定。可以用独立入口，也可以直接用子命令：

```bash
./scripts/extrinsic_calibration.sh
# 等价于 ./scripts/camera_calibration.py extrinsics
```

点选窗口可自由缩放；左键依次点击参考点，右键/退格撤销，回车确认，Q 取消。
顶部显示下一个点的 map 坐标，刚点击的点显示像素和 map 坐标，`ROI (4x)` 窗口跟随鼠标放大。成功后会自动更新相机流程读取的合并文件
`src/camera/calibration/data/laboratory.yaml`，不需要再单独跑 `import`。

## 2.1 雷达位姿（可选）

默认 `radar.yaml` 的 `localization.mode: fixed` 且外参全零，表示 `map = 雷达坐标系`，实验室联调可以直接用。要像 T-DT 一样自动配准到场地点云：

```yaml
localization:
  mode: gicp
  gicp_map_pcd: config/RM2026.pcd
  gicp_initial_translation: [0.0, 0.0, 0.0]
  gicp_initial_rpy_deg: [0.0, 0.0, 0.0]
```

启动后看：

```bash
rostopic echo /radar/localization/gicp_fitness
rostopic echo /radar/localization/gicp_aligned
```

`gicp_aligned: true` 后才会发布 `map <- ws_scan` TF 并采集背景。实验室如果没有场地点云，保持 `fixed` 全零即可。

## 3. 正常运行

```bash
cd /home/mindu/ET3_CA016
./scripts/container.sh build     # 容器内编译 ROS 节点（首次或改 C++ 后）
./start.sh                       # 启动雷达链路、相机检测、融合、串口和 RViz
```

`start.sh` 会依次：恢复雷达网卡 → 启动/复用雷达驱动 → 编译 → 采集背景 →
启动 ROS 链路 → 启动宿主相机检测。脚本检查通过后会退出，链路在后台继续运行；停止整条链路用：

```bash
./start.sh stop
```

常用参数：

```bash
./start.sh --headless          # 不开 RViz
./start.sh --no-camera         # 只跑激光雷达，不启动相机检测
./start.sh restart --no-build  # 不重新编译，重启并重采背景
./start.sh status              # 查看驱动、容器、相机 state.json 和链路状态
```

## 4. 分开调试

```bash
# 只跑宿主相机检测（写 .logs/camera/state.json）
./scripts/camera-pipeline.sh build
./scripts/camera-pipeline.sh start
./scripts/camera-pipeline.sh status
./scripts/camera-pipeline.sh stop

# 只起容器 ROS 链路
./scripts/container.sh build
./scripts/container.sh launch rviz:=true
./scripts/container.sh shell

# 集成测试（独立 Master，不碰实机）
./scripts/container.sh test
```

两个串口分别接无线电和裁判上报时：

```bash
export ET3_RADIO_TTY=/dev/serial/by-id/...      # 只读无线电
export ET3_REFEREE_TTY=/dev/serial/by-id/...    # 裁判上报
./start.sh
```

## 5. 关键输出

| 输出 | 说明 |
| --- | --- |
| `.logs/live/launch.log` | ROS 链路日志 |
| `.logs/live/build.log` | 容器编译日志 |
| `.logs/camera/pipeline.log` | 宿主相机流程日志 |
| `.logs/camera/state.json` | 相机检测快照，容器桥读取 |
| `/radar/tracks` | 激光雷达实测轨迹 |
| `/radar/camera/observations` | 相机观测（map 米） |
| `/radar/radio/position` | 无线电 6 槽位置（厘米） |
| `/radar/fusion/targets` | 融合结果（无线电 / 相机+雷达 / 仅相机 / 仅雷达） |

## 6. 常见问题

- **`state.json` 的 `position` 为 `null`**：没有导入外参，先执行第 2 节。
- **相机启动失败**：确认相机未被其他程序占用；`serial_number`/Bayer 格式在
  `src/camera/pipeline/config/camera_pipeline.yaml` 中调整。
- **融合没有输出**：先看 `/radar/radio/match_info` 是否给出己方颜色；没有颜色时无线电位置不参与融合。
  没有相机目标槽关联的激光雷达轨迹不会进入 12 槽融合结果，这是预期行为。
- **裁判不上报**：确认 `ET3_RADIO_TTY` 与 `ET3_REFEREE_TTY` 不是同一设备，且
  `referee_map.yaml` 的 `field_to_map_*` 与 `fusion.yaml` 一致。
