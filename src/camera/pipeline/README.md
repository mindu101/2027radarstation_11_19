<!-- 来源：radar_station/README.md 的相机流程说明与本工程的宿主/容器拆分方案。 -->
# 宿主相机检测流程（et3_camera_pipeline）

本目录把 `radar_station` 的海康相机检测主流程搬进仓库，只保留 **Aravis/GenICam 海康相机**
分支，去掉了视频文件、通用 `cv::VideoCapture`、串口、裁判上报和录像。流程在宿主机运行，
因为本工程的 `radar-et3:noetic` 容器没有 OpenCV/CUDA/TensorRT；检测结果通过
`.logs/camera/state.json` 交给容器内的 `et3_camera_bridge`。

## 文件来源

| 本仓库文件 | 参考文件 | 修改 |
| --- | --- | --- |
| `include/camera.hpp` | `radar_station/camera/camera.h` | 改扩展名，内容保留 |
| `include/aravis/aravis.h`、`src/aravis.cpp` | `radar_station/camera/aravis/*` | 只改 include 路径 |
| `include/common.hpp` | `radar_station/src/common.h` | 只改 include 路径 |
| `include/inferer.hpp`、`src/inferer.cpp` | `radar_station/src/inferer.h/.cpp` | 只改 include 路径 |
| `include/dashboard.hpp`、`src/dashboard.cpp` | `radar_station/src/dashboard.h/.cpp` | JSON 字段改为 `class_id`、map 坐标、标定有效性 |
| `src/main.cpp` | `radar_station/src/main.cpp` | 去掉录像/视频文件/串口/裁判分支，配置改为 `config/camera_pipeline.yaml` |
| `third_party/bytetrack/` | `radar_station/bytetrack/` | 原样移植，仅加来源注释 |
| `third_party/trt/` | `radar_station/trt/` | 原样移植，仅加来源注释 |
| `models/` | `radar_station/models/` | 本地拷贝，`.onnx`/`.engine` 不纳入 git |

## 构建与运行

```bash
# 构建（宿主，自动搜索 OpenCV / Aravis / CUDA / TensorRT）
./scripts/camera-pipeline.sh build

# 启动/停止/状态
./scripts/camera-pipeline.sh start
./scripts/camera-pipeline.sh status
./scripts/camera-pipeline.sh stop
```

`start.sh` 会在雷达链路就绪后自动调用 `camera-pipeline.sh start`；`--no-camera` 可跳过。
TensorRT 头文件/库位置特殊时，可用环境变量覆盖：

```bash
export ET3_TENSORRT_INCLUDE=/path/to/include
export ET3_TENSORRT_LIBRARY_NVINFER=/path/to/libnvinfer.so
export ET3_TENSORRT_LIBRARY_NVINFER_PLUGIN=/path/to/libnvinfer_plugin.so
export ET3_TENSORRT_LIBRARY_NVONNXPARSER=/path/to/libnvonnxparser.so
```

## 车辆与装甲板模型切换

默认 `models.car_profile: "ega"` 使用 EGA 的 `weights/car/best.onnx` 做全图车辆检测。
不换 ByteTrack、坐标反投影或 ROS 桥。原图保留用于后续裁剪和坐标计算，
仅将全图检测输入等比例缩放并补边到 1280×1280。设为 `"tdt"` 可选 T-DT 的 `RM2025.onnx`，
设为 `"legacy"` 可切回旧车辆模型。缺少 EGA 引擎会报错，不会自动换成其他模型；
缺少 T-DT 引擎时仍沿用旧模型。

在目标机器上用安装了 `onnx` 和 TensorRT Python 模块的解释器生成引擎（本机可用 `cud128` 环境）：

```bash
python scripts/prepare-tdt-car-model.py /path/to/EGA_Radar_Algorithm/Main_ws/weights/car/best.onnx --profile ega
python scripts/prepare-tdt-car-model.py /path/to/T-DT_Radar/model/ONNX/RM2025.onnx
```

脚本将单类车辆模型的原始输出转换成现有 TensorRT 检测接口。生成的 ONNX 和引擎保存在
`src/camera/pipeline/models/`，不进 Git；更换 GPU 或 TensorRT 版本时，应在目标机器上重建。

`models.armor_profile: "ega"` 独立启用 EGA 装甲板识别：从原尺寸的车辆 ROI 检测装甲板及
颜色（192×192），再裁剪装甲板用 MobileNetV2 分类（64×64）。蓝、红方的 1–4 和哨兵
（S → 7）转换到现有 ET3 类别 ID；灰板和前哨站不作为红蓝身份输出。没有合格分类时仍可输出车框。
设为 `"legacy"` 可单独切回旧装甲板模型。默认配置所需的两个装甲板引擎须提前在本机生成：

```bash
python scripts/prepare-ega-armor-model.py /path/to/EGA_Radar_Algorithm/Main_ws/weights
```

此脚本另需 PyTorch 和 torchvision；运行时仍只使用现有 C++/TensorRT，不需要 Python 模型进程。

## ROS2 图像输入

`camera.source` 选择图像源：

```yaml
camera:
   source: "ros2"               # aravis | ros2
   ros2_topic: "/camera_lidarstation"
   ros2_message_type: "Image"   # Image 或 CompressedImage
   ros2_qos: "best_effort"      # best_effort 或 reliable
   ros2_wait_timeout_ms: 1000
```

- `source: "aravis"` 直接使用海康取图方向，不旋转画面。反投影直接用去畸变画面的检测点与同方向的外参。`rotate_180` 仅对 ROS2 输入生效。
- `source: "ros2"` 时不再打开海康相机，改为订阅 ROS2 图像话题；图像在宿主机转成 BGR 后进入同一套 YOLO/ByteTrack/PnP 流程。
- 支持 `sensor_msgs/msg/Image`（`rgb8`/`bgr8`/`rgba8`/`bgra8`/`mono8`）和 `sensor_msgs/msg/CompressedImage`（JPEG/PNG）。
- 宿主机需要 ROS 2 环境（当前机器为 Jazzy）。`scripts/camera-pipeline.sh` 会在编译和启动前 source `/opt/ros/$ROS_DISTRO/setup.bash`；若编译时找不到 `rclcpp`/`sensor_msgs`，只保留 Aravis 模式。
- 话题端的图像分辨率应与标定文件一致（当前 1440×1080）；时间戳使用宿主系统时间写 `state.json`，与容器桥的超时判断保持一致。

## 标定与坐标约定

`calibration.profile` 指向 `scripts/camera_calibration.py import` 生成的合并文件。约定：

```text
p_camera = R * p_map + t
```

`world_rvec`/`world_tvec` 即 `R, t`（OpenCV solvePnP 的 map→camera 方向），平移单位为米。
默认将检测框底边中点反投影到 `output.projection_height_m` 指定的地面，再估算车体占地中心，输出 `position: [x, y]`。

```bash
./scripts/camera_calibration.py capture      # 海康采图
./scripts/camera_calibration.py intrinsics   # 棋盘内参
./scripts/camera_calibration.py extrinsics   # 参考点外参（多候选 PnP）
./scripts/camera_calibration.py import       # 合并为一键导入文件
```

## state.json

车辆全图检测可通过 `models.car_image_scale` 调整原图内容在检测输入中的大小，取值范围为 `(0, 1]`。
例如 `0.5` 会把原图缩到一半并居中放在同尺寸画布中，以 114 灰度补边，让近距离车辆在模型输入中显得更小；
`1.0` 则保持原图。检测框会从补边画布坐标还原到原图坐标，再交给跟踪、原图装甲板裁剪和标定位置解算，
因此这些下游步骤仍使用原始图像尺度。此设置只影响车辆检测，不改变模型引擎输入尺寸。

`output.directory`（默认 `.logs/camera`）下原子写入：

```json
{
  "sequence": 12,
  "timestamp_ms": 1795265275029,
  "observation_timestamp_ms": 1795265274960,
  "source": "camera",
  "width": 1440, "height": 1080,
  "car_image_scale": 0.5,
  "calibrated": true,
  "latency_ms": 30,
  "targets": [
    {"track_id": 4, "class_id": 7, "confidence": 0.91, "class_confidence": 0.83,
     "bbox": [100, 200, 80, 160], "pixel": [140, 360], "position": [3.42, 1.08]}
  ]
}
```

`timestamp_ms` 是写快照的时间；`observation_timestamp_ms` 才是目标实际被观测到的
帧时间。桥节点只用后者判断过期，空场时该时间不再前进。`position` 为 `null`
表示没有外参或反投影失败。`output.projection_point` 有三种取值。旧配置缺省时仍用 `bottom_center`，直接输出底边中点的地面交点。
`center` 使用框中心，需配合车体中心高度。`footprint_center` 保留原始底边中点
`pixel`，仅调整地图位置。用框宽乘光轴深度再除以 fx 估算车宽，沿相机到交点的
水平单位方向向远处移动 `min(0.40 m, 车宽 × footprint_width_ratio)`。截边框、估计宽度
超出 0.2～0.8 m、水平距离不超过车宽或相机不高于地面时跳过补偿。
比例范围 [0, 1]，0.65 是 Bevy 仿真初值，包含检测框边缘偏差。换模型、视角或实车时
需用已知车心复核，地面高度仍应按现场标定填写。`class_id` 由容器桥按
`et3.yaml` 的 `camera_bridge.class_ids` / `robot_numbers` 映射到机器人编号。
