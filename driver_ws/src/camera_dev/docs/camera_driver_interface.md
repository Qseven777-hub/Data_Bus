# camera_dev 使用说明

本包负责相机采集、去畸变、缩放和 ROS 2 发布。感知算法通过图像话题订阅；
需要进程内取图时，使用 `CameraManager`。

## 启动与配置

```bash
ros2 launch camera_dev camera_node.launch.py
```

默认配置：`config/camera_dev_params_3cam.yaml`。文件名沿用历史名称，实际启用数量由
`cameras[]` 决定；当前配置启用 `front`（`/dev/video0`）和 `right`（`/dev/video3`）。
直接运行节点时可以用已有的 `config_file` ROS 参数指定其他配置：

```bash
ros2 run camera_dev camera_dev_node --ros-args -p config_file:=/absolute/path/cameras.yaml
```

配置示例：

```yaml
algorithm_hz: 5
# debug_mode 仅控制逐循环耗时日志，状态/帧率日志始终输出。
debug_mode: false
camera_defaults:
  image_width: 1920
  image_height: 1080
  target_width: 1920
  target_height: 1080
  publish_width: 960
  publish_height: 540
  fps: 25
  pull_timeout_ms: 500
  drop_before_convert: true
  input_format: UYVY
  backend: v4l2_cuda
  use_gpu: true
cameras:
  - name: front
    id: 0
    camera_params:
      fx: 1073.868704
      fy: 1071.887580
      cx: 960.998727
      cy: 559.448152
      ra_distortion1: -0.322757
      ra_distortion2: 0.072601
      tan_distortion1: -0.003206
      tan_distortion2: -0.000205
```

- `id` 对应 `/dev/video{id}`；兼容旧字段 `device_id`。
- `algorithm_hz` 是本相机的目标发布频率，兼容旧拼写 `algorothm_hz`。
- 每路参数覆盖 `camera_defaults`；发布频率、调试开关还可在根节点设置。
- 每路必须提供自己的 `camera_params`，`ra_distortion3` 可选，默认 0。
- ID、名称和发布话题不可重复，尺寸、频率和超时必须为正，内参必须为有限值且焦距为正。
- 默认 `frame_id`：`{name}_camera_frame`。
- 默认图像话题：`/camera/color/{name}_image_raw`。
- 默认内参话题：`/camera/color/{name}_camera_info`。
- 话题可通过每路的 `pub_topic_name.rgb_image`、`pub_topic_name.camera_info` 覆盖。

`image_width/height` 是标定和采集尺寸，`target_width/height` 是转换及去畸变尺寸，
`publish_width/height` 是 ROS 输出尺寸。`CameraInfo` 的内参随输出尺寸缩放。
**修改发布尺寸时，必须同步检查 `obstacle_detect/config/perception.yaml` 中各相机的 `cam_K`。**

## 后端与线程

- `v4l2_cuda`：V4L2 DMABUF → VIC RGBA → CUDA 去畸变/颜色转换 → 一次 CPU 下载。
  需要 Jetson Multimedia API、CUDA EGL 和 CUDA 版 OpenCV；输入格式支持 UYVY、YUYV、
  YVYU、VYUY，要求 `use_gpu=true`。现场已知 VIC 缩放存在绿屏问题，因此要求
  `target` 等于采集尺寸，通过 `publish` 尺寸缩放输出。
- `gstreamer`：V4L2 → 可选 videorate → nvvidconv → BGR → OpenCV CPU/CUDA 去畸变。
  按 `GstVideoFrame` 的实际行步长读取图像；运行时也需要 `nvvidconv` 插件。
- `drop_before_convert=true`：在颜色转换前将处理频率降到 `min(fps, algorithm_hz)`。
  为 false 时处理每个有效采集帧，发布线程仍遵守本路的 `algorithm_hz`。
  V4L2 使用设备实际接受的帧间隔计算跳帧比例，支持分数帧率；
  设置失败时尝试查询，仍无法确认时按单调时间限频。启动日志分别显示请求帧率和协商帧率。
- V4L2 会过滤 `V4L2_BUF_FLAG_ERROR`、空帧、数据不足或数据超出协商容量的帧。
  被过滤的缓冲仍归还采集队列，不进入最新帧缓存，不计入成功采集帧数。
- V4L2 启动时核对 `bytesperline/sizeimage` 与 NvBufSurface 的 `pitch/dataSize`。
  不兼容的布局会明确报错并释放已分配资源，不尝试把不同的行布局混用。
- 每路拥有独立驱动、最新帧缓存、去畸变缓存、发布线程和重连任务。
  V4L2 CUDA 后端保留进程级 VIC/CUDA 锁，底层转换仍可能互相等待。
- 每路缓存只保留最新帧，发布较慢时跳过中间帧，适合实时感知；该接口不保证逐帧无损。
  图像发布使用 reliable、KeepLast(1)，每个相机话题各自拥有发布器。

GStreamer 在管理层完成去畸变，同一帧只处理一次。V4L2 CUDA 在后端完成去畸变，
管理层只准备 CameraInfo 标定数据，不再分配第二套 CPU/GPU 去畸变映射。

## 运行状态与帧率

每路相机每约 5 秒输出一次：

```text
[front] state=running, frame_fps=5.00, publish_fps=4.80, target_hz=5, cache_skipped=1
```

- `state`：`waiting_for_frame`（等待首帧）、`running`（正常发布）、
  `disconnected`（读图或处理异常）、`reconnecting`（设备重连中）。
- `frame_fps`：该统计窗口内成功写入驱动最新帧缓存的帧数 / 实际秒数，
  **是转换后的实际入帧率，不是传感器原始采集帧率**；转换前主动丢帧不会计入。
- `publish_fps`：图像 `publish()` 成功返回次数 / 实际秒数；不表示订阅端实际收到的帧率。
- `cache_skipped`：同一窗口内相邻成功发布帧的序号差中跳过的缓存帧数，
  不包括转换前主动丢帧，不等同于硬件或网络丢帧。

断线后最多运行一个本路重连任务。设备重开后保留 3 秒首帧等待期，
连续读图/处理异常或 5 秒无新帧会再次请求重连；异常不会绕过健康检查。
退出时先回收发布和重连任务，再关闭设备。V4L2 取帧使用可取消的分段 poll，
连续 `EINTR/EAGAIN` 不会延长当前原始帧的等待期限；正常降频跳过有效帧时，
下一张原始帧重新计时。取消作用于取帧等待，已进入的 VIC/CUDA 调用仍须等待硬件返回。

## 进程内接口

```cpp
#include "camera_dev/camera_manager.h"

camera_dev::CameraManager cameras(config_file);
std::vector<std::string> errors;
cameras.start(&errors);  // 各路独立启动，errors 按配置顺序返回结果。

camera_dev::CameraFrame frame;
if (cameras.getRectifiedFrame(0, frame)) {
  // frame.image 为去畸变后的 CPU BGR 图，尺寸为 target，而非 ROS publish 尺寸。
}
```

`getLatestFrame()` 与 `getRectifiedFrame()` 均返回去畸变图；可按设备 ID 或名称取图。
返回图像与最新帧/去畸变缓存共享引用，调用方应只读；修改像素前先 `clone()`。
返回缓存不保证仍在更新，调用方可结合 `isAlive()`、序号和时间戳判断。

其他接口：`stop()`、`restart(id)`、`cameraCount()`、`cameraIds()`、`configs()`、
`config(id/name)`、`rectifier(id)`、`lastError(id)`、`capturedFrameCount(id)`。
同一相机的 `start/stop/restart` 需要调用方串行管理；节点已经按此约束组织线程。
时间戳是主机软件时间戳，非相机硬件时间戳。

## 验证

在已安装 ROS 2、GStreamer 开发包和项目指定 OpenCV 的目标机上运行：

```bash
colcon build --packages-select camera_dev --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select camera_dev --event-handlers console_direct+
colcon test-result --verbose
```

包内 `camera_config_validation` 回归覆盖默认值、逐相机覆盖、25 类错误配置及只准备标定数据的模式；
`camera_capture_utils` 回归覆盖协商帧率、分数帧率、未知帧率降频、行布局和有效数据长度，
均不需要打开相机。目标机还需检查双相机话题内容、日志中的实际帧率、拔插恢复和 Ctrl+C 退出。
本地替代依赖测试用于检查调度、内存所有权、错误处理和跳帧逻辑，不能验证真实的
Jetson SDK ABI、CUDA/EGL 同步行为或 DDS 订阅端接收性能。
## 硬件同步时间戳（MiiVii `sync_out_a`）

默认情况下（`timestamp_mode: auto`），`camera_dev` 会自动启用米文域控的硬件触发沿时间戳，将 ROS 2 发布的图像与 `camera_info` `header.stamp` 对齐到真实曝光触发时刻（与 GPS+PPS / 雷达 PTP 同源，实测误差 `< 3 μs`），彻底消除原先 VIC/CUDA 去畸变及多相机串行抢锁带来的 20–50 ms 滞后与错位。

### 可选配置参数（写在 `camera_defaults` 或单相机下）

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `timestamp_mode` | `auto` | `auto` / `miivii_sync_out`（硬件触发沿，失败自动回退 `v4l2_dqbuf`）；`v4l2_dqbuf`（仅用 VI 硬件收帧 EOF 时间）；`system_after_process`（旧版去畸变后系统时间） |
| `sync_device` | `/dev/miivii-sync-out-a` | 米文硬件触发脉冲只读设备节点（开机由 `miivii-gmsl-trigger.service` 按 `30 Hz / 0xff` 启动） |
| `sync_min_delay_ms` | `15.0` | 触发脉冲到 Jetson 收帧(EOF)的最小耗时阈值，用于跳过下一帧提前到来的触发脉冲（森云 AR0233 @ 30Hz 实测延时约 `35.15 ms`） |
| `sync_max_delay_ms` | `120.0` | 允许匹配硬件脉冲的最大耗时上限，超时自动回退 |
| `sync_offset_ms` | `0.0` | 额外时间戳微调偏置（ms），`0.0` 表示严格对齐硬件触发上升沿 |

### 如何确认是否生效
启动 `camera_dev_node` 后，在终端日志中看到下面两行即表示硬件同步时间戳已锁定生效：

```text
[camera_dev] started read-only hardware sync timestamp monitor on /dev/miivii-sync-out-a
[v4l2_cuda] /dev/video1: hardware sync timestamp LOCKED (/dev/miivii-sync-out-a, eof_delay=35.14ms, offset=0.00ms)
```

若日志打印 `using V4L2 EOF/DQBUF timestamp`，说明未检测到硬件触发脉冲（例如未启用 `miivii-gmsl-trigger.service` 或在非米文主机上运行），节点会自动安全回退，不会影响正常出图。
