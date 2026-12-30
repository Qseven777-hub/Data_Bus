# 公交车独立数据闭环采集包 (`agv_data_loop`)

> **定位**：面向当前公交车的独立多模态数据采集套件，支持 **SocketCAN 惯导/线控解析、4 路 GMSL 相机 V4L2 直采、5 路速腾 RoboSense 激光雷达 ROS2 点云订阅、10Hz 时间对齐、Zarr v2 + MP4 落盘、SQLite 本地索引及断点续传**。同时提供 ROS1 全量 rosbag 采集（含话题字典）与离线 CAN 重解码脚本。

---

## 1. 目录结构

```text
agv_data_loop/
├── start.sh / start.bat              # 顶层统一启动入口
├── configs/
│   ├── profiles/
│   │   ├── bus_orin.yaml             # 公交车实车默认 profile
│   │   └── demo_sim.yaml             # 无硬件离线仿真 profile
│   ├── calibration/bus_orin_calibration.yaml   # 相机内参 + 5 雷达外参 + 车体几何 + 地图原点
│   ├── dbc/HuaCe_620.dbc             # can0 惯导 DBC (0x31D/0x31E/0x31F/0x320~0x32C)
│   ├── dbc/NewZt_zhd_1005.dbc        # can1 线控反馈 DBC (0x0C01A5A7 / 0x0C02A5A7)
│   ├── dbc/new_ztbus_GPS.dbc         # 公交车 GPS 参考 DBC
│   ├── dbc/NewZT_Bus_ADAS_A7A5.dbc   # 公交车 ADAS 参考 DBC
│   └── dds/                          # UDP 16MB 缓冲配置与 socket_hook 源码
├── deploy/
│   ├── install_jetson.sh             # 域控一键初始化（桌面图标/免密 CAN/systemd 模板）
│   ├── start_tool.sh                 # 核心启动脚本（自动注入 ROS2 环境与 DDS 配置）
│   ├── can_up.sh                     # CAN 网卡安全拉起脚本
│   ├── build_drivers.sh              # 编译内置 ROS2 激光雷达驱动 driver_ws
│   ├── start_drivers.sh              # 独立启停内置雷达驱动
│   ├── launch_app.sh                 # 桌面快捷方式启动器
│   └── setup_dds_and_hooks.sh        # 编译 socket_hook.so 与 UDP 缓冲检查
├── driver_ws/                        # 内置 ROS2 激光雷达驱动工作空间
│   └── src/{rslidar_msg,rslidar_sdk} # 仅保留 RoboSense 雷达消息与驱动
├── scripts/
│   ├── read_episode_demo.py          # 离线读取/校验 Episode
│   ├── export_to_pcd.py              # 导出点云为 PCD
│   ├── redecode_raw_can.py           # 基于无损 raw_can 离线重解码
│   └── ros1_camera_pub4.py           # ROS1 多相机发布节点（4 路 V4L2 / camera0~3）
├── src/agv_data_loop/
│   ├── config.py                     # 配置模型与加载
│   ├── collectors/
│   │   ├── can_utils.py              # SocketCAN 只读监听 + DBC 解析
│   │   ├── can_chassis.py            # 公交车底盘反馈解析 (protocol: bus / dbc)
│   │   ├── can_ins_rtk.py            # 华测惯导解析 + WGS84→UTM 定位
│   │   ├── v4l2_camera.py            # 4 路 GMSL 相机 V4L2 直采
│   │   ├── ros2_std_bridge.py        # ROS2 点云/图像订阅（QoS 自适应）
│   │   ├── perception_launcher.py    # 内置 ROS2 雷达驱动自动拉起/管理
│   │   ├── raw_can_recorder.py       # 无损原始 CAN 旁路
│   │   └── sim_generator.py          # 仿真 CAN/图像/点云
│   ├── core/                         # 对齐器、Zarr/MP4 写入、标定快照、上下文、校验
│   ├── catalog/                      # SQLite 索引
│   ├── uploader/                     # HTTP 断点续传与本地目录同步
│   └── app/                          # Web 控制台与 CLI
└── tests/                            # 单元测试与端到端测试
```

---

## 2. 当前公交车硬件映射

| 部件 | 接口与配置 | 说明 |
| :--- | :--- | :--- |
| GPS/INS | `can0 @ 500k`，`protocol: huace_ins_le`，DBC `HuaCe_620.dbc` | 小端报文：`0x31D` 姿态、`0x31E` 经度、`0x31F` 纬度、`0x320` 周秒、`0x321` 角速度、`0x322` 加速度、`0x323` 状态、`0x325` 海拔、`0x327` 速度、`0x329` 加速度、`0x32C` 角速率；同时兼容 `0x32A/0x32D/0x32E` 旧 ID |
| 线控底盘反馈 | `can1 @ 250k`，`protocol: bus`，DBC `NewZt_zhd_1005.dbc` | 29 位扩展帧：`0x0C01A5A7` 转向反馈（`steering_deg = raw*0.1-1575`），`0x0C02A5A7` 驱动反馈（车速、档位、油门、运行状态、急停） |
| 相机 | 4 路 GMSL `ar0233yuv`，`/dev/video0~3`，1920×1080 UYVY | profile 使用 `source: v4l2` 直采，内参/畸变取自 `configs/calibration/bus_orin_calibration.yaml` |
| 激光雷达 | 5 路速腾 RoboSense：middle=RS80 @`192.168.193.200:2200`，front/back/left/right=RSBP @`.201~.204:2201~2204`（DIFOP `3200~3204`） | 由内置 `driver_ws/rslidar_sdk`（ROS2 Foxy）解码为 `/rslidar/{middle,front,back,left,right}/rslidar_points`，由采集器以 ROS2 订阅 |
| 存储 | 代码与数据放 NVMe（如 `/home/nvidia/work/agv_data_loop`、`/home/nvidia/work/agv_data_store`） | 避免写满 eMMC 根分区 |

> 当前实车 ROS2 环境仅安装 `rmw_fastrtps_cpp`，故 `bus_orin.yaml` 设置 `ros2_rmw: rmw_fastrtps_cpp`。

---

## 3. 时间对齐、落盘格式与标定快照

- **对齐**：默认 `10Hz` 主相机（`camera0`）锚定 + 单调时间锁 + 有界 hold；支持 CAN/INS 状态线性/角度插值（`interpolate_states: true`）。
- **落盘**：`Zarr v2 + MP4`：
  - `data.zarr/chassis` `(T,5)`、`imu` `(T,10)`、`rtk` `(T,10)`、`localization` `(T,5)`
  - `data.zarr/lidars/<name>/{lidar_data,lidar_len}`：CSR 变长点云 `[x,y,z,intensity]`（默认 `float16`，建图模式 `float32`）
  - `data.zarr/context/`：逐帧驾驶上下文（驾驶模式、急停、故障、接管/手动打标窗口）
  - `data.zarr/raw_streams/`：CAN/INS 原生高频无损流；`data.zarr/raw_can/<channel>/`：无损全量 CAN 帧
  - `videos/camera0~3.mp4`：默认 960×540 锁步 MP4（Jetson 优先 NVENC 硬编）；默认每 1.0s 抽取 1920×1080 原画关键帧到 `keyframes/`
  - `metadata.json`、`calibration.json`
- **标定快照**：`configs/calibration/bus_orin_calibration.yaml` 定义 4 路相机内参、5 路雷达外参（父坐标系 `middle_lidar`：`ppc_to_vehicle`、`cpc1_to_ppc(right)`、`cpc2_to_ppc(left)`、`cpc3_to_ppc(back)`、`cpc4_to_ppc(front)`）、车体几何与地图原点；每个 episode 的 `calibration.json` 会写入这些信息。
- 现有配置中无相机外参标定，`camera_extrinsics` 为空并记录备注。

> 完整 Episode 目录、数组维度、字段单位与训练读取约定见 [第 5 节](#5-episode-数据字典与存储规范算法训练侧必读)。

---

## 4. 部署与启动

### 4.1 域控一键安装

```bash
cd /home/nvidia/work/agv_data_loop
bash deploy/install_jetson.sh --profile bus_orin            # 桌面图标 + 默认配置 + CAN 免密
# 可选：开启开机后台自启
bash deploy/install_jetson.sh --profile bus_orin --enable-service
```

### 4.2 启动 / 停止

```bash
cd /home/nvidia/work/agv_data_loop
bash start.sh --profile bus_orin --background --port 8088   # 后台启动（自动拉起内置雷达驱动）
bash start.sh --stop                                        # 停止
```

- Web 控制台：`http://<Orin-IP>:8088`
- 桌面快捷方式：`~/Desktop/公交车数据采集.desktop`
- 离线仿真（任意 PC，无硬件）：
  ```bash
  bash start.sh --profile demo_sim --sim
  ```

> **注意**：内置 ROS2 `rslidar_sdk` 与 ROS1 `rslidar_sdk` 均占用 UDP `2200~2204`，两者不能同时运行。使用 ROS1 采集/自驾栈前先 `bash start.sh --stop`。

---

## 5. Episode 数据字典与存储规范（算法训练侧必读）

每个 Episode 在录制过程中位于 `.recording_<episode_id>/` 临时目录，停止录制并校验通过后原子重命名为 `<vehicle_id>_<YYYYMMDD_HHMMSS>_<seq>/`（公交车实车 `vehicle_id` 为 `bus_01`，例如 `bus_01_20261230_180000_001`）。所有训练读取应只依赖本文档字段，不依赖内部临时格式。

### 5.1 目录结构

```text
<vehicle_id>_<YYYYMMDD_HHMMSS>_<seq>/
├── metadata.json                 # Episode 元数据、language_instruction、task_context、对齐统计与事件列表
├── calibration.json              # 当包标定快照（4 路相机原生/视频内参、5 路雷达外参、车体几何、INS 定位参数）
├── videos/
│   ├── camera0.mp4               # 默认 960x540 MP4 (Jetson 优先 NVENC 硬编)，恰好 T 帧 @10fps (faststart)
│   ├── camera1.mp4               # 恰好 T 帧，第 t 帧严格对应 timestamps[t]
│   ├── camera2.mp4
│   └── camera3.mp4
├── keyframes/                    # 默认每 1.0s 抽取 1920x1080 原画关键帧，供算法训练标注
│   ├── index.json                # 记录每张关键帧对应的 frame_idx、精确时间戳、文件路径与分辨率
│   └── camera0/frame_000000.jpg  # camera0~3 各自子目录
├── images/                       # 仅当 video_backend 为 raw_bmp/raw_png（如 demo_sim）时替代 videos/
└── data.zarr/                    # 标准 Zarr v2 DirectoryStore
    ├── timestamps                # [T]      float64  对齐帧 Unix 时间戳（秒，严格递增）
    ├── chassis                   # [T, 5]   float32  底盘执行反馈（倒档 speed_mps 带负号）
    ├── imu                       # [T, 10]  float32  车体系角速度/加速度/姿态角/INS 状态
    ├── rtk                       # [T, 10]  float32  GNSS 经纬高/速度/标准差/星数/状态
    ├── localization              # [T, 5]   float32  厂区 Map 系定位位姿与速度
    ├── context/
    │   ├── drive_mode            # [T]      int8     -1:未知, 0:手动, 1:自动, 2:遥控
    │   ├── e_stop                # [T]      int8     0:正常, 1:急停按下
    │   ├── fault                 # [T]      int8     0:正常, 1:底盘故障码非零
    │   ├── takeover_flag         # [T]      int8     1:处于自动切手动接管前后 ±W 窗口内
    │   └── manual_mark           # [T]      int8     1:处于人工重点打标前后 ±W 窗口内
    ├── lidars/                   # vla_only 模式下不生成；目录名与 profile 中启用的雷达名一致
    │   ├── middle_lidar/
    │   │   ├── lidar_data        # [N_sum, 4] float16（默认）/ float32（建图采集）
    │   │   └── lidar_len         # [T]        int32    每帧点云数量 N_t (sum(lidar_len) == N_sum)
    │   ├── front_lidar/
    │   ├── back_lidar/
    │   ├── left_lidar/
    │   └── right_lidar/
    ├── raw_streams/              # 【第2层：原生高频无损层】保留全量 CAN/INS 状态样本（默认开启）
    │   ├── chassis/              # timestamps [N_c], data [N_c, 5], context [N_c, 3]
    │   ├── imu/                  # timestamps [N_i], data [N_i, 10]
    │   ├── rtk/                  # timestamps [N_r], data [N_r, 10]
    │   └── localization/         # timestamps [N_l], data [N_l, 5]
    └── raw_can/                  # 【第2层：无损全量 SocketCAN 旁路】不丢任何过滤外帧
        ├── can0/                 # timestamps [N] float64, can_id [N] uint32, dlc [N] uint8, data [N, 8] uint8
        └── can1/
```

说明：
- `enabled_states` 决定生成哪些对齐状态数组与 `raw_streams/<state>`（公交车默认全部启用：`chassis`、`imu`、`rtk`、`localization`）。
- Web 顶栏切换 `vla_only` 模式时不采集、不生成 `data.zarr/lidars/`，仅保留 4 路相机 + CAN/INS 状态与原始流；`mapping` 模式将雷达点云切换为 `float32`（默认 `float16` 省空间）。
- 仿真 profile 使用 `raw_bmp` 后端时，相机帧写入 `images/<camera>/frame_000000.bmp` 且不生成 MP4 与关键帧。

### 5.2 `metadata.json` 关键字段

| 字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `schema_version` / `episode_id` | str | 固定 `agv_data_loop_v1`；Episode 目录名 |
| `vehicle_id` / `profile_name` | str | 车辆与配置名（实车 `bus_01` / `bus_orin`） |
| `record_mode` / `vla_only` | str / bool | `full`、`vla_only`、`mapping` |
| `start_time` / `end_time` / `duration_s` | float | 对齐帧首尾 Unix 时间戳与时长（秒） |
| `num_frames` / `rate_hz` / `lidar_dtype` | int / float / str | 对齐帧数 `T`、采样率、点云存储精度 |
| `operator_note` / `language_instruction` / `tags` | str / list | 操作员备注、任务指令（来自 `task_context` 或备注）、标签 |
| `enabled_states` / `enabled_cameras` / `enabled_lidars` | list[str] | 实际落盘的传感器名称 |
| `camera_sources` / `camera_devices` | dict | 相机来源（`v4l2`/`ros2`/`sim` 等）与设备节点 |
| `calibration_file` | str | 固定为 `calibration.json` |
| `context` | dict | `has_takeover`、`takeover_count`、`e_stop_count`、`fault_count`、`manual_mark_count`、`segments`、`events` |
| `task_context` | dict | 任务快照（ROS2/仿真任务提供者，可为空） |
| `alignment_stats` | dict | 各传感器 `new` / `hold` / `skip` 帧统计（只包含实际录制的传感器） |
| `alignment_offset_ms` | dict | 各传感器相对对齐时间戳偏差的 `n` / `mean_ms` / `p50_ms` / `abs_p95_ms` / `abs_max_ms` / 插值计数与 bracket span |
| `raw_stream_counts` / `raw_can_counts` | dict | 第 2 层高频无损流样本数 / 每通道 CAN 帧数 |
| `raw_can` | dict | 各通道协议、波特率、角色与帧数摘要 |
| `video_encoding` / `keyframes` | dict | 视频编码信息（容器、编码器、宽高、帧数、大小）与关键帧摘要 |

`context.events` 中每个事件为 `{frame_idx, timestamp, event_type, note}`，`event_type` 取值：`human_takeover`（`auto → manual` 接管）、`e_stop`（急停上升沿）、`fault`（底盘故障上升沿）、`manual_mark`（人工打标）。`W` 由 profile 的 `alignment.takeover_window_seconds` 决定（公交车默认 3.0s，即 ±30 帧）。

### 5.3 `calibration.json` 关键字段

| 字段 | 说明 |
| :--- | :--- |
| `schema_version` / `captured_at` | `agv_calibration_v1` / 快照时间戳 |
| `vehicle_id` / `profile_name` / `record_mode` / `chassis_protocol` | 采集上下文 |
| `source_files` | 本包使用的标定 YAML 路径、`sha256` 前 16 位、大小与修改时间 |
| `cameras.<name>` | 每路相机的 `topic`、`source`、`device`、`undistorted_by_driver`、`raw_dist_coeffs`、`native_intrinsics`（1920×1080）、`video_intrinsics`（960×540，含 `scale_xy` 与 `K` 矩阵）；如有相机外参则带 `extrinsic_to_vehicle` |
| `lidar_rig` | 父坐标系、`mapping`（雷达名 → ROS2 话题）、型号、网络地址与端口、`enabled_lidars`，以及 `ppc_to_vehicle` / `cpc1_to_ppc`~`cpc4_to_ppc` 外参（平移 m、角度 rad） |
| `vehicle_geometry` | 轴距、车宽/长/高、后轴到车头距离、加速度/转弯半径限制、`world_origin_utm` |
| `camera_extrinsics` / `extrinsics_notes` | 相机外参（当前为空）及说明 |
| `ins_localization` | `world_origin_utm`、`lever_arm_offset_m`、`leap_seconds` |

### 5.4 对齐帧数组字典（第一层，`T` 帧 @ `rate_hz`，默认 10Hz）

| 数组 | Shape / dtype | 字段定义 |
| :--- | :--- | :--- |
| `timestamps` | `[T]` float64 | 对齐帧 Unix 时间戳（秒），严格递增；视频第 `t` 帧、所有 `[T,...]` 数组第 `t` 行严格对应同一 `timestamps[t]` |
| `chassis` | `[T, 5]` float32 | `[steering_deg, speed_mps(signed: R<0, D>=0), throttle_pct, brake_mpa, gear(-1=R, 0=N, 1=D)]`；`steering_deg` 来自 `0x0C01A5A7`（`raw*0.1-1575`），车速/油门/档位/运行状态/急停来自 `0x0C02A5A7`；当前公交车线控帧不提供制动压力，`brake_mpa` 保留 0.0 |
| `imu` | `[T, 10]` float32 | `[wx, wy, wz (rad/s), ax, ay, az (m/s^2), roll, pitch, heading (deg), ins_status]`；来自 `can0` 华测惯导（航向角北东地约定，`heading` 单位度） |
| `rtk` | `[T, 10]` float32 | `[lat_deg, lon_deg, alt_m, vel_e_mps, vel_n_mps, vel_u_mps, std_e_m, std_n_m, sats_used, gnss_status]` |
| `localization` | `[T, 5]` float32 | `[map_x_m, map_y_m, map_z_m, yaw_deg, speed_mps]`；由 INS 经纬高相对 `world_origin_utm` 投影得到的厂区/Map 系定位 |
| `context/<name>` | `[T]` int8 | 见 5.5 |
| `lidars/<name>/lidar_len` | `[T]` int32 | 每个对齐帧的雷达点数 `N_t`（未命中/超时帧为 0） |
| `lidars/<name>/lidar_data` | `[N_sum, 4]` float16 或 float32 | CSR 拼接点云：`[x_m, y_m, z_m, intensity]`；第 `t` 帧切片为 `lidar_data[sum(lidar_len[:t]):sum(lidar_len[:t+1])]`，`sum(lidar_len) == N_sum` |
| `raw_streams/...` | 变长 `[N]` | 见 5.6 |
| `raw_can/<channel>/...` | 变长 `[N]` | 见 5.7 |

> 雷达数组位于 `lidars/<name>/`，`<name>` 取值 `middle_lidar`、`front_lidar`、`back_lidar`、`left_lidar`、`right_lidar`；`lidar_data` 默认按 `float16` 存储节省约一半空间，点击 Web【建图采集】后写入 `float32`。

### 5.5 驾驶上下文数组（`data.zarr/context/`）

| 数组 | dtype | 取值与含义 |
| :--- | :--- | :--- |
| `drive_mode` | int8 | `-1` 未知 / `0` 手动 / `1` 自动 / `2` 遥控（来自线控反馈 `Veh_running_state`） |
| `e_stop` | int8 | `0` 正常 / `1` 急停按下（来自 `Emergency_break` 非零） |
| `fault` | int8 | `0` 正常 / `1` 底盘故障（当前公交车 `protocol: bus` 未上报故障位，保持 0） |
| `takeover_flag` | int8 | 检测到 `drive_mode: 1 → 0` 自动切手动事件前后 ±W 帧为 1，其余为 0 |
| `manual_mark` | int8 | Web【重点打标】前后 ±W 帧为 1，其余为 0 |

### 5.6 第 2 层：原生高频无损状态流（`data.zarr/raw_streams/`）

按传感器原始频率（未经 10Hz 对齐抽帧）额外落盘一份，默认开启（`alignment.enable_raw_streams: true`），与第一层共享同一标定与 `timestamps` 基准：

| 目录 | 文件 | Shape / dtype | 说明 |
| :--- | :--- | :--- | :--- |
| `chassis/` | `timestamps` / `data` / `context` | `[N_c]` float64 / `[N_c, 5]` float32 / `[N_c, 3]` int8 | `data` 字段同 `chassis`；`context` 为 `[drive_mode, e_stop, fault]` |
| `imu/` | `timestamps` / `data` | `[N_i]` float64 / `[N_i, 10]` float32 | 字段同 `imu` |
| `rtk/` | `timestamps` / `data` | `[N_r]` float64 / `[N_r, 10]` float32 | 字段同 `rtk` |
| `localization/` | `timestamps` / `data` | `[N_l]` float64 / `[N_l, 5]` float32 | 字段同 `localization` |

各流实际样本数记录在 `metadata.json` 的 `raw_stream_counts`，`raw_streams/<state>/timestamps` 为单调非递减的原始时间戳；当 `enable_raw_streams: false` 时不生成该目录。

### 5.7 第 2 层：无损全量 SocketCAN 旁路（`data.zarr/raw_can/`）

每个已配置 CAN 通道（公交车为 `can0` 惯导总线、`can1` 线控总线）独立一个 Zarr 组，记录**所有**经过内核过滤的原始帧（含解析器未使用的报文，便于后续重解码）：

| 数组 | Shape / dtype | 说明 |
| :--- | :--- | :--- |
| `timestamps` | `[N]` float64 | 帧接收时间（优先内核 `SO_TIMESTAMPNS` 硬件时间戳，回退墙钟） |
| `can_id` | `[N]` uint32 | SocketCAN 原始 `can_id`；29 位扩展帧最高位带 `CAN_EFF_FLAG`（`0x80000000`），比对时需先 `& 0x1FFFFFFF` |
| `dlc` | `[N]` uint8 | 数据长度 0~8 |
| `data` | `[N, 8]` uint8 | 原始 8 字节数据（不足 8 字节补 0） |

通道属性含 `bitrate`、`roles`、`protocol`，组属性 `format=socketcan_raw_v1`、`unfiltered=true`。`metadata.json` 的 `raw_can_counts` 记录每通道帧数，`raw_can` 记录每通道 ID 统计；`scripts/redecode_raw_can.py` 可基于该目录离线重解码或导出 `candump -l` 日志。

### 5.8 视频、关键帧与图像序列

- **MP4（默认）**：`videos/<camera>.mp4`，默认 `960x540`、`rate_hz`（10fps）、恰好 `T` 帧，H.264 faststart（Jetson 优先 NVENC 硬编，回退 OpenCV/FFmpeg/内置 MP4）。缺失相机帧以黑帧补齐，保证 `T` 帧与 `timestamps` 一一对齐；编码/宽度/帧数/校验结果写入 `metadata.json.video_encoding`。
- **关键帧（默认开启，`alignment.keyframe_interval_s: 1.0`）**：每路相机每 1.0s 从原生 1920×1080 新帧抽取一张 JPEG（回退 PNG）到 `keyframes/<camera>/frame_<frame_idx:06d>.jpg`，对应帧下标与精确时间写入 `keyframes/index.json`：
  ```json
  {
    "interval_s": 1.0,
    "image_format": "jpg",
    "slots_sampled": 12,
    "images_written": 48,
    "cameras": {
      "camera0": [
        {"frame_idx": 0, "timestamp": 1731750000.0, "file": "keyframes/camera0/frame_000000.jpg", "width": 1920, "height": 1080}
      ]
    }
  }
  ```
  关键帧仅使用真实新帧（`mock_black` 与 hold/skip 帧不写入）。将 `keyframe_interval_s` 设为 `0.0` 可关闭。
- **图像序列（`raw_bmp`/`raw_png` 后端）**：不生成 `videos/` 与 `keyframes/`，相机帧按 `images/<camera>/frame_<idx:06d>.{bmp,png}` 无损原图写入（用于 `demo_sim` 等离线仿真）。

### 5.9 校验与训练读取约定

- `metadata.json.num_frames == len(timestamps)`；所有 `[T,...]` 数组第一维等于 `T`；`chassis/imu/rtk/localization` 不得含 NaN/Inf（允许通过 `np.isfinite` 过滤）；`lidars/<name>/lidar_len` 非负且点数总和等于 `lidar_data.shape[0]`；MP4 帧数等于 `T` 且 `moov` 位于 `mdat` 之前（faststart）；关键帧数量与 `keyframes/index.json` 一致；`raw_streams`、`raw_can` 行数与 `metadata.json` 统计一致。
- 训练读取最小示例（Python）：
  ```python
  import json, numpy as np
  from pathlib import Path
  from agv_data_loop.core.zarr_writer import read_zarr_array

  ep = Path("bus_01_20261230_180000_001")
  meta = json.loads((ep / "metadata.json").read_text(encoding="utf-8"))
  ts = read_zarr_array(ep / "data.zarr" / "timestamps")          # [T]
  chassis = read_zarr_array(ep / "data.zarr" / "chassis")        # [T,5]
  llen = read_zarr_array(ep / "data.zarr" / "lidars" / "middle_lidar" / "lidar_len")
  ldata = read_zarr_array(ep / "data.zarr" / "lidars" / "middle_lidar" / "lidar_data")
  pts_t = ldata[int(llen[:t].sum()):int(llen[:t+1].sum())]        # 第 t 帧 [N_t,4]
  ```
- 离线快速体检：`PYTHONPATH=src python3 scripts/read_episode_demo.py <episode_dir> --frame 0`；若需校验完整性，脚本退出码 0 表示 `VALID`。

---

## 6. ROS1 全量 rosbag 采集与离线回放

Orin 已安装 ROS1 Noetic，实车 ROS1 工作空间（`/home/nvidia/work/LicTruck`）可启动 5 路雷达、can0 惯导与 can1 线控底盘反馈节点；4 路相机使用 `scripts/ros1_camera_pub4.py`（读取 `configs/calibration/bus_orin_calibration.yaml` 中的内参，发布与实车一致的 `/camera0~3` 话题）。

### 6.1 节点启动

```bash
source /opt/ros/noetic/setup.bash
source /home/nvidia/work/LicTruck/devel/setup.bash
roslaunch rslidar_sdk start.launch                # 5 路雷达 /rslidar/{middle,front,back,left,right}/rslidar_points
roslaunch localization gps.launch                 # can0 惯导 -> /gps_imu
rosrun wirecontrol wirecontrol_sub.py             # can1 线控反馈 -> /ToControl_msg 等 7 个话题
python3 scripts/ros1_camera_pub4.py               # 4 路相机 -> /camera0~3/color/image_raw + camera_info
```

> 使用 ROS1 雷达栈前先执行 `bash start.sh --stop`，避免与内置 ROS2 `rslidar_sdk` 抢占 UDP `2200~2204` / `3200~3204`。

### 6.2 ROS1 话题字典（全量 rosbag 采集）

| 话题 | 消息类型 | 约频率 | 内容说明 |
| :--- | :--- | :--- | :--- |
| `/rslidar/middle/rslidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | 中雷达 RS80；`frame_id=world_rs`，`point_step=16`，字段 `x,y,z,intensity`（float32），约 14.4 万点/帧 |
| `/rslidar/front/rslidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | 前雷达 RSBP，同字段，约 5.76 万点/帧 |
| `/rslidar/back/rslidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | 后雷达 RSBP |
| `/rslidar/left/rslidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | 左雷达 RSBP |
| `/rslidar/right/rslidar_points` | `sensor_msgs/PointCloud2` | 10 Hz | 右雷达 RSBP |
| `/camera0/color/image_raw` ~ `/camera3/color/image_raw` | `sensor_msgs/Image` | 10 Hz | 4 路 GMSL 相机，1920×1080 `bgr8`，`step=5760`，`frame_id=camera_frame` |
| `/camera0/color/camera_info` ~ `/camera3/color/camera_info` | `sensor_msgs/CameraInfo` | 10 Hz | `plumb_bob`，`K` / `D` / `P` 与标定文件一致 |
| `/gps_imu` | `msg_gen/Gps` | ~310 Hz | can0 惯导：`header, gps_time, state, lat, lon, posX/Y/Z, Rear_posX/Y/Z, oriX/Y/Z, velX/Y/Z, speed, accelX/Y/Z, angVelX/Y/Z` |
| `/ToControl_msg` | `msg_gen/ToControl` | ~151 Hz | can1 线控反馈：方向盘角、档位、油门/制动踏板、车速、锁止/接管/急停状态等 |
| `/State_msg` | `msg_gen/State` | ~151 Hz | 整车状态：A2M 接管、驾驶/发动机/驻车/EBS/EPB/EPS/举升/急停等 |
| `/Break_msg` | `msg_gen/Break` | ~151 Hz | 四轮制动压力、缓速器扭矩、EPB 压力 |
| `/Engine_msg` | `msg_gen/Engine` | ~151 Hz | 发动机水温/油温/油量/机油压力/尿素/工时/熄火状态 |
| `/Driving_msg` | `msg_gen/Driving` | ~151 Hz | 档位、车速、灯光、喇叭、空调/雨刮状态 |
| `/Power_msg` | `msg_gen/Power` | ~151 Hz | 油耗、电瓶电压 |
| `/MileMeter_msg` | `msg_gen/MileMeter` | ~151 Hz | 总里程 / 小计里程 |

> 频率为实车 8.2s 全量包的典型统计值（3 路雷达/相机 10Hz，`/gps_imu` 约 310Hz，线控反馈约 151Hz）；实际频率随节点与车辆状态略有浮动。自定义 `msg_gen/*` 消息定义位于 ROS1 工作空间 `msg_gen/msg/*.msg`。

### 6.3 录制与回放示例

```bash
rosbag record -O /home/nvidia/work/ros_bags/bus_full_$(date +%Y%m%d_%H%M%S).bag \
  /gps_imu /ToControl_msg /Power_msg /State_msg /Break_msg /Engine_msg /Driving_msg /MileMeter_msg \
  /rslidar/middle/rslidar_points /rslidar/front/rslidar_points /rslidar/back/rslidar_points \
  /rslidar/left/rslidar_points /rslidar/right/rslidar_points \
  /camera0/color/image_raw /camera0/color/camera_info \
  /camera1/color/image_raw /camera1/color/camera_info \
  /camera2/color/image_raw /camera2/color/camera_info \
  /camera3/color/image_raw /camera3/color/camera_info

rosbag info /home/nvidia/work/ros_bags/bus_full_*.bag
rosbag play /home/nvidia/work/ros_bags/bus_full_*.bag --clock
```

> ROS1 `rosbag` 仅用于全量原始数据采集/回放；训练侧 Episode（第 5 节）由 `agv_data_loop` 在线对齐直接落盘，不需要再从 bag 转换。

---

## 7. ROS2 环境与启动参数

- `deploy/start_tool.sh` 自动 source `/opt/ros/foxy/setup.bash`（或 humble），并按 profile 设置 `RMW_IMPLEMENTATION`；仅当使用 CycloneDDS 时注入 `configs/dds/lidar_dds_config.xml`。
- 常用参数：

| 参数 | 说明 |
| --- | --- |
| `--profile <name>` | `bus_orin`（默认）/ `demo_sim` 或自定义 YAML 路径 |
| `--sim` | 强制全链路仿真 |
| `--background` / `--restart` / `--stop` | 后台启动 / 重启 / 停止 |
| `--port <port>` | Web 端口，默认 8088 |
| `--storage-dir <dir>` | 覆盖数据存储根目录 |
| `--auto-bringup` / `--no-auto-bringup` | 启停自动拉起传感器驱动 |
| `--vla-only` | 仅采相机 + CAN 状态，跳过雷达 |
| `--ros-domain-id <id>` / `--ros2-best-effort` | ROS2 域 ID / BEST_EFFORT 订阅 |

---

## 8. Web REST API 摘要

| 方法 & 路径 | 说明 |
| --- | --- |
| `GET /api/status` | 录制状态、帧数、各传感器在线/HZ、CAN/驱动/磁盘/上传状态 |
| `POST /api/record/start` | 开始采集（body 可带 `note`） |
| `POST /api/record/stop` | 停止并完成 Zarr/MP4 校验落盘 |
| `POST /api/record/mark` | 手动重点打标 |
| `GET /api/can/status` / `POST /api/can/up` | 查询/拉起 CAN 通道 |
| `POST /api/perception/start` / `stop` | 启动/停止内置 ROS2 雷达驱动 |
| `GET/POST /api/settings` | 读取/热更新上传地址、自动上传、带宽限速等 |
| `POST /api/upload/test` / `pause` | 测试上传目标 / 暂停恢复上传队列 |
| `GET /api/episodes` / `GET /api/episodes/<id>` | 查询 Episode 列表与详情 |
| `POST /api/episodes/<id>/upload` / `labels` | 重新上传 / 修改标签备注 |
| `DELETE /api/episodes/<id>` | 删除 Episode |
| `GET /api/cameras/config` / `POST /api/cameras/config` | 查看/热切换相机通道（`v4l2`/`ros2`/`mock_black`/`disabled`） |
| `POST /api/cameras/probe` | 并行探测视频设备与 ROS2 话题 |
| `GET /api/cameras/<name>/preview.png` | 相机实时预览 |

---

## 9. 离线校验与重解码

```bash
PYTHONPATH=src python3 scripts/read_episode_demo.py <episode_dir>
PYTHONPATH=src python3 scripts/redecode_raw_can.py <episode_dir> --inspect-only
PYTHONPATH=src python3 scripts/redecode_raw_can.py <episode_dir> --profile bus_orin --in-place
PYTHONPATH=src python3 scripts/export_to_pcd.py <episode_dir> --help
```

运行自动化测试：
```bash
PYTHONPATH=src python3 -m unittest discover -s tests -v
```

---

## 10. 远程访问与常见排查

- 远程组网：设备已配置蒲公英（pgyvpn），可直接通过虚拟 IP 访问 SSH 与 Web（无需网线）。
- 打包/采集前确认：
  - `can0` / `can1` 已 UP 且波特率正确（`deploy/can_up.sh --status --profile bus_orin`）
  - `/dev/video0~3` 存在且无其他进程占用
  - 若 Web 状态中雷达为“节能待命”，开始录制后自动订阅；若雷达离线，检查内置 `rslidar_sdk` 是否被其他进程占用端口
- 更多部署/标定/ROS1 bag/蒲公英记录见 [`ORIN_BUS_DEPLOYMENT.md`](ORIN_BUS_DEPLOYMENT.md)。
