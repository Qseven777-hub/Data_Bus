# Orin 实车部署与硬件适配记录（LicTruck 矿卡，2026-12-30）

部署位置：`/home/nvidia/work/agv_data_loop`（NVMe，剩余约 1.7T）；数据目录：`/home/nvidia/work/agv_data_store`。
默认 profile：`lictruck_orin`（`configs/default_profile.txt`）。Web 控制台：`http://<Orin-IP>:8088`。

## 1. 实车硬件映射（现场实测）

| 部件 | 实车配置 | 适配方式 |
| :--- | :--- | :--- |
| GPS/INS | `can0` @ 500k，DBC `HuaCe_620.dbc`，实测 ID `0x31D/0x31E/0x31F/0x320~0x32C`（Little-Endian） | `protocol: huace_ins_le`，在 `can_ins_rtk.py` 增加 `0x31D/0x31E/0x31F` 别名（对应旧协议 `0x32A/0x32D/0x32E`）；地图原点取 `base.yaml` 的 `[526733, 4316017]` |
| 底盘/线控反馈 | `can1` @ 250k，29-bit 扩展帧，DBC `NewZt_zhd_1005.dbc`：`0x0C01A5A7`(Steer_Feedback, ~101Hz) + `0x0C02A5A7`(Drive_Feedback, ~50Hz) | 新增 `protocol: lictruck`（修正内核过滤与 `CAN_EFF_FLAG` 匹配）：`steering_deg = raw*0.1-1575`，`speed_mps = V_speed*0.5/3.6`，gear/drive_mode/e_stop/油门百分比 |
| 相机 | 4 路 GMSL `ar0233yuv`，`/dev/video0~3`，1920x1080@30fps UYVY | `source: v4l2`，OpenCV V4L2 直采（`v4l2_eof` 硬件时间戳，无需 ROS 相机驱动）；内参按 `LicTruck/src/camera_dev/config/camera_dev_params_0~3.yaml` 填入 profile |
| 激光雷达 | 5 路速腾 RoboSense（RS80 + 4×RSBP），IP `192.168.193.200~204` → 本机 `192.168.193.102`，MSOP `2200~2204` / DIFOP `3200~3204` | 编译内置 `driver_ws` 的 `rslidar_msg` + `rslidar_sdk`（ROS2 Foxy）；新增 `driver_ws/src/rslidar_sdk/config/config_lictruck_orin.yaml`（5 路 + `host_address` + 4MB recvbuf）；`launch/start.py` 支持 `AGV_RSLIDAR_CONFIG` 环境变量，`perception_launcher.py` 自动按 profile 选择 `config_<profile>.yaml` |
| 雷达话题 | `/rslidar/middle/rslidar_points`、`.../front/...`、`.../back/...`、`.../left/...`、`.../right/...`（与 `LicTruck/ConfigFile/yaml/rs_sdk_config.yaml` 一致） | profile 中 5 路 `source: ros2` 订阅 |

> 本机 ROS2 Foxy 仅安装了 `rmw_fastrtps_cpp`（没有 `rmw_cyclonedds_cpp`），因此 `lictruck_orin.yaml` 设置 `ros2_rmw: rmw_fastrtps_cpp`。
> 系统 UDP 缓冲已持久化到 `/etc/sysctl.d/99-agv-loop-udp.conf`（rmem/wmem default 16MB / max 32MB）。

## 2. 系统卡顿/卡死根因与已做修复

1. **USB WiFi 驱动 rtl8192cu 刷屏（主因）**：`wlan0` 原先绑定 `rtl8192cu/rtl_usb`，启动后持续刷 `rtl_usb: Pending RX skbuff queue full! (qlen: 64)`，每秒数十~数百条，导致 journald/rsyslog 写盘、D 状态 kworker 大量堆积，CPU0 软中断 90%+，最终 PAM/sshd 会话创建挂死、系统卡死。
   - 修复：`/etc/modprobe.d/blacklist-rtl-usb-wifi.conf` 仅禁用 `rtl8192cu/rtl_usb/rtl8192c_common/rtlwifi`，改由 **`rtl8xxxu`** 驱动同一块 RTL8192CU USB WiFi（`/etc/modules-load.d/rtl8xxxu.conf` 确保开机加载）。`rtl8xxxu` 工作稳定、无日志刷屏，`wlan0` 自动连上 `ZTE-SYC` 并可访问外网（为蒲公英提供联网）。
2. **CAN1 波特率错误（次主因）**：`/etc/rc.local` 原先把 `can1` 配成 500k，而车辆 `LicTruck/one_click_star/can_up.sh` 明确规定 `can1=CAR @250k`。500k 下总线立即 error-passive，7 分钟产生 869 万次中断、TASKLET 软中断 30 亿次，CPU0 被拖死。
   - 修复：`/etc/rc.local` 的 `can1` 改为 `bitrate 250000`；修正 `LicTruck/one_click_star/can_up.sh` 中错误的 `ip link set down canX` 语法（改为 `ip link set canX down`）。修复后 can1 error=0，稳定接收 0x0C01A5A7 (~100Hz) 与 0x0C02A5A7 (~50Hz)。
3. **5 路雷达 100Mbps UDP 流量无进程消费**：原状态 5 路雷达 MSOP 数据全发给 Orin，但无接收进程 → 每 7 分钟 5.37M 个 UDP NoPorts 包、eth0 RX ~100Mbps、NET_RX 软中断 912 万次。
   - 修复：由内置 `rslidar_sdk`（ROS2）绑定 2200~2204 端口消费数据；系统启动时不再添加 iptables drop 规则（否则雷达驱动收不到包）。
4. **eMMC 根分区紧张**：根分区 54G（曾 92%，重启后 77%），代码与 `data_store` 全部放 NVMe `/home/nvidia/work`。

## 3. 启动/使用方式

```bash
cd /home/nvidia/work/agv_data_loop
# 后台启动（profile 默认已是 lictruck_orin，自动拉起内置 ROS2 雷达驱动）
bash start.sh --profile lictruck_orin --background --port 8088
# 停止
bash start.sh --stop
```

- 桌面已生成快捷方式：`~/Desktop/夹抱车数据采集.desktop`（双击打开 Web 采集界面）。
- `lictruck_orin.yaml` 中 `auto_bringup_sensors: true`：服务启动后自动拉起 `rslidar_sdk`；Web 状态显示 4 组传感器全部就绪（底盘(线控)/惯导/4 相机/5 雷达）。
- **未启用 systemd 开机自启**（避免与矿卡原有 LicTruck 自动运行脚本抢占雷达 UDP 端口）。如需开机自启：
  `cd /home/nvidia/work/agv_data_loop && sudo bash deploy/install_jetson.sh --profile lictruck_orin --enable-service`
- **注意**：不要同时运行 LicTruck 自带 `roslaunch rslidar_sdk start.launch`（ROS1，同样绑定 2200~2204，会与本工具内置雷达驱动冲突）；运行本采集工具前请确认未启动另一套 rslidar_sdk。

## 4. 验证记录

- 自动化测试：Orin 上运行 `PYTHONPATH=src python3 -m unittest discover -s tests` → **67/67 OK**。
- 10 秒实采冒烟测试：`lic_truck_01_20261230_171442_001`，10Hz，103 帧，136MB，`valid_status=VALID`，生成 4 路 `videos/camera0~3.mp4` + `data.zarr` + `raw_can`（can0 3027 帧 / can1 1672 帧）；5 路雷达在录制期间 10Hz 命中（RS80 144000 点/帧，RSBP 约 57600 点/帧）。
- 控制台状态：readiness=ready；底盘(线控) 在线、IMU/RTK/localization 约 50Hz、相机 4/4 在线、雷达 5/5 在线（待机时按需订阅显示“节能待命”，录制时自动订阅）。
- 系统状态：load ~4.5（8 核，含 5 雷达解码 + 4 相机 + WebUI），无异常 D 状态堆积，SSH 连续多会话正常。

## 5. 实车传感器布局与标定快照

- 已新增 `configs/calibration/lictruck_orin_calibration.yaml`（按实车 LicTruck 配置整理）：
  - 4 路相机内参/畸变（camera0~3，1920x1080，bgr8）
  - 5 路雷达外参：`ppc_to_vehicle`、`cpc1_to_ppc(right)`、`cpc2_to_ppc(left)`、`cpc3_to_ppc(back)`、`cpc4_to_ppc(front)`，角度单位 rad
  - 车体几何（轴距 4.85m、宽 2.43m、长 8.19m、高 3.185m、后轴到车头 5.85m、地图原点 [526733,4316017]）
  - 相机外参在 LicTruck 现有配置中缺失，`camera_extrinsics: {}` 并写入备注
- `calibration_snapshot.py` 已扩展：episode 的 `calibration.json` 现在包含完整 `lidar_rig`（所有 `*_to_ppc/_to_vehicle`）、`vehicle_geometry`、`camera_extrinsics`、`extrinsics_notes`。

## 6. ROS1 全量 rosbag 采集与蒲公英组网

- 系统已安装 ROS1 Noetic，`LicTruck` 工作空间（`/home/nvidia/work/LicTruck/devel`）可直接运行：
  - `roslaunch rslidar_sdk start.launch`（5 路雷达 ROS1 点云）
  - `roslaunch localization gps.launch`（can0 GPS/INS → `/gps_imu`）
  - `rosrun wirecontrol wirecontrol_sub.py`（can1 底盘反馈 → `/ToControl_msg` 等 7 个话题）
  - 相机使用 `scripts/ros1_camera_pub4.py`（ROS1 V4L2 多相机节点，4 路 10Hz `/camera0~3/color/image_raw` + `camera_info`；原 `camera_dev` 因链接 OpenCV 4.5 缺失库且全局设备 ID 无法 4 路同跑）
- 已录制全量 rosbag：`/home/nvidia/work/ros_bags/lictruck_full_20261230_173509.bag`（8.2s，2.3GB，12282 条，含 5 雷达 + 4 相机 + GPS/IMU + 线控反馈；本机副本 `/home/q/gqzl/Data_Bus/lictruck_vehicle_data/`）。
- 蒲公英（pgyvpn）已配置：登录 UID `123824990:002`（昵称 Bus），组网 `Qseven_bus_data`，Orin 虚拟 IP `172.16.1.114`，笔记本 `172.16.2.197`；已验证可经 `172.16.1.114` 访问 Web(8088)/SSH，无需网线。`region=mainland`、`autologin=true`。
- 注意：运行 `agv_data_loop` 内置 ROS2 `rslidar_sdk` 与运行 LicTruck ROS1 `rslidar_sdk` **二选一**（都占用 UDP 2200~2204）。
