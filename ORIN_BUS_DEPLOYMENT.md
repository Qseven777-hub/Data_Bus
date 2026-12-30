# Orin 公交车实车部署与硬件适配记录（2026-12-30）

- 部署目录：`/home/nvidia/work/agv_data_loop`（NVMe，约 1.7T 余量）
- 数据目录：`/home/nvidia/work/agv_data_store`
- 默认 profile：`bus_orin`（`configs/default_profile.txt`）
- Web 控制台：`http://<Orin-IP>:8088`；蒲公英内网：`http://172.16.1.114:8088`
- 快捷方式：`~/Desktop/公交车数据采集.desktop`

## 1. 实车硬件映射

| 部件 | 实车配置 | 适配方式 |
| :--- | :--- | :--- |
| GPS/INS | `can0 @ 500k`，`HuaCe_620.dbc`，小端报文 `0x31D/0x31E/0x31F/0x320~0x32C` | `protocol: huace_ins_le`，兼容 `0x31D` 姿态、`0x31E` 经度、`0x31F` 纬度及旧 ID 别名；地图原点 `[526733, 4316017]` |
| 线控底盘反馈 | `can1 @ 250k`，29 位扩展帧，`NewZt_zhd_1005.dbc`：`0x0C01A5A7` 转向反馈（~101Hz）+ `0x0C02A5A7` 驱动反馈（~50Hz） | `protocol: bus`：`steering_deg = raw*0.1-1575`，`speed_mps = V_speed*0.5/3.6`（倒档取负），档位/油门/运行模式/急停解码 |
| 相机 | 4 路 GMSL `ar0233yuv`，`/dev/video0~3`，1920×1080@30fps UYVY | `source: v4l2` 直采（`v4l2_eof` 时间戳）；内参/畸变写入 `bus_orin.yaml` 与标定快照 |
| 激光雷达 | 5 路速腾 RoboSense：RS80(中) + 4×RSBP(前/后/左/右)，`192.168.193.200~204` → 本机 `192.168.193.102`，MSOP `2200~2204` / DIFOP `3200~3204` | 内置 `driver_ws`（`rslidar_msg` + `rslidar_sdk`，ROS2 Foxy）消费原始 UDP 流，发布 `/rslidar/{middle,front,back,left,right}/rslidar_points`；`config_bus_orin.yaml` 指定 5 路参数 |
| 存储 | eMMC 根分区空间有限（曾 92%） | 代码与 `data_store` 全部放 NVMe `/home/nvidia/work` |

> 实车 ROS2 仅安装 `rmw_fastrtps_cpp`，profile 中 `ros2_rmw: rmw_fastrtps_cpp`。
> IPv4/UDP 缓冲持久化：`/etc/sysctl.d/99-agv-loop-udp.conf`（rmem/wmem default 16MB / max 32MB）。

## 2. 系统卡顿根因与修复

1. **USB WiFi 驱动 rtl8192cu 刷屏**：`wlan0` 原绑定 `rtl8192cu/rtl_usb`，持续刷 `rtl_usb: Pending RX skbuff queue full! (qlen: 64)`，日志洪泛导致 D 状态 kworker、journald 写盘阻塞、CPU0 软中断 90%+，最终 sshd/PAM 会话创建挂死。
   - 修复：`/etc/modprobe.d/blacklist-rtl-usb-wifi.conf` 禁用 `rtl8192cu/rtl_usb/rtl8192c_common/rtlwifi`，改用 **`rtl8xxxu`** 驱动同一 RTL8192CU USB WiFi；`/etc/modules-load.d/rtl8xxxu.conf` 确保开机加载。`wlan0` 自动连接 `ZTE-SYC`，可正常上网（为蒲公英提供外网）。
2. **CAN1 波特率错误**：`/etc/rc.local` 原先将 `can1` 配成 500k，而实车线控总线为 **250k**，导致 CAN1 error-passive，7 分钟产生 869 万次中断、30 亿次 TASKLET 软中断。
   - 修复：`/etc/rc.local` 中 `can1` 改为 `250000`；修正 `LicTruck/one_click_star/can_up.sh` 的 `ip link set down canX` 语法。修复后 `can1` 为 `ERROR-ACTIVE`，无错误计数。
3. **5 路雷达 100Mbps UDP 流量无进程消费**：原状态 5 路雷达数据全部发给 Orin 但无接收端，造成大量 UDP NoPorts 与 NET_RX 软中断。
   - 修复：由内置 `rslidar_sdk` 正式消费 UDP 流；启动脚本不再添加 iptables drop 规则。
4. **eMMC 根分区紧张**：代码与数据全部迁移至 NVMe。

## 3. 传感器布局与标定

- `configs/calibration/bus_orin_calibration.yaml`：4 路相机内参/畸变、5 路雷达外参（`ppc_to_vehicle`、`cpc1_to_ppc(right)`、`cpc2_to_ppc(left)`、`cpc3_to_ppc(back)`、`cpc4_to_ppc(front)`）、车体几何与地图原点。
- 每个 episode 的 `calibration.json` 记录 `cameras`（native/video 内参）、`lidar_rig`、`vehicle_geometry`、`camera_extrinsics`、`extrinsics_notes`、`ins_localization`。
- 相机外参在现有配置中缺失，`camera_extrinsics` 为空。

## 4. 启动 / 停止 / 自启

```bash
cd /home/nvidia/work/agv_data_loop
bash start.sh --profile bus_orin --background --port 8088   # 后台启动（自动拉起内置雷达驱动）
bash start.sh --stop                                        # 停止
```

- 未默认启用 systemd 开机自启（避免与 ROS1 自驾栈抢占雷达 UDP 端口）。如需启用：
  `sudo bash deploy/install_jetson.sh --profile bus_orin --enable-service`
- 双击桌面 `公交车数据采集` 图标可打开 Web 采集界面。
- **注意**：内置 ROS2 `rslidar_sdk` 与 ROS1 `rslidar_sdk` 二选一（UDP `2200~2204` 冲突）；运行 ROS1 `rslidar_sdk` 前先 `bash start.sh --stop`。

## 5. ROS1 全量 rosbag 采集

- 系统已装 ROS1 Noetic，实车 `LicTruck` 工作空间可运行：
  - `roslaunch rslidar_sdk start.launch`（5 路雷达 ROS1 点云）
  - `roslaunch localization gps.launch`（can0 惯导 → `/gps_imu`）
  - `rosrun wirecontrol wirecontrol_sub.py`（can1 底盘反馈 → `/ToControl_msg`、`/Power_msg`、`/State_msg`、`/Break_msg`、`/Engine_msg`、`/Driving_msg`、`/MileMeter_msg`）
  - 4 路相机：`scripts/ros1_camera_pub4.py`（ROS1 V4L2 多相机节点，发布 `/camera0~3/color/image_raw` + `camera_info`；原 ROS1 camera_dev 依赖缺失的 OpenCV 4.5 库且为全局单设备参数）
- 公交车 ROS1 全量包：`/home/nvidia/work/ros_bags/bus_full_20261230_184759.bag`（9.1s，2.6GB，13719 条；含 5 雷达 @~10Hz + 4 相机 @~10Hz + `/gps_imu` @~310Hz + 7 个线控反馈话题 @~151Hz；SHA256 `67e1a59f7996f83452c09f31fdfbb5d66055969902041b7be050e99b18b2fbf2`）。

## 6. 蒲公英（pgyvpn）组网

- 已安装 `pgyvpn 6.17.0.34795`，登录 UID `123824990:002`（昵称 **Bus**），组网 **Qseven_bus_data**：
  - Orin 虚拟 IP：`172.16.1.114`
  - 笔记本虚拟 IP：`172.16.2.197`
- 已设置 `region=mainland`、`autologin=true`；由 WiFi `wlan0`（`rtl8xxxu`）提供外网。
- 已验证拔掉网线后：`ping 172.16.1.114`、`ssh nvidia@172.16.1.114`、`http://172.16.1.114:8088` 均正常。
- 常用命令：`pgycli status`、`pgycli ip`、`pgycli getmbrs`、`pgycli reconnect`。

## 7. 验证记录

- Orin 上自动化测试：`PYTHONPATH=src python3 -m unittest discover -s tests` 全部通过。
- 10 秒实采冒烟测试：`bus_orin` profile，10Hz，103 帧，136MB，`valid_status=VALID`，生成 4 路 `videos/camera0~3.mp4` + `data.zarr` + `raw_can`；5 路雷达录制期间 10Hz 命中。
- 控制台状态：readiness=ready；底盘(线控) 在线、IMU/RTK/localization ~50Hz、相机 4/4、雷达 5/5（待机时按需订阅显示“节能待命”）。
