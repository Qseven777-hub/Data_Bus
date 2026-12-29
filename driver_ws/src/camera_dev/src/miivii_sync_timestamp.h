#ifndef CAMERA_DEV__MIIVII_SYNC_TIMESTAMP_H_
#define CAMERA_DEV__MIIVII_SYNC_TIMESTAMP_H_

#include <chrono>
#include <cstdint>
#include <string>

namespace camera_dev::detail
{

// 读取 Jetson 时钟源偏移 (/sys/devices/system/clocksource/clocksource0/offset_ns)。
// 非 Jetson 平台或不可读时返回 0。
int64_t ReadClocksourceOffsetNs();

// 采集当前系统时钟快照（REALTIME、MONOTONIC、MONOTONIC_RAW）并计算 V4L2 帧的真实 UTC 到达时间。
int64_t ResolveV4l2TimestampToRealtimeNs(
  int64_t v4l2_ts_ns,
  int64_t clocksource_offset_ns,
  int64_t * now_realtime_ns = nullptr);

struct SyncTimestampResult
{
  bool matched_hardware_pulse = false;
  bool grid_reconstructed = false;
  int64_t timestamp_ns = 0;
  int64_t eof_delay_ns = 0;
};

// 进程内单例：只读监听米文硬件同步脉冲设备（默认 /dev/miivii-sync-out-a），
// 为各路相机采集线程提供精确到曝光触发沿的 UTC 纳秒时间戳。
// 设计说明：
// - 不链接米文闭源库 libmvgmslcam_noopencv.so（实测该库前 7 帧返回 0 且析构时易段错误，且依赖 Boost 共享内存）；
// - 直接以 O_RDONLY 只读监听内核设备节点，零外部库依赖、绝不干扰开机脚本 miivii-gmsl-trigger.service 的触发配置；
// - 进程退出时若硬件触发正常则 <=33ms 优雅 join，若触发已停发则 150ms 后安全 detach 防止卡死。
class MiiviiSyncTimestampProvider
{
public:
  static MiiviiSyncTimestampProvider & instance();

  // 确保指定设备的只读监听线程已启动；设备不存在或不可打开时返回 false。
  bool ensureStarted(const std::string & device_path);

  // 根据帧 EOF 真实 UTC 时间匹配对应硬件触发脉冲。
  // 匹配成功返回 matched_hardware_pulse=true；否则回退为 frame_eof_real_ns + offset_ns。
  SyncTimestampResult resolve(
    const std::string & device_path,
    int device_id,
    int64_t frame_eof_real_ns,
    int64_t min_delay_ns,
    int64_t max_delay_ns,
    int64_t offset_ns,
    int nominal_fps = 0);

private:
  MiiviiSyncTimestampProvider() = default;
  ~MiiviiSyncTimestampProvider();
  MiiviiSyncTimestampProvider(const MiiviiSyncTimestampProvider &) = delete;
  MiiviiSyncTimestampProvider & operator=(const MiiviiSyncTimestampProvider &) = delete;
};

inline std::chrono::system_clock::time_point SystemTimeFromNs(int64_t ns)
{
  return std::chrono::system_clock::time_point(
    std::chrono::duration_cast<std::chrono::system_clock::duration>(
      std::chrono::nanoseconds(ns)));
}

}  // namespace camera_dev::detail

#endif  // CAMERA_DEV__MIIVII_SYNC_TIMESTAMP_H_
