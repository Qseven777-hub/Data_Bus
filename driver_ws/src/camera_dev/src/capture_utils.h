#ifndef CAMERA_DEV__CAPTURE_UTILS_H_
#define CAMERA_DEV__CAPTURE_UTILS_H_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace camera_dev::detail
{

// 采集帧率用分数表示，兼容 30000/1001 等非整数帧率。
class CaptureRateLimiter
{
public:
  using Clock = std::chrono::steady_clock;

  void configure(uint32_t fps_numerator, uint32_t fps_denominator, int target_fps)
  {
    source_numerator_ = fps_numerator;
    source_denominator_ = fps_denominator;
    target_fps_ = std::max(1, target_fps);
    reset();
  }

  void reset()
  {
    accumulator_ = 0;
    fallback_started_ = false;
    has_last_slot_ = false;
    last_slot_idx_ = 0;
  }

  bool hasNegotiatedRate() const
  {
    return source_numerator_ > 0 && source_denominator_ > 0;
  }

  bool shouldConvert(Clock::time_point now)
  {
    if (hasNegotiatedRate()) {
      const uint64_t increment = static_cast<uint64_t>(target_fps_) * source_denominator_;
      if (increment >= source_numerator_) {
        return true;
      }
      accumulator_ += increment;
      if (accumulator_ < source_numerator_) {
        return false;
      }
      accumulator_ -= source_numerator_;
      return true;
    }

    // 无法取得实际采集帧率时，按到帧的单调时间限频。
    if (fallback_started_ && now < next_conversion_) {
      return false;
    }
    fallback_started_ = true;
    next_conversion_ = now + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / target_fps_));
    return true;
  }

  // 按 UTC 绝对时间槽位锚定抽帧（如 5Hz 严格锁定 .000/.200/.400/.600/.800 s）：
  // 消除多路相机因启动先后、V4L2 掉帧或单调时钟累加漂移导致的跨槽错位。
  bool shouldConvertAligned(int64_t frame_stamp_ns, int nominal_source_fps = 0)
  {
    if (frame_stamp_ns <= 0) {
      return true;
    }
    const double eff_source_fps = hasNegotiatedRate()
      ? (static_cast<double>(source_numerator_) / static_cast<double>(source_denominator_))
      : static_cast<double>(nominal_source_fps);
    if (eff_source_fps > 0.0 && static_cast<double>(target_fps_) >= eff_source_fps - 1e-6) {
      return true;
    }

    constexpr int64_t kNsPerSec = 1000000000LL;
    const __int128 slot_idx_128 =
      (static_cast<__int128>(frame_stamp_ns) * target_fps_ + kNsPerSec / 2) / kNsPerSec;
    const int64_t slot_idx = static_cast<int64_t>(slot_idx_128);
    const int64_t slot_center_ns = static_cast<int64_t>(
      (slot_idx_128 * kNsPerSec + target_fps_ / 2) / target_fps_);

    // 系统时间回跳超过 1 秒时重置槽位状态，防止永久拒帧
    if (has_last_slot_ && slot_idx < last_slot_idx_ - static_cast<int64_t>(target_fps_)) {
      has_last_slot_ = false;
    }
    if (has_last_slot_ && slot_idx <= last_slot_idx_) {
      return false;
    }

    // 当已知源帧率时，跳过明显早于槽位中心的帧（留出半帧容差），
    // 例如 30Hz 源下 -33.3ms 帧会被跳过，精确命中 0ms 槽位帧；
    // 若 0ms 槽位帧偶发丢失，则允许 +33.3ms 帧作为本槽兜底并下一槽自动重锁。
    if (eff_source_fps > 0.0) {
      const int64_t half_source_period_ns = static_cast<int64_t>(
        std::llround(500000000.0 / eff_source_fps));
      if (frame_stamp_ns - slot_center_ns < -half_source_period_ns) {
        return false;
      }
    }

    has_last_slot_ = true;
    last_slot_idx_ = slot_idx;
    return true;
  }

private:
  uint32_t source_numerator_ = 0;
  uint32_t source_denominator_ = 0;
  int target_fps_ = 1;
  uint64_t accumulator_ = 0;
  bool fallback_started_ = false;
  bool has_last_slot_ = false;
  int64_t last_slot_idx_ = 0;
  Clock::time_point next_conversion_;
};

// 四种 packed YUV422 格式均为每像素 2 字节。末行允许没有尾部填充。
struct CaptureLayout
{
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t bytes_per_line = 0;
  uint32_t buffer_size = 0;

  uint64_t minimumPayloadBytes() const
  {
    if (height == 0) {
      return 0;
    }
    return static_cast<uint64_t>(bytes_per_line) * (height - 1) +
      static_cast<uint64_t>(width) * 2;
  }

  bool isValidFormat() const
  {
    return width > 0 && height > 0 && width % 2 == 0 &&
      bytes_per_line >= static_cast<uint64_t>(width) * 2 &&
      buffer_size >= minimumPayloadBytes();
  }

  bool matchesSurface(uint32_t pitch, uint32_t data_size) const
  {
    return isValidFormat() && pitch == bytes_per_line && data_size >= buffer_size;
  }

  bool isValidPayload(uint32_t bytes_used) const
  {
    return isValidFormat() && bytes_used >= minimumPayloadBytes() && bytes_used <= buffer_size;
  }
};

// 解析米文 /dev/miivii-sync-out-a 硬件触发脉冲数据包（实车 APEX AD10 抓包验证）：
// 字节布局：
//   [0]     = 0xFE 帧头（STX）
//   [1]     = 0x02 同步输出通道标识（sync_out_a）
//   [2]     = 相机触发位掩码（bit i 为 1 表示本次脉冲触发了 /dev/video{i}，0xFF 表示 8 路全触发）
//   [3..5]  = 保留字节（0x00）
//   [6..13] = 8 字节小端无符号整型，R5 硬件记录的本次脉冲 UTC 纳秒时间戳（已随域控 GPS+PPS 对齐）
//   [14]    = 校验字节，等于前 14 字节 [0..13] 逐字节异或（XOR）
inline bool ParseMiiviiSyncOutAPacket(
  const uint8_t * data,
  size_t size,
  uint8_t * camera_mask,
  uint64_t * timestamp_ns)
{
  if (data == nullptr || size < 15 || data[0] != 0xFE || data[1] != 0x02) {
    return false;
  }
  uint8_t checksum = 0;
  for (size_t i = 0; i < 14; ++i) {
    checksum ^= data[i];
  }
  if (checksum != data[14]) {
    return false;
  }
  uint64_t ts = 0;
  for (size_t i = 0; i < 8; ++i) {
    ts |= static_cast<uint64_t>(data[6 + i]) << (i * 8);
  }
  if (ts < 1000000000ULL) {
    return false;
  }
  if (camera_mask != nullptr) {
    *camera_mask = data[2];
  }
  if (timestamp_ns != nullptr) {
    *timestamp_ns = ts;
  }
  return true;
}

// 将内核 V4L2 buffer.timestamp 换算为精确的 CLOCK_REALTIME（UTC 纳秒）帧到达时间：
// 为什么要做这个换算？
// - 在 Jetson Orin (L4T 35.x) 上，tegra-capture-vi 写入的 v4l2_buffer.timestamp 是硬件收到整帧(EOF)的时刻，
//   但它基于 Tegra TSC 计数器，数值等于 CLOCK_MONOTONIC_RAW + /sys/devices/system/clocksource/clocksource0/offset_ns
//   （实测比 Linux CLOCK_MONOTONIC 快约 14.9 秒，不能直接当 UTC 用）。
// - 减去 offset_ns 后即可得到与 CLOCK_MONOTONIC_RAW 的极小差值（正常仅 ~0.17ms），再映射到当前 CLOCK_REALTIME，
//   即使采集线程偶发被 CPU 调度延迟几毫秒，也能精确还原硬件收帧(EOF)的真实微秒时刻。
// - 若运行在普通 PC/非 Jetson 平台，则依次兼容标准 CLOCK_MONOTONIC、CLOCK_REALTIME，最后安全回退到 DQBUF 时刻。
inline int64_t ResolveV4l2FrameRealtimeNs(
  int64_t v4l2_ts_ns,
  int64_t clocksource_offset_ns,
  int64_t mono_raw_ns,
  int64_t mono_ns,
  int64_t real_ns)
{
  constexpr int64_t kMaxValidSkewNs = 500000000LL;  // 500 ms
  if (v4l2_ts_ns > 0) {
    if (clocksource_offset_ns > 0 && mono_raw_ns > 0) {
      const int64_t vi_raw_ns = v4l2_ts_ns - clocksource_offset_ns;
      const int64_t delta = mono_raw_ns - vi_raw_ns;
      if (std::llabs(delta) <= kMaxValidSkewNs) {
        return real_ns - delta;
      }
    }
    if (mono_ns > 0) {
      const int64_t delta = mono_ns - v4l2_ts_ns;
      if (std::llabs(delta) <= kMaxValidSkewNs) {
        return real_ns - delta;
      }
    }
    if (std::llabs(real_ns - v4l2_ts_ns) <= kMaxValidSkewNs) {
      return v4l2_ts_ns;
    }
  }
  return real_ns;
}

// 环形脉冲缓存与触发沿匹配器（支持多相机同帧零偏差 + 抗系统服务共享 FIFO 抢包）：
// 核心原理（以 30Hz 触发、周期 T=33.33ms、AR0233 到帧延时 ~35.15ms 为例）：
// 1) 为什么需要 min_delay_ns（默认 15ms）？
//    因为传感器曝光+读出+ISP+传输耗时 ~35.15ms > 1 个帧周期(33.33ms)，当第 k 帧图像到达 Jetson 时，
//    第 k+1 帧的触发脉冲其实已经提前 ~1.8ms 发出了。如果盲目找“最近脉冲”就会误匹配到 k+1 帧。
//    跳过小于 min_delay_ns(15ms) 的脉冲，就能稳妥避开 k+1 帧，精准命中触发本帧的第 k 个脉冲。
// 2) 为什么要做“单帧窗口直接命中 + 锚点网格重建”？
//    实测老域控上米文后台服务 GmslServer 也打开了 /dev/miivii-sync-out-a（内核为单消费者 FIFO），
//    偶尔会抢走个别脉冲包。若直接窗口 [min_delay, min_delay+T] 未命中，说明脉冲 k 被抢走；
//    由于 R5 硬件触发时钟由 GPS+PPS 锁相（周期抖动 < 1us），用最近有效脉冲锚点 + 实测精确周期 T
//    即可把被抢走的脉冲 k 精确还原到 2~3 微秒内，既不会错配成上一帧(k-1)，也不会突然跳变 +35ms 回退。
// 3) 多相机一致性：前/左/右三路相机共用同一个锚点和周期，同一瞬间曝光的三帧必命中同一个纳秒时间戳。
// 4) 安全兜底：如果超过 2 秒没收到任何硬件脉冲（说明硬件触发被关闭），立即停止推算并返回 false 自动回退。
class SyncPulseMatcher
{
public:
  static constexpr size_t kCapacity = 64;
  static constexpr int64_t kMaxAnchorAgeNs = 2000000000LL;  // 2.0 s

  struct Entry
  {
    uint8_t mask = 0;
    int64_t pulse_ns = 0;
  };

  void push(uint8_t mask, int64_t pulse_ns)
  {
    if (pulse_ns <= 0) {
      return;
    }
    if (count_ > 0) {
      const Entry & prev = buffer_[(head_ + kCapacity - 1) % kCapacity];
      const int64_t dt = pulse_ns - prev.pulse_ns;
      if (dt > 1000000LL && dt < 1000000000LL) {
        if (observed_min_dt_ns_ == 0 || dt < observed_min_dt_ns_) {
          observed_min_dt_ns_ = dt;
        }
        // 更新精确周期估计（容许 dt 为 1..16 倍基本周期，应对共享 FIFO 丢包）
        const int64_t base = estimated_period_ns_ > 0 ? estimated_period_ns_ : observed_min_dt_ns_;
        if (base > 0) {
          const int64_t mult = (dt + base / 2) / base;
          if (mult >= 1 && mult <= 16) {
            const int64_t candidate = dt / mult;
            const int64_t diff = std::llabs(candidate - base);
            if (diff * 50 <= base) {  // <= 2% 偏差内认为属于同一周期网格
              if (estimated_period_ns_ == 0) {
                estimated_period_ns_ = candidate;
              } else {
                estimated_period_ns_ = (estimated_period_ns_ * 7 + candidate) / 8;
              }
            } else if (dt < base && mult == 1) {
              // 发现更短的真实基频（例如之前连续丢包导致初始估计偏大一倍）
              estimated_period_ns_ = dt;
            }
          }
        }
      }
    }
    buffer_[head_] = Entry{mask, pulse_ns};
    head_ = (head_ + 1) % kCapacity;
    if (count_ < kCapacity) {
      ++count_;
    }
  }

  int64_t estimatedPeriodNs(int nominal_fps = 0) const
  {
    if (estimated_period_ns_ > 0) {
      // 若提供标称 fps 且实测最小间隔接近标称周期的整数倍（如连续丢偶数包），校正为标称周期
      if (nominal_fps > 0) {
        const int64_t nom = 1000000000LL / nominal_fps;
        const int64_t mult = (estimated_period_ns_ + nom / 2) / nom;
        if (mult >= 2 && mult <= 8 &&
          std::llabs(estimated_period_ns_ - mult * nom) * 50 <= mult * nom)
        {
          return estimated_period_ns_ / mult;
        }
      }
      return estimated_period_ns_;
    }
    if (observed_min_dt_ns_ > 0) {
      return observed_min_dt_ns_;
    }
    return nominal_fps > 0 ? (1000000000LL / nominal_fps) : 0;
  }

  bool match(
    int device_id,
    int64_t frame_eof_ns,
    int64_t min_delay_ns,
    int64_t max_delay_ns,
    int64_t * matched_ns,
    int nominal_fps = 0,
    bool * reconstructed = nullptr) const
  {
    if (reconstructed != nullptr) {
      *reconstructed = false;
    }
    if (count_ == 0 || max_delay_ns < min_delay_ns) {
      return false;
    }
    const uint8_t bit = (device_id >= 0 && device_id < 8)
      ? static_cast<uint8_t>(1u << device_id)
      : static_cast<uint8_t>(0xFFu);

    const int64_t period_ns = estimatedPeriodNs(nominal_fps);
    // 单帧直接命中窗口上限：不超过 min_delay + period（防止抢包时误命中上一帧 k-1）
    const int64_t direct_max_ns = (period_ns > 0)
      ? std::min(max_delay_ns, min_delay_ns + period_ns)
      : max_delay_ns;

    int64_t anchor_ns = 0;
    for (size_t i = 0; i < count_; ++i) {
      const size_t idx = (head_ + kCapacity - 1 - i) % kCapacity;
      const Entry & e = buffer_[idx];
      if ((e.mask & bit) == 0) {
        continue;
      }
      if (anchor_ns == 0) {
        anchor_ns = e.pulse_ns;
      }
      const int64_t delay = frame_eof_ns - e.pulse_ns;
      if (delay < min_delay_ns) {
        continue;
      }
      if (delay <= direct_max_ns) {
        if (matched_ns != nullptr) {
          *matched_ns = e.pulse_ns;
        }
        return true;
      }
      break;
    }

    // 直接窗口未命中（常见于共享 FIFO 被 GmslServer 抢走单个脉冲）：
    // 若最近锚点仍新鲜（<= kMaxAnchorAgeNs）且已知精确周期，按硬件触发网格重建触发沿。
    if (anchor_ns > 0 && period_ns > 0 &&
      std::llabs(frame_eof_ns - anchor_ns) <= kMaxAnchorAgeNs)
    {
      const int64_t target_max = frame_eof_ns - min_delay_ns;
      // 向下取整步数 m，使 anchor_ns + m * period_ns <= target_max 且距离最近
      const int64_t diff = target_max - anchor_ns;
      int64_t steps = diff / period_ns;
      if (diff < 0 && (diff % period_ns) != 0) {
        --steps;
      }
      const int64_t grid_ns = anchor_ns + steps * period_ns;
      const int64_t delay = frame_eof_ns - grid_ns;
      if (delay >= min_delay_ns && delay <= max_delay_ns) {
        if (matched_ns != nullptr) {
          *matched_ns = grid_ns;
        }
        if (reconstructed != nullptr) {
          *reconstructed = true;
        }
        return true;
      }
    }
    return false;
  }

  size_t size() const { return count_; }

private:
  std::array<Entry, kCapacity> buffer_{};
  size_t head_ = 0;
  size_t count_ = 0;
  int64_t observed_min_dt_ns_ = 0;
  int64_t estimated_period_ns_ = 0;
};

}  // namespace camera_dev::detail

#endif  // CAMERA_DEV__CAPTURE_UTILS_H_
