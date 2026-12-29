#include "miivii_sync_timestamp.h"
#include "capture_utils.h"

#include <fcntl.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace camera_dev::detail
{
namespace
{

int64_t ReadClockNs(clockid_t clock_id)
{
  timespec ts {};
  if (clock_gettime(clock_id, &ts) != 0) {
    return 0;
  }
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

struct DeviceReader
{
  std::string device_path;
  int fd = -1;
  std::atomic<bool> stop{false};
  std::atomic<bool> exited{false};
  std::mutex matcher_mutex;
  SyncPulseMatcher matcher;
  std::thread reader_thread;

  explicit DeviceReader(std::string path)
  : device_path(std::move(path))
  {
  }

  bool start()
  {
    fd = ::open(device_path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
      return false;
    }
    reader_thread = std::thread(&DeviceReader::run, this);
    return true;
  }

  void shutdown()
  {
    stop.store(true, std::memory_order_relaxed);
    if (!reader_thread.joinable()) {
      if (fd >= 0) {
        ::close(fd);
        fd = -1;
      }
      return;
    }
    // 30Hz 正常触发时 read() 最多 33ms 返回；等待最多 150ms 后平滑 join。
    // 若硬件触发器完全停发导致驱动阻塞，进程退出时 detach 避免卡死。
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
    while (!exited.load(std::memory_order_acquire) &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (exited.load(std::memory_order_acquire)) {
      reader_thread.join();
      if (fd >= 0) {
        ::close(fd);
        fd = -1;
      }
    } else {
      reader_thread.detach();
    }
  }

  void run()
  {
    uint8_t buffer[64] {};
    while (!stop.load(std::memory_order_relaxed)) {
      const ssize_t n = ::read(fd, buffer, sizeof(buffer));
      if (n <= 0) {
        if (n < 0 && errno == EINTR) {
          continue;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      uint8_t mask = 0;
      uint64_t pulse_ns = 0;
      if (ParseMiiviiSyncOutAPacket(buffer, static_cast<size_t>(n), &mask, &pulse_ns)) {
        std::lock_guard<std::mutex> lock(matcher_mutex);
        matcher.push(mask, static_cast<int64_t>(pulse_ns));
      }
    }
    exited.store(true, std::memory_order_release);
  }
};

struct ProviderState
{
  std::mutex mutex;
  std::map<std::string, std::unique_ptr<DeviceReader>> readers;

  ~ProviderState()
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (auto & entry : readers) {
      if (entry.second) {
        entry.second->shutdown();
      }
    }
    readers.clear();
  }
};

ProviderState & GetProviderState()
{
  static ProviderState state;
  return state;
}

}  // namespace

int64_t ReadClocksourceOffsetNs()
{
  std::ifstream file("/sys/devices/system/clocksource/clocksource0/offset_ns");
  int64_t offset_ns = 0;
  if (file >> offset_ns) {
    return offset_ns;
  }
  return 0;
}

int64_t ResolveV4l2TimestampToRealtimeNs(
  int64_t v4l2_ts_ns,
  int64_t clocksource_offset_ns,
  int64_t * now_realtime_ns)
{
  const int64_t mono_raw_ns = ReadClockNs(CLOCK_MONOTONIC_RAW);
  const int64_t mono_ns = ReadClockNs(CLOCK_MONOTONIC);
  const int64_t real_ns = ReadClockNs(CLOCK_REALTIME);
  if (now_realtime_ns != nullptr) {
    *now_realtime_ns = real_ns;
  }
  return ResolveV4l2FrameRealtimeNs(
    v4l2_ts_ns, clocksource_offset_ns, mono_raw_ns, mono_ns, real_ns);
}

MiiviiSyncTimestampProvider & MiiviiSyncTimestampProvider::instance()
{
  static MiiviiSyncTimestampProvider provider;
  return provider;
}

MiiviiSyncTimestampProvider::~MiiviiSyncTimestampProvider() = default;

bool MiiviiSyncTimestampProvider::ensureStarted(const std::string & device_path)
{
  if (device_path.empty()) {
    return false;
  }
  auto & state = GetProviderState();
  std::lock_guard<std::mutex> lock(state.mutex);
  auto it = state.readers.find(device_path);
  if (it != state.readers.end()) {
    return it->second != nullptr;
  }
  auto reader = std::make_unique<DeviceReader>(device_path);
  if (!reader->start()) {
    std::clog << "[camera_dev] hardware sync device unavailable (" << device_path
              << "): " << std::strerror(errno)
              << "; falling back to V4L2/DQBUF timestamp" << std::endl;
    state.readers.emplace(device_path, nullptr);
    return false;
  }
  std::clog << "[camera_dev] started read-only hardware sync timestamp monitor on "
            << device_path << std::endl;
  state.readers.emplace(device_path, std::move(reader));
  return true;
}

SyncTimestampResult MiiviiSyncTimestampProvider::resolve(
  const std::string & device_path,
  int device_id,
  int64_t frame_eof_real_ns,
  int64_t min_delay_ns,
  int64_t max_delay_ns,
  int64_t offset_ns,
  int nominal_fps)
{
  SyncTimestampResult result;
  result.timestamp_ns = frame_eof_real_ns + offset_ns;
  result.eof_delay_ns = 0;

  auto & state = GetProviderState();
  DeviceReader * reader = nullptr;
  {
    std::lock_guard<std::mutex> lock(state.mutex);
    auto it = state.readers.find(device_path);
    if (it != state.readers.end()) {
      reader = it->second.get();
    }
  }
  if (reader == nullptr) {
    return result;
  }

  int64_t matched_ns = 0;
  bool reconstructed = false;
  bool matched = false;
  {
    std::lock_guard<std::mutex> lock(reader->matcher_mutex);
    matched = reader->matcher.match(
      device_id, frame_eof_real_ns, min_delay_ns, max_delay_ns,
      &matched_ns, nominal_fps, &reconstructed);
  }
  if (matched) {
    result.matched_hardware_pulse = true;
    result.grid_reconstructed = reconstructed;
    result.eof_delay_ns = frame_eof_real_ns - matched_ns;
    result.timestamp_ns = matched_ns + offset_ns;
  }
  return result;
}

}  // namespace camera_dev::detail
