#ifndef CAMERA_DEV__CAMERA_DRIVER_H_
#define CAMERA_DEV__CAMERA_DRIVER_H_

#include <opencv2/core.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace camera_dev
{

struct RectifierConfig;
class V4l2CudaBackend;

struct CameraConfig
{
  int device_id = 0;
  int width = 1920;
  int height = 1080;
  int output_width = 1920;
  int output_height = 1080;
  int source_fps = 30;
  int convert_fps = 10;
  int pull_timeout_ms = 500;
  bool drop_before_convert = true;
  std::string input_format = "UYVY";
  std::string backend = "gstreamer";
  // ROS 图像 header.stamp 打戳模式：
  // - "auto"（默认推荐）：优先匹配米文硬件触发脉冲（精确到曝光起点），触发不可用时自动回退到 "v4l2_dqbuf"
  // - "miivii_sync_out"：与 auto 相同，按米文硬件触发脉冲对齐
  // - "v4l2_dqbuf"：直接使用 Jetson VI 硬件 EOF / DQBUF 时刻的系统时间（消除排队与去畸变延时）
  // - "system_after_process"：历史旧行为，在 VIC+CUDA 去畸变完成后调用 system_clock::now()
  std::string timestamp_mode = "auto";
  // 米文硬件触发时间戳设备节点（只读监听，不修改硬件触发配置）
  std::string sync_device = "/dev/miivii-sync-out-a";
  // 最小帧传输延时阈值（ms）：用于跳过“下一帧已发出的新脉冲”（AR0233 实测到帧约 35ms，默认 15ms 安全居中）
  double sync_min_delay_ms = 15.0;
  // 最大帧传输延时阈值（ms）：超过该值认为历史脉冲已过期，不再匹配
  double sync_max_delay_ms = 120.0;
  // 时间戳微调偏置（ms）：默认 0.0 对齐硬件触发上升沿，可根据曝光时间中点或外参标定结果微调
  double sync_offset_ms = 0.0;
};

struct CameraFrame
{
  int device_id = 0;
  uint64_t seq = 0;
  cv::Mat image;
  bool rectified = false;
  std::chrono::steady_clock::time_point steady_stamp;
  std::chrono::system_clock::time_point system_stamp;
};

class CameraDriver
{
public:
  explicit CameraDriver(CameraConfig config);
  CameraDriver(CameraConfig config, const RectifierConfig & rectifier_config);
  ~CameraDriver();

  CameraDriver(const CameraDriver &) = delete;
  CameraDriver & operator=(const CameraDriver &) = delete;

  bool start(std::string * error_message = nullptr);
  void stop();

  bool isRunning() const;
  bool isAlive() const;
  // 已成功写入本相机最新帧缓存的累计帧数，重连时不清零。
  uint64_t capturedFrameCount() const;
  std::string lastError() const;
  const CameraConfig & config() const;

  bool readFrame(CameraFrame & frame);
  bool getLatestFrame(CameraFrame & frame) const;
  bool waitForNewFrame(
    uint64_t last_seq,
    CameraFrame & frame,
    std::chrono::milliseconds timeout) const;

private:
  void captureLoop();
  bool openDevice(std::string * error_message);
  void closeDevice();
  bool pullFrame(CameraFrame & frame);
  bool pollPipelineError(std::string * error_message);
  std::string buildPipeline() const;
  void setLastError(const std::string & error_message);
  void clearLastError();

  CameraConfig config_;
  std::atomic<bool> running_{false};
  std::atomic<bool> alive_{false};
  std::thread capture_thread_;

  mutable std::mutex frame_mutex_;
  mutable std::condition_variable frame_cv_;
  CameraFrame latest_frame_;
  uint64_t latest_frame_seq_{0};
  std::atomic<uint64_t> captured_frame_count_{0};

  mutable std::mutex device_mutex_;
  void * gst_pipeline_{nullptr};
  void * gst_appsink_{nullptr};
  std::unique_ptr<V4l2CudaBackend> v4l2_cuda_backend_;

  mutable std::mutex error_mutex_;
  std::string last_error_;
};

}  // namespace camera_dev

#endif  // CAMERA_DEV__CAMERA_DRIVER_H_
