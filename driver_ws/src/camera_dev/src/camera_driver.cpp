#include "camera_dev/camera_driver.h"
#include "camera_dev/image_rectifier.h"
#include "camera_dev/v4l2_cuda_backend.h"
#include "miivii_sync_timestamp.h"

#include <cmath>
#include <gst/app/gstappsink.h>
#include <gst/base/gstbasesink.h>
#include <gst/gst.h>
#include <gst/video/video.h>

#include <algorithm>
#include <cstring>
#include <cstddef>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace camera_dev
{
namespace
{

void InitGstOnce()
{
  static const bool initialized = []() {
    gst_init(nullptr, nullptr);
    return true;
  }();
  (void)initialized;
}

}  // namespace

CameraDriver::CameraDriver(CameraConfig config)
: config_(std::move(config))
{
  if (config_.backend != "gstreamer") {
    throw std::invalid_argument("CameraDriver without calibration only supports gstreamer");
  }
}

CameraDriver::CameraDriver(
  CameraConfig config,
  const RectifierConfig & rectifier_config)
: config_(std::move(config))
{
  if (config_.backend == "v4l2_cuda") {
    v4l2_cuda_backend_ =
      std::make_unique<V4l2CudaBackend>(config_, rectifier_config);
  } else if (config_.backend != "gstreamer") {
    throw std::invalid_argument("unsupported camera backend: " + config_.backend);
  }
}

CameraDriver::~CameraDriver()
{
  stop();
}

bool CameraDriver::start(std::string * error_message)
{
  if (running_.load()) {
    return true;
  }

  if (!openDevice(error_message)) {
    return false;
  }

  running_.store(true);
  try {
    capture_thread_ = std::thread(&CameraDriver::captureLoop, this);
  } catch (const std::exception & e) {
    running_.store(false);
    closeDevice();
    const std::string message = std::string("failed to start camera capture thread: ") + e.what();
    setLastError(message);
    if (error_message != nullptr) {
      *error_message = message;
    }
    return false;
  }
  return true;
}

void CameraDriver::stop()
{
  running_.store(false);
  frame_cv_.notify_all();
  if (v4l2_cuda_backend_ != nullptr) {
    v4l2_cuda_backend_->requestStop();
  }
  if (capture_thread_.joinable()) {
    capture_thread_.join();
  }
  closeDevice();
}

bool CameraDriver::isRunning() const
{
  return running_.load();
}

bool CameraDriver::isAlive() const
{
  return alive_.load();
}

uint64_t CameraDriver::capturedFrameCount() const
{
  return captured_frame_count_.load(std::memory_order_relaxed);
}

std::string CameraDriver::lastError() const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  return last_error_;
}

const CameraConfig & CameraDriver::config() const
{
  return config_;
}

bool CameraDriver::readFrame(CameraFrame & frame)
{
  if (running_.load()) {
    return getLatestFrame(frame);
  }

  std::string error_message;
  const bool device_closed = v4l2_cuda_backend_ != nullptr ?
    !v4l2_cuda_backend_->isOpen() : gst_pipeline_ == nullptr;
  if (device_closed && !openDevice(&error_message)) {
    return false;
  }

  return pullFrame(frame);
}

bool CameraDriver::getLatestFrame(CameraFrame & frame) const
{
  std::lock_guard<std::mutex> lock(frame_mutex_);
  if (latest_frame_.image.empty()) {
    return false;
  }
  frame = latest_frame_;
  return true;
}

bool CameraDriver::waitForNewFrame(
  uint64_t last_seq,
  CameraFrame & frame,
  std::chrono::milliseconds timeout) const
{
  std::unique_lock<std::mutex> lock(frame_mutex_);
  const bool ready = frame_cv_.wait_for(lock, timeout, [this, last_seq]() {
    return !running_.load() || (!latest_frame_.image.empty() && latest_frame_.seq != last_seq);
  });
  if (!ready || latest_frame_.image.empty() || latest_frame_.seq == last_seq) {
    return false;
  }
  frame = latest_frame_;
  return true;
}

void CameraDriver::captureLoop()
{
  while (running_.load()) {
    CameraFrame frame;
    bool captured = false;
    try {
      captured = pullFrame(frame);
    } catch (const std::exception & e) {
      setLastError(std::string("camera capture failed: ") + e.what());
    } catch (...) {
      setLastError("camera capture failed with an unknown exception");
    }
    if (captured) {
      alive_.store(true);
      clearLastError();

      {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        latest_frame_ = std::move(frame);
      }
      frame_cv_.notify_all();
      captured_frame_count_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }

    alive_.store(false);
    if (running_.load()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}

bool CameraDriver::openDevice(std::string * error_message)
{
  if (v4l2_cuda_backend_ != nullptr) {
    clearLastError();
    if (!v4l2_cuda_backend_->open(error_message)) {
      setLastError(
        error_message != nullptr ? *error_message : "failed to open V4L2 CUDA backend");
      alive_.store(false);
      return false;
    }
    alive_.store(true);
    return true;
  }

  InitGstOnce();
  clearLastError();

  std::lock_guard<std::mutex> lock(device_mutex_);
  if (gst_pipeline_ != nullptr && gst_appsink_ != nullptr) {
    return true;
  }

  if (config_.timestamp_mode == "auto" || config_.timestamp_mode == "miivii_sync_out") {
    detail::MiiviiSyncTimestampProvider::instance().ensureStarted(config_.sync_device);
  }
  const std::string pipeline = buildPipeline();
  std::cout << "[camera_driver] Opening camera pipeline: " << pipeline << std::endl;
  GError * error = nullptr;
  GstElement * pipeline_element = gst_parse_launch(pipeline.c_str(), &error);
  if (error != nullptr) {
    if (error_message != nullptr) {
      *error_message = error->message;
    }
    setLastError(error->message);
    g_error_free(error);
    // 解析错误可能同时返回部分创建的管线。
    if (pipeline_element != nullptr) {
      gst_element_set_state(pipeline_element, GST_STATE_NULL);
      gst_object_unref(pipeline_element);
    }
    return false;
  }

  if (pipeline_element == nullptr) {
    if (error_message != nullptr) {
      *error_message = "gst_parse_launch returned null pipeline";
    }
    setLastError("gst_parse_launch returned null pipeline");
    return false;
  }

  GstElement * appsink = gst_bin_get_by_name(GST_BIN(pipeline_element), "camera_sink");
  if (appsink == nullptr) {
    gst_object_unref(pipeline_element);
    if (error_message != nullptr) {
      *error_message = "failed to get appsink from pipeline";
    }
    setLastError("failed to get appsink from pipeline");
    return false;
  }

  gst_app_sink_set_drop(GST_APP_SINK(appsink), true);
  gst_app_sink_set_max_buffers(GST_APP_SINK(appsink), 1);
  gst_app_sink_set_emit_signals(GST_APP_SINK(appsink), false);
  gst_base_sink_set_sync(GST_BASE_SINK(appsink), false);

  const GstStateChangeReturn ret = gst_element_set_state(pipeline_element, GST_STATE_PLAYING);
  if (ret == GST_STATE_CHANGE_FAILURE) {
    gst_element_set_state(pipeline_element, GST_STATE_NULL);
    gst_object_unref(appsink);
    gst_object_unref(pipeline_element);
    if (error_message != nullptr) {
      *error_message = "failed to set camera pipeline to PLAYING";
    }
    setLastError("failed to set camera pipeline to PLAYING");
    return false;
  }

  gst_pipeline_ = pipeline_element;
  gst_appsink_ = appsink;
  alive_.store(true);
  return true;
}

void CameraDriver::closeDevice()
{
  if (v4l2_cuda_backend_ != nullptr) {
    v4l2_cuda_backend_->close();
    alive_.store(false);
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    latest_frame_ = CameraFrame{};
    return;
  }

  std::lock_guard<std::mutex> lock(device_mutex_);
  GstElement * pipeline = static_cast<GstElement *>(gst_pipeline_);
  GstElement * appsink = static_cast<GstElement *>(gst_appsink_);

  if (pipeline != nullptr) {
    gst_element_set_state(pipeline, GST_STATE_NULL);
  }
  if (appsink != nullptr) {
    gst_object_unref(appsink);
  }
  if (pipeline != nullptr) {
    gst_object_unref(pipeline);
  }

  gst_pipeline_ = nullptr;
  gst_appsink_ = nullptr;
  alive_.store(false);

  std::lock_guard<std::mutex> frame_lock(frame_mutex_);
  latest_frame_ = CameraFrame{};
}

bool CameraDriver::pullFrame(CameraFrame & frame)
{
  if (v4l2_cuda_backend_ != nullptr) {
    std::string error_message;
    if (!v4l2_cuda_backend_->pull(frame, &error_message)) {
      setLastError(error_message);
      return false;
    }
    return true;
  }

  GstElement * appsink = nullptr;
  {
    std::lock_guard<std::mutex> lock(device_mutex_);
    appsink = static_cast<GstElement *>(gst_appsink_);
    if (appsink == nullptr) {
      alive_.store(false);
      return false;
    }
    gst_object_ref(appsink);
  }

  std::unique_ptr<GstSample, decltype(&gst_sample_unref)> sample(
    gst_app_sink_try_pull_sample(
      GST_APP_SINK(appsink),
      static_cast<guint64>(std::max(1, config_.pull_timeout_ms)) * GST_MSECOND),
    gst_sample_unref);
  gst_object_unref(appsink);

  if (!sample) {
    std::string pipeline_error;
    if (pollPipelineError(&pipeline_error)) {
      closeDevice();
    } else {
      setLastError("camera frame timeout");
    }
    return false;
  }

  GstBuffer * buffer = gst_sample_get_buffer(sample.get());
  GstCaps * caps = gst_sample_get_caps(sample.get());
  if (buffer == nullptr || caps == nullptr) {
    setLastError("camera sample missing buffer or caps");
    return false;
  }

  GstVideoInfo info;
  gst_video_info_init(&info);
  if (!gst_video_info_from_caps(&info, caps) ||
    GST_VIDEO_INFO_FORMAT(&info) != GST_VIDEO_FORMAT_BGR)
  {
    setLastError("camera sample must contain packed BGR video");
    return false;
  }

  GstVideoFrame video_frame {};
  if (!gst_video_frame_map(&video_frame, &info, buffer, GST_MAP_READ)) {
    setLastError("failed to map camera video frame");
    return false;
  }
  // 即使 OpenCV 分配抛异常，也先解除映射，再释放 sample。
  std::unique_ptr<GstVideoFrame, decltype(&gst_video_frame_unmap)> mapped_frame(
    &video_frame, gst_video_frame_unmap);
  const int width = GST_VIDEO_FRAME_WIDTH(&video_frame);
  const int height = GST_VIDEO_FRAME_HEIGHT(&video_frame);
  const int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&video_frame, 0);
  const auto * data = static_cast<const unsigned char *>(
    GST_VIDEO_FRAME_PLANE_DATA(&video_frame, 0));
  const size_t row_bytes = static_cast<size_t>(width) * 3;
  const int64_t stride_bytes = stride < 0 ? -static_cast<int64_t>(stride) : stride;
  if (width <= 0 || height <= 0 || data == nullptr ||
    static_cast<uint64_t>(stride_bytes) < row_bytes)
  {
    setLastError("camera sample has invalid BGR dimensions or row stride");
    return false;
  }

  // 每帧独立持有像素内存；下一次取图不会覆盖已经交给发布线程的图像。
  cv::Mat image(height, width, CV_8UC3);
  for (int row = 0; row < height; ++row) {
    std::memcpy(
      image.ptr(row), data + static_cast<std::ptrdiff_t>(row) * stride, row_bytes);
  }

  frame.device_id = config_.device_id;
  frame.seq = ++latest_frame_seq_;
  frame.steady_stamp = std::chrono::steady_clock::now();
  if (config_.timestamp_mode == "auto" || config_.timestamp_mode == "miivii_sync_out") {
    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    const auto sync_res = detail::MiiviiSyncTimestampProvider::instance().resolve(
      config_.sync_device,
      config_.device_id,
      now_ns,
      static_cast<int64_t>(std::llround(config_.sync_min_delay_ms * 1e6)),
      static_cast<int64_t>(std::llround(config_.sync_max_delay_ms * 1e6)),
      static_cast<int64_t>(std::llround(config_.sync_offset_ms * 1e6)),
      config_.source_fps);
    frame.system_stamp = detail::SystemTimeFromNs(sync_res.timestamp_ns);
  } else {
    frame.system_stamp = std::chrono::system_clock::now();
  }
  frame.image = std::move(image);
  frame.rectified = false;
  return true;
}

bool CameraDriver::pollPipelineError(std::string * error_message)
{
  GstElement * pipeline = nullptr;
  {
    std::lock_guard<std::mutex> lock(device_mutex_);
    pipeline = static_cast<GstElement *>(gst_pipeline_);
    if (pipeline == nullptr) {
      return false;
    }
    gst_object_ref(pipeline);
  }

  GstBus * bus = gst_element_get_bus(pipeline);
  gst_object_unref(pipeline);
  if (bus == nullptr) {
    return false;
  }

  GstMessage * message = gst_bus_timed_pop_filtered(
    bus,
    0,
    static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
  gst_object_unref(bus);

  if (message == nullptr) {
    return false;
  }

  std::string parsed_message;
  if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
    GError * error = nullptr;
    gchar * debug = nullptr;
    gst_message_parse_error(message, &error, &debug);
    if (error != nullptr) {
      parsed_message = error->message;
      g_error_free(error);
    } else {
      parsed_message = "camera pipeline reported an unknown GStreamer error";
    }
    if (debug != nullptr) {
      parsed_message += " (";
      parsed_message += debug;
      parsed_message += ")";
      g_free(debug);
    }
  } else {
    parsed_message = "camera pipeline reached EOS";
  }
  gst_message_unref(message);

  setLastError(parsed_message);
  if (error_message != nullptr) {
    *error_message = parsed_message;
  }
  return true;
}

std::string CameraDriver::buildPipeline() const
{
  const int source_fps = std::max(1, config_.source_fps);
  const int convert_fps = std::max(1, std::min(config_.convert_fps, source_fps));

  std::ostringstream pipeline;
  pipeline << "v4l2src device=/dev/video" << config_.device_id << " io-mode=2 ! "
           << "video/x-raw, width=" << config_.width
           << ", height=" << config_.height
           << ", framerate=" << source_fps << "/1"
           << ", format=" << config_.input_format << " ! ";

  if (config_.drop_before_convert) {
    pipeline << "queue leaky=downstream max-size-buffers=2 ! ";
    if (convert_fps < source_fps) {
      pipeline << "videorate drop-only=true ! "
               << "video/x-raw, framerate=" << convert_fps << "/1 ! ";
    }
  } else {
    pipeline << "queue max-size-buffers=2 ! ";
  }

  pipeline << "nvvidconv ! "
           << "video/x-raw, width=" << config_.output_width
           << ", height=" << config_.output_height
           << ", format=BGRx ! "
           << "videoconvert ! "
           << "video/x-raw, format=BGR ! "
           << "appsink name=camera_sink drop=true max-buffers=1 sync=false emit-signals=false";
  return pipeline.str();
}

void CameraDriver::setLastError(const std::string & error_message)
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  last_error_ = error_message;
}

void CameraDriver::clearLastError()
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  last_error_.clear();
}

}  // namespace camera_dev
