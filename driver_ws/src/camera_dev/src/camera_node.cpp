#include "camera_dev/camera_node.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <std_msgs/msg/header.hpp>

#include <algorithm>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <thread>

namespace camera_dev
{
namespace
{

constexpr auto kReconnectGracePeriod = std::chrono::seconds(3);
constexpr auto kFrameWatchdogTimeout = std::chrono::seconds(5);
constexpr int kMaxReadFailures = 3;
constexpr auto kStatisticsPeriod = std::chrono::seconds(5);

void FillCameraInfo(
  sensor_msgs::msg::CameraInfo & camera_info_msg,
  const ImageRectifier & rectifier,
  const CameraPipelineConfig & config)
{
  const RectifierConfig & rectifier_config = config.rectifier_config;
  // 内参对应实际发布的图像尺寸。
  const double publish_scale_x = static_cast<double>(config.publish_width) /
    static_cast<double>(rectifier_config.target_width);
  const double publish_scale_y = static_cast<double>(config.publish_height) /
    static_cast<double>(rectifier_config.target_height);
  cv::Mat scaled_camera_matrix = rectifier.cameraMatrix().clone();
  scaled_camera_matrix.at<double>(0, 0) *= publish_scale_x;
  scaled_camera_matrix.at<double>(0, 2) *= publish_scale_x;
  scaled_camera_matrix.at<double>(1, 1) *= publish_scale_y;
  scaled_camera_matrix.at<double>(1, 2) *= publish_scale_y;

  camera_info_msg.header.frame_id = config.frame_id;
  camera_info_msg.height = static_cast<uint32_t>(config.publish_height);
  camera_info_msg.width = static_cast<uint32_t>(config.publish_width);
  camera_info_msg.distortion_model = "plumb_bob";
  camera_info_msg.d = {
    rectifier_config.k1,
    rectifier_config.k2,
    rectifier_config.p1,
    rectifier_config.p2,
    rectifier_config.k3};
  camera_info_msg.k = {
    scaled_camera_matrix.at<double>(0, 0), 0.0, scaled_camera_matrix.at<double>(0, 2),
    0.0, scaled_camera_matrix.at<double>(1, 1), scaled_camera_matrix.at<double>(1, 2),
    0.0, 0.0, 1.0};
  camera_info_msg.r = {
    1.0, 0.0, 0.0,
    0.0, 1.0, 0.0,
    0.0, 0.0, 1.0};
  camera_info_msg.p = {
    scaled_camera_matrix.at<double>(0, 0), 0.0, scaled_camera_matrix.at<double>(0, 2), 0.0,
    0.0, scaled_camera_matrix.at<double>(1, 1), scaled_camera_matrix.at<double>(1, 2), 0.0,
    0.0, 0.0, 1.0, 0.0};
}

}  // namespace

CameraNode::CameraNode(rclcpp::Node::SharedPtr node)
: node_(std::move(node)),
  is_running_(false)
{
  Init();
}

CameraNode::~CameraNode()
{
  StopQuery();
  if (camera_manager_) {
    camera_manager_->stop();
  }
}

void CameraNode::Init()
{
  std::string default_config_file;
  try {
    default_config_file = ament_index_cpp::get_package_share_directory("camera_dev") +
      "/config/camera_dev_params_3cam.yaml";
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Failed to get package share directory for camera_dev, fallback to relative config path: %s",
      e.what());
    default_config_file = "config/camera_dev_params_3cam.yaml";
  }

  node_->declare_parameter<std::string>("config_file", default_config_file);
  const std::string config_file = node_->get_parameter("config_file").as_string();
  RCLCPP_INFO(node_->get_logger(), "[Init] config yaml path: %s", config_file.c_str());

  camera_manager_ = std::make_unique<CameraManager>(config_file);
  const auto & configs = camera_manager_->configs();
  rclcpp::QoS image_qos(rclcpp::KeepLast(1));
  image_qos.reliable();
  cameras_.reserve(configs.size());

  for (const auto & config : configs) {
    auto camera = std::make_unique<CameraRuntime>();
    camera->name = config.name;
    camera->frame_id = config.frame_id;
    camera->camera_id = config.driver_config.device_id;
    camera->algorithm_hz = config.algorithm_hz;
    camera->debug_mode = config.debug_mode;
    camera->event_driven_publish =
      (config.driver_config.backend == "v4l2_cuda" && config.driver_config.drop_before_convert);
    camera->publish_width = config.publish_width;
    camera->publish_height = config.publish_height;

    const ImageRectifier * rectifier = camera_manager_->rectifier(camera->camera_id);
    if (rectifier == nullptr) {
      throw std::runtime_error("camera rectifier missing for id " + std::to_string(camera->camera_id));
    }
    FillCameraInfo(camera->camera_info_msg, *rectifier, config);

    camera->image_pub = node_->create_publisher<sensor_msgs::msg::Image>(
      config.rgb_image_topic,
      image_qos);
    camera->camera_info_pub = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
      config.camera_info_topic,
      image_qos);

    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] configured /dev/video%d, backend=%s, topic=%s, frame_id=%s",
      camera->name.c_str(),
      camera->camera_id,
      config.driver_config.backend.c_str(),
      config.rgb_image_topic.c_str(),
      camera->frame_id.c_str());

    cameras_.push_back(std::move(camera));
  }

  std::vector<std::string> error_messages;
  camera_manager_->start(&error_messages);
  for (size_t i = 0; i < cameras_.size(); ++i) {
    const auto now = std::chrono::steady_clock::now();
    cameras_[i]->last_success_time = now;
    cameras_[i]->reconnect_grace_until = now + kReconnectGracePeriod;
    cameras_[i]->statistics_since = now;
    cameras_[i]->last_captured_count = camera_manager_->capturedFrameCount(cameras_[i]->camera_id);
    // 打开设备后仍要等待首帧，不能直接标记为恢复。
    if (!camera_manager_->isAlive(cameras_[i]->camera_id)) {
      cameras_[i]->state = CameraState::Disconnected;
      const std::string error = i < error_messages.size() && !error_messages[i].empty() ?
        error_messages[i] : "unknown error";
      RCLCPP_ERROR(
        node_->get_logger(),
        "[%s] Failed to start /dev/video%d: %s",
        cameras_[i]->name.c_str(),
        cameras_[i]->camera_id,
        error.c_str());
    }
  }

  StartQuery();
}

void CameraNode::StartQuery()
{
  if (is_running_.exchange(true)) {
    return;
  }
  try {
    for (auto & camera : cameras_) {
      camera->publish_thread = std::thread(&CameraNode::QueryCamera, this, std::ref(*camera));
    }
  } catch (...) {
    // 构造期间创建线程失败也要回收已经启动的线程。
    StopQuery();
    throw;
  }
}

void CameraNode::StopQuery()
{
  is_running_.store(false);
  for (auto & camera : cameras_) {
    if (camera->publish_thread.joinable()) {
      camera->publish_thread.join();
    }
  }
  // 所有发布线程退出后不会再提交任务，再等待重连，最后关闭 CameraManager。
  for (auto & camera : cameras_) {
    if (camera->reconnect_task.valid()) {
      camera->reconnect_task.get();
    }
  }
}

void CameraNode::QueryCamera(CameraRuntime & camera)
{
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / camera.algorithm_hz));
  auto next_cycle = std::chrono::steady_clock::now();
  while (rclcpp::ok() && is_running_.load()) {
    CameraFrame prefetched;
    const CameraFrame * prefetched_ptr = nullptr;
    if (camera.event_driven_publish) {
      if (camera.reconnect_task.valid()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      } else if (camera_manager_->waitForNewFrame(
          camera.camera_id,
          camera.last_published_seq,
          prefetched,
          std::chrono::milliseconds(100)))
      {
        prefetched_ptr = &prefetched;
      }
    }
    const auto started = std::chrono::steady_clock::now();
    try {
      QueryCameraOnce(camera, prefetched_ptr);
    } catch (const std::exception & e) {
      camera.state = CameraState::Disconnected;
      if (++camera.frame_read_fail_count % 10 == 1) {
        RCLCPP_ERROR(
          node_->get_logger(), "[%s] Camera processing/publishing failed: %s",
          camera.name.c_str(), e.what());
      }
    } catch (...) {
      camera.state = CameraState::Disconnected;
      if (++camera.frame_read_fail_count % 10 == 1) {
        RCLCPP_ERROR(
          node_->get_logger(), "[%s] Camera processing/publishing failed with an unknown exception",
          camera.name.c_str());
      }
    }
    // 异常同样经过健康检查，不能跳过故障计数和无新帧看门狗。
    CheckCameraHealth(camera);
    ReportCameraStatus(camera);
    if (camera.debug_mode) {
      const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
      RCLCPP_INFO(
        node_->get_logger(), "[%s] camera publish loop: %.1f ms", camera.name.c_str(), elapsed_ms);
    }
    if (!camera.event_driven_publish) {
      next_cycle += period;
      const auto now = std::chrono::steady_clock::now();
      if (next_cycle < now) {
        next_cycle = now;  // 处理超时时不追赶积压的发布周期。
      }
      std::this_thread::sleep_until(next_cycle);
    }
  }
}

void CameraNode::CheckCameraHealth(CameraRuntime & camera)
{
  if (camera.reconnect_task.valid() || !is_running_.load() || !rclcpp::ok()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now < camera.reconnect_grace_until) {
    return;
  }
  if (now - camera.last_success_time >= kFrameWatchdogTimeout) {
    camera.state = CameraState::Disconnected;
    RequestReconnect(camera, "Camera watchdog: no new frame for 5 seconds, scheduling reconnect.");
  } else if (camera.frame_read_fail_count >= kMaxReadFailures) {
    RequestReconnect(camera, "Camera read/processing failed repeatedly, scheduling reconnect.");
  }
}

void CameraNode::ReportCameraStatus(CameraRuntime & camera)
{
  const auto now = std::chrono::steady_clock::now();
  if (now - camera.statistics_since < kStatisticsPeriod) {
    return;
  }
  const double elapsed = std::chrono::duration<double>(now - camera.statistics_since).count();
  const uint64_t captured = camera_manager_->capturedFrameCount(camera.camera_id);
  const char * state = "waiting_for_frame";
  switch (camera.state) {
    case CameraState::Running: state = "running"; break;
    case CameraState::Disconnected: state = "disconnected"; break;
    case CameraState::Reconnecting: state = "reconnecting"; break;
    case CameraState::WaitingForFrame: break;
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "[%s] state=%s, frame_fps=%.2f, publish_fps=%.2f, target_hz=%d, cache_skipped=%llu",
    camera.name.c_str(), state,
    static_cast<double>(captured - camera.last_captured_count) / elapsed,
    static_cast<double>(camera.published_count) / elapsed,
    camera.algorithm_hz, static_cast<unsigned long long>(camera.skipped_count));
  camera.statistics_since = now;
  camera.last_captured_count = captured;
  camera.published_count = 0;
  camera.skipped_count = 0;
}

void CameraNode::RequestReconnect(CameraRuntime & camera, const char * reason)
{
  if (camera.reconnect_task.valid() || !is_running_.load() || !rclcpp::ok()) {
    return;
  }

  try {
    camera.reconnect_task = std::async(
      std::launch::async, [this, camera_id = camera.camera_id]() {
        ReconnectResult result;
        try {
          result.started = camera_manager_->restart(camera_id, &result.error_message);
        } catch (const std::exception & e) {
          result.error_message = e.what();
        } catch (...) {
          result.error_message = "unknown exception while restarting camera";
        }
        return result;
      });
  } catch (const std::exception & e) {
    camera.reconnect_grace_until = std::chrono::steady_clock::now() + kReconnectGracePeriod;
    RCLCPP_ERROR(
      node_->get_logger(), "[%s] Failed to launch camera reconnect task: %s",
      camera.name.c_str(), e.what());
    return;
  }

  camera.state = CameraState::Reconnecting;
  camera.frame_read_fail_count = 0;
  if (reason != nullptr) {
    RCLCPP_WARN(node_->get_logger(), "[%s] %s", camera.name.c_str(), reason);
  }
}

void CameraNode::QueryCameraOnce(CameraRuntime & camera, const CameraFrame * prefetched_frame)
{
  if (camera.reconnect_task.valid()) {
    if (camera.reconnect_task.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }
    const ReconnectResult result = camera.reconnect_task.get();
    const auto now = std::chrono::steady_clock::now();
    camera.last_success_time = now;
    camera.reconnect_grace_until = now + kReconnectGracePeriod;
    camera.frame_read_fail_count = 0;
    if (!result.started) {
      camera.state = CameraState::Disconnected;
      RCLCPP_ERROR(
        node_->get_logger(), "[%s] Camera reconnect failed for /dev/video%d: %s",
        camera.name.c_str(), camera.camera_id, result.error_message.c_str());
      return;
    }
    camera.state = CameraState::WaitingForFrame;
    camera.last_published_seq = 0;
    RCLCPP_INFO(
      node_->get_logger(),
      "[%s] Camera reconnect started for /dev/video%d, waiting for a new frame",
      camera.name.c_str(), camera.camera_id);
  }

  CameraFrame frame;
  bool frame_read = false;
  if (prefetched_frame != nullptr) {
    frame = *prefetched_frame;
    frame_read = true;
  } else {
    frame_read = camera_manager_->getLatestFrame(camera.camera_id, frame);
  }
  if (frame_read && frame.seq != camera.last_published_seq) {
    std_msgs::msg::Header header;
    const auto stamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      frame.system_stamp.time_since_epoch()).count();
    header.stamp = rclcpp::Time(stamp_ns, RCL_SYSTEM_TIME);
    header.frame_id = camera.frame_id;

    const cv::Size publish_size(camera.publish_width, camera.publish_height);
    cv::Mat publish_image = frame.image;
    if (frame.image.size() != publish_size) {
      cv::resize(frame.image, publish_image, publish_size, 0.0, 0.0, cv::INTER_AREA);
    }
    auto image_msg = cv_bridge::CvImage(header, "bgr8", publish_image).toImageMsg();
    camera.image_pub->publish(*image_msg);
    ++camera.published_count;
    if (camera.last_published_seq != 0 && frame.seq > camera.last_published_seq) {
      camera.skipped_count += frame.seq - camera.last_published_seq - 1;
    }
    camera.last_published_seq = frame.seq;
    camera.camera_info_msg.header = header;
    camera.camera_info_pub->publish(camera.camera_info_msg);
    camera.last_success_time = std::chrono::steady_clock::now();
    camera.reconnect_grace_until = camera.last_success_time;
    camera.state = CameraState::Running;
    camera.frame_read_fail_count = 0;
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now < camera.reconnect_grace_until) {
    return;
  }
  // 帧号未变属于正常等待；单次拉帧超时也可能使驱动暂时报告不在线。
  // 缓存仍可读时不按发布轮询次数累计失败，持续停更由 5 秒看门狗处理。
  if (!frame_read) {
    camera.state = CameraState::Disconnected;
    if (++camera.frame_read_fail_count % 10 == 1) {
      const std::string last_error = camera_manager_->lastError(camera.camera_id);
      RCLCPP_WARN(
        node_->get_logger(), "[%s] Camera frame unavailable (count=%d)%s%s",
        camera.name.c_str(), camera.frame_read_fail_count,
        last_error.empty() ? "" : ": ", last_error.c_str());
    }
  } else {
    camera.frame_read_fail_count = 0;
  }
}

}  // namespace camera_dev
