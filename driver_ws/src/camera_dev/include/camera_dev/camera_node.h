#ifndef CAMERA_DEV__CAMERA_NODE_HPP_
#define CAMERA_DEV__CAMERA_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/opencv.hpp>
#include "camera_dev/camera_config_loader.h"
#include "camera_dev/camera_manager.h"
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <atomic>
#include <chrono>
#include <vector>

namespace camera_dev
{

class CameraNode
{
public:
  explicit CameraNode(rclcpp::Node::SharedPtr node);
  ~CameraNode();
private:
  enum class CameraState { WaitingForFrame, Running, Disconnected, Reconnecting };

  struct ReconnectResult
  {
    bool started = false;
    std::string error_message;
  };

  struct CameraRuntime
  {
    std::string name;
    std::string frame_id;
    int camera_id = 0;
    int algorithm_hz = 10;
    bool debug_mode = false;
    bool event_driven_publish = false;
    int publish_width = 0;
    int publish_height = 0;
    int frame_read_fail_count = 0;
    std::chrono::steady_clock::time_point last_success_time;
    std::chrono::steady_clock::time_point reconnect_grace_until;
    uint64_t last_published_seq = 0;
    // 以下状态只由本相机的发布线程更新；重连任务仅通过 future 返回结果。
    CameraState state = CameraState::WaitingForFrame;
    std::thread publish_thread;
    std::future<ReconnectResult> reconnect_task;
    std::chrono::steady_clock::time_point statistics_since;
    uint64_t last_captured_count = 0;
    uint64_t published_count = 0;
    uint64_t skipped_count = 0;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub;
    sensor_msgs::msg::CameraInfo camera_info_msg;
  };

  void Init();
  void StartQuery();
  void StopQuery();
  void QueryCamera(CameraRuntime & camera);
  void QueryCameraOnce(CameraRuntime & camera, const CameraFrame * prefetched_frame = nullptr);
  void CheckCameraHealth(CameraRuntime & camera);
  void ReportCameraStatus(CameraRuntime & camera);
  void RequestReconnect(CameraRuntime & camera, const char * reason);

  rclcpp::Node::SharedPtr node_;
  std::atomic<bool> is_running_;

  std::unique_ptr<CameraManager> camera_manager_;
  std::vector<std::unique_ptr<CameraRuntime>> cameras_;
};

}  // namespace camera_dev

#endif  // CAMERA_DEV__CAMERA_NODE_HPP_
