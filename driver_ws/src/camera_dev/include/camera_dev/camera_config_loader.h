#ifndef CAMERA_DEV__CAMERA_CONFIG_LOADER_H_
#define CAMERA_DEV__CAMERA_CONFIG_LOADER_H_

#include "camera_dev/camera_driver.h"
#include "camera_dev/image_rectifier.h"

#include <string>
#include <vector>

namespace camera_dev
{

struct CameraPipelineConfig
{
  std::string name;
  std::string frame_id;
  std::string rgb_image_topic;
  std::string camera_info_topic;
  int algorithm_hz = 10;
  bool debug_mode = false;
  // 去畸变后、ROS 发布前的缩放尺寸；与 target 相同时不缩放。
  int publish_width = 0;
  int publish_height = 0;
  CameraConfig driver_config;
  RectifierConfig rectifier_config;
};

std::vector<CameraPipelineConfig> LoadCameraPipelineConfigs(const std::string & config_file);

}  // namespace camera_dev

#endif  // CAMERA_DEV__CAMERA_CONFIG_LOADER_H_
