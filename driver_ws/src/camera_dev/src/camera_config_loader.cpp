#include "camera_dev/camera_config_loader.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>

namespace camera_dev
{
namespace
{

template<typename T>
T ReadValue(const YAML::Node & node, const char * key, const T & fallback)
{
  if (node && node[key]) {
    return node[key].as<T>();
  }
  return fallback;
}

template<typename T>
T ReadValue(
  const YAML::Node & primary,
  const YAML::Node & secondary,
  const char * key,
  const T & fallback)
{
  if (primary && primary[key]) {
    return primary[key].as<T>();
  }
  if (secondary && secondary[key]) {
    return secondary[key].as<T>();
  }
  return fallback;
}

int ReadRequiredCameraId(const YAML::Node & camera_node)
{
  if (camera_node["id"]) {
    return camera_node["id"].as<int>();
  }
  if (camera_node["device_id"]) {
    return camera_node["device_id"].as<int>();
  }
  throw std::runtime_error("camera item must contain id");
}

int ReadAlgorithmHz(const YAML::Node & node, int fallback)
{
  if (node && node["algorithm_hz"]) {
    return node["algorithm_hz"].as<int>();
  }
  if (node && node["algorothm_hz"]) {
    return node["algorothm_hz"].as<int>();
  }
  return fallback;
}

std::string DefaultCameraName(size_t index, int camera_id)
{
  if (index == 0) {
    return "camera";
  }
  return "camera_" + std::to_string(camera_id);
}

std::string DefaultFrameId(const std::string & name)
{
  return name + "_camera_frame";
}

std::string DefaultRgbTopic(const std::string & name)
{
  return "/camera/color/" + name + "_image_raw";
}

std::string DefaultCameraInfoTopic(const std::string & name)
{
  return "/camera/color/" + name + "_camera_info";
}

const YAML::Node RequiredCameraParams(const YAML::Node & camera_node)
{
  if (camera_node && camera_node["camera_params"] && camera_node["camera_params"].IsMap()) {
    return camera_node["camera_params"];
  }
  const int camera_id = ReadRequiredCameraId(camera_node);
  throw std::runtime_error(
    "camera id " + std::to_string(camera_id) + " missing camera_params");
}

std::string ReadTopic(
  const YAML::Node & camera_node,
  const char * topic_key,
  const std::string & fallback)
{
  if (camera_node && camera_node["pub_topic_name"] && camera_node["pub_topic_name"][topic_key]) {
    return camera_node["pub_topic_name"][topic_key].as<std::string>();
  }
  return fallback;
}

CameraPipelineConfig ParseCameraConfig(
  const YAML::Node & root,
  const YAML::Node & defaults,
  const YAML::Node & camera_node,
  size_t index)
{
  const int camera_id = ReadRequiredCameraId(camera_node);
  CameraPipelineConfig config;
  config.name = ReadValue<std::string>(
    camera_node,
    "name",
    DefaultCameraName(index, camera_id));
  config.frame_id = ReadValue<std::string>(
    camera_node,
    "frame_id",
    DefaultFrameId(config.name));
  config.rgb_image_topic = ReadTopic(camera_node, "rgb_image", DefaultRgbTopic(config.name));
  config.camera_info_topic = ReadTopic(
    camera_node,
    "camera_info",
    DefaultCameraInfoTopic(config.name));

  const int global_algorithm_hz = ReadAlgorithmHz(root, 10);
  config.algorithm_hz = ReadAlgorithmHz(
    camera_node, ReadAlgorithmHz(defaults, global_algorithm_hz));
  config.debug_mode = ReadValue<bool>(
    camera_node, defaults, "debug_mode", ReadValue<bool>(root, "debug_mode", false));

  const int image_width = ReadValue<int>(camera_node, defaults, "image_width", 1920);
  const int image_height = ReadValue<int>(camera_node, defaults, "image_height", 1080);
  const int target_width = ReadValue<int>(camera_node, defaults, "target_width", image_width);
  const int target_height = ReadValue<int>(camera_node, defaults, "target_height", image_height);
  const int source_fps = ReadValue<int>(camera_node, defaults, "fps", 30);
  config.publish_width = ReadValue<int>(camera_node, defaults, "publish_width", target_width);
  config.publish_height = ReadValue<int>(camera_node, defaults, "publish_height", target_height);

  config.driver_config.device_id = camera_id;
  config.driver_config.width = image_width;
  config.driver_config.height = image_height;
  config.driver_config.output_width = target_width;
  config.driver_config.output_height = target_height;
  config.driver_config.source_fps = source_fps;
  config.driver_config.convert_fps = std::min(source_fps, config.algorithm_hz);
  config.driver_config.pull_timeout_ms = ReadValue<int>(
    camera_node,
    defaults,
    "pull_timeout_ms",
    500);
  config.driver_config.drop_before_convert = ReadValue<bool>(
    camera_node,
    defaults,
    "drop_before_convert",
    true);
  config.driver_config.input_format = ReadValue<std::string>(
    camera_node,
    defaults,
    "input_format",
    "UYVY");
  config.driver_config.backend = ReadValue<std::string>(
    camera_node,
    defaults,
    "backend",
    "gstreamer");
  if (
    config.driver_config.backend != "gstreamer" &&
    config.driver_config.backend != "v4l2_cuda")
  {
    throw std::runtime_error(
            "camera id " + std::to_string(camera_id) +
            " has unsupported backend: " + config.driver_config.backend);
  }
  config.driver_config.timestamp_mode = ReadValue<std::string>(
    camera_node,
    defaults,
    "timestamp_mode",
    "auto");
  config.driver_config.sync_device = ReadValue<std::string>(
    camera_node,
    defaults,
    "sync_device",
    "/dev/miivii-sync-out-a");
  config.driver_config.sync_min_delay_ms = ReadValue<double>(
    camera_node,
    defaults,
    "sync_min_delay_ms",
    15.0);
  config.driver_config.sync_max_delay_ms = ReadValue<double>(
    camera_node,
    defaults,
    "sync_max_delay_ms",
    120.0);
  config.driver_config.sync_offset_ms = ReadValue<double>(
    camera_node,
    defaults,
    "sync_offset_ms",
    0.0);

  const YAML::Node params_node = RequiredCameraParams(camera_node);
  config.rectifier_config.source_width = image_width;
  config.rectifier_config.source_height = image_height;
  config.rectifier_config.target_width = target_width;
  config.rectifier_config.target_height = target_height;
  config.rectifier_config.fx = params_node["fx"].as<double>();
  config.rectifier_config.fy = params_node["fy"].as<double>();
  config.rectifier_config.cx = params_node["cx"].as<double>();
  config.rectifier_config.cy = params_node["cy"].as<double>();
  config.rectifier_config.k1 = params_node["ra_distortion1"].as<double>();
  config.rectifier_config.k2 = params_node["ra_distortion2"].as<double>();
  config.rectifier_config.p1 = params_node["tan_distortion1"].as<double>();
  config.rectifier_config.p2 = params_node["tan_distortion2"].as<double>();
  config.rectifier_config.k3 = ReadValue<double>(params_node, "ra_distortion3", 0.0);
  config.rectifier_config.use_gpu = ReadValue<bool>(
    camera_node,
    defaults,
    "use_gpu",
    true);

  const auto require = [](bool valid, const std::string & message) {
      if (!valid) {
        throw std::runtime_error(message);
      }
    };
  require(camera_id >= 0, "id must be non-negative");
  if (camera_node["id"] && camera_node["device_id"]) {
    require(camera_node["id"].as<int>() == camera_node["device_id"].as<int>(),
      "id and device_id must refer to the same device");
  }
  require(!config.name.empty(), "name must not be empty");
  require(!config.frame_id.empty(), "frame_id must not be empty");
  require(!config.rgb_image_topic.empty() && !config.camera_info_topic.empty(),
    "image and camera_info topics must not be empty");
  require(image_width > 0 && image_height > 0, "image_width/image_height must be positive");
  require(target_width > 0 && target_height > 0, "target_width/target_height must be positive");
  require(config.publish_width > 0 && config.publish_height > 0,
    "publish_width/publish_height must be positive");
  require(source_fps > 0 && config.algorithm_hz > 0, "fps and algorithm_hz must be positive");
  require(config.driver_config.pull_timeout_ms > 0, "pull_timeout_ms must be positive");
  require(!config.driver_config.input_format.empty(), "input_format must not be empty");
  const auto & ts_mode = config.driver_config.timestamp_mode;
  require(
    ts_mode == "auto" || ts_mode == "miivii_sync_out" ||
    ts_mode == "v4l2_dqbuf" || ts_mode == "system_after_process",
    "timestamp_mode must be auto, miivii_sync_out, v4l2_dqbuf or system_after_process");
  require(
    std::isfinite(config.driver_config.sync_min_delay_ms) &&
    config.driver_config.sync_min_delay_ms >= 0.0 &&
    std::isfinite(config.driver_config.sync_max_delay_ms) &&
    config.driver_config.sync_max_delay_ms > config.driver_config.sync_min_delay_ms &&
    std::isfinite(config.driver_config.sync_offset_ms),
    "sync delay/offset parameters must be finite and satisfy 0 <= min_delay < max_delay");
  const auto & r = config.rectifier_config;
  require(std::isfinite(r.fx) && std::isfinite(r.fy) && r.fx > 0.0 && r.fy > 0.0,
    "camera_params.fx/fy must be finite and positive");
  require(std::isfinite(r.cx) && std::isfinite(r.cy) &&
    std::isfinite(r.k1) && std::isfinite(r.k2) && std::isfinite(r.k3) &&
    std::isfinite(r.p1) && std::isfinite(r.p2),
    "camera_params must contain finite principal point and distortion values");
  if (config.driver_config.backend == "v4l2_cuda") {
    const auto & format = config.driver_config.input_format;
    require(format == "UYVY" || format == "YUYV" || format == "YVYU" || format == "VYUY",
      "v4l2_cuda input_format must be UYVY, YUYV, YVYU or VYUY");
    require(image_width % 2 == 0, "packed YUV422 image_width must be even");
    require(r.use_gpu, "v4l2_cuda requires use_gpu=true; use gstreamer for CPU rectification");
    require(target_width == image_width && target_height == image_height,
      "v4l2_cuda target size must equal capture size; use publish_width/publish_height for resizing");
  }

  return config;
}

}  // namespace

std::vector<CameraPipelineConfig> LoadCameraPipelineConfigs(const std::string & config_file)
{
  try {
    const YAML::Node root = YAML::LoadFile(config_file);
    if (!root.IsMap()) {
      throw std::runtime_error("root must be a mapping");
    }
    const YAML::Node cameras = root["cameras"];
    if (!cameras || !cameras.IsSequence() || cameras.size() == 0) {
      throw std::runtime_error("must contain non-empty cameras[]");
    }
    const YAML::Node defaults = root["camera_defaults"];
    if (defaults && !defaults.IsMap()) {
      throw std::runtime_error("camera_defaults must be a mapping");
    }
    if (ReadAlgorithmHz(root, 10) <= 0 || ReadAlgorithmHz(defaults, 10) <= 0) {
      throw std::runtime_error("algorithm_hz must be positive");
    }

    std::vector<CameraPipelineConfig> configs;
    configs.reserve(cameras.size());
    std::set<int> ids;
    std::set<std::string> names;
    std::set<std::string> topics;
    for (size_t i = 0; i < cameras.size(); ++i) {
      try {
        if (!cameras[i].IsMap()) {
          throw std::runtime_error("camera item must be a mapping");
        }
        auto config = ParseCameraConfig(root, defaults, cameras[i], i);
        if (!ids.insert(config.driver_config.device_id).second) {
          throw std::runtime_error("duplicate camera id: " + std::to_string(config.driver_config.device_id));
        }
        if (!names.insert(config.name).second) {
          throw std::runtime_error("duplicate camera name: " + config.name);
        }
        if (!topics.insert(config.rgb_image_topic).second ||
          !topics.insert(config.camera_info_topic).second)
        {
          throw std::runtime_error("image/camera_info topic is shared by multiple publishers");
        }
        configs.push_back(std::move(config));
      } catch (const std::exception & e) {
        throw std::runtime_error("cameras[" + std::to_string(i) + "]: " + e.what());
      }
    }
    return configs;
  } catch (const std::exception & e) {
    throw std::runtime_error("camera config '" + config_file + "': " + e.what());
  }
}

}  // namespace camera_dev
