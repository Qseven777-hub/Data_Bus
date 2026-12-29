#include "camera_dev/camera_config_loader.h"
#include "camera_dev/image_rectifier.h"

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{

void require(bool valid, const std::string & message)
{
  if (!valid) {
    throw std::runtime_error(message);
  }
}

struct ConfigFixture
{
  std::filesystem::path directory = std::filesystem::temp_directory_path() /
    ("camera_dev_validation_" + std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::path path = directory / "cameras.yaml";

  ConfigFixture() { std::filesystem::create_directory(directory); }
  ~ConfigFixture()
  {
    std::error_code error;
    std::filesystem::remove_all(directory, error);
  }
  void write(const YAML::Node & root) const
  {
    std::ofstream file(path);
    file << YAML::Dump(root);
    file.close();
    if (!file) {
      throw std::runtime_error("failed to write camera test config");
    }
  }
};

YAML::Node camera(int id, const char * name)
{
  YAML::Node node;
  node["id"] = id;
  node["name"] = name;
  YAML::Node params;
  params["fx"] = 100.0;
  params["fy"] = 101.0;
  params["cx"] = 16.0;
  params["cy"] = 12.0;
  params["ra_distortion1"] = 0.0;
  params["ra_distortion2"] = 0.0;
  params["tan_distortion1"] = 0.0;
  params["tan_distortion2"] = 0.0;
  node["camera_params"] = params;
  return node;
}

YAML::Node valid_config()
{
  YAML::Node root;
  root["algorithm_hz"] = 5;
  YAML::Node defaults;
  defaults["image_width"] = 32;
  defaults["image_height"] = 24;
  defaults["backend"] = "gstreamer";
  defaults["use_gpu"] = false;
  root["camera_defaults"] = defaults;
  root["cameras"].push_back(camera(0, "front"));
  root["cameras"].push_back(camera(1, "right"));
  return root;
}

void invalid(
  const ConfigFixture & fixture,
  const std::function<void(YAML::Node &)> & change,
  const std::string & expected)
{
  auto root = valid_config();
  change(root);
  fixture.write(root);
  bool rejected = false;
  try {
    camera_dev::LoadCameraPipelineConfigs(fixture.path.string());
  } catch (const std::exception & error) {
    const std::string message = error.what();
    rejected = message.find(expected) != std::string::npos &&
      message.find("cameras.yaml") != std::string::npos;
  }
  require(rejected, "invalid config not rejected with context: " + expected);
}

void config_tests()
{
  ConfigFixture fixture;
  fixture.write(valid_config());
  auto configs = camera_dev::LoadCameraPipelineConfigs(fixture.path.string());
  require(configs.size() == 2 && configs[0].publish_width == 32 &&
    configs[0].rgb_image_topic == "/camera/color/front_image_raw", "valid defaults changed");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(1)]["id"] = 0;
  }, "duplicate camera id");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(1)]["name"] = "front";
  }, "duplicate camera name");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["id"] = -1;
  }, "id must be non-negative");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["device_id"] = 2;
  }, "id and device_id");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["name"] = "";
  }, "name must not be empty");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["image_width"] = 0;
  }, "image_width/image_height");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["image_height"] = -1;
  }, "image_width/image_height");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["target_width"] = 0;
  }, "target_width/target_height");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["publish_height"] = 0;
  }, "publish_width/publish_height");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["fps"] = 0;
  }, "fps and algorithm_hz");
  invalid(fixture, [](auto & root) {
    root["algorithm_hz"] = 0;
  }, "algorithm_hz must be positive");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["algorithm_hz"] = -3;
  }, "fps and algorithm_hz");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["pull_timeout_ms"] = 0;
  }, "pull_timeout_ms");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["camera_params"]["fx"] = 0.;
  }, "fx/fy");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["camera_params"]["fy"] = std::numeric_limits<double>::infinity();
  }, "fx/fy");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["camera_params"]["cx"] = std::numeric_limits<double>::quiet_NaN();
  }, "finite principal");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(0)]["camera_params"] = YAML::Node{};
  }, "missing camera_params");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["backend"] = "unknown";
  }, "unsupported backend");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["backend"] = "v4l2_cuda";
    root["camera_defaults"]["use_gpu"] = true;
    root["camera_defaults"]["input_format"] = "typo";
  }, "input_format must be");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["backend"] = "v4l2_cuda";
  }, "requires use_gpu=true");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["backend"] = "v4l2_cuda";
    root["camera_defaults"]["use_gpu"] = true;
    root["camera_defaults"]["target_width"] = 16;
  }, "target size must equal");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["backend"] = "v4l2_cuda";
    root["camera_defaults"]["use_gpu"] = true;
    root["camera_defaults"]["image_width"] = 31;
  }, "must be even");
  invalid(fixture, [](auto & root) {
    root["cameras"][size_t(1)]["pub_topic_name"]["rgb_image"] = "/camera/color/front_image_raw";
  }, "topic is shared");
  invalid(fixture, [](auto & root) {
    root["cameras"] = YAML::Node();
  }, "non-empty cameras");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"] = "bad";
  }, "must be a mapping");

  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["timestamp_mode"] = "bogus_mode";
  }, "timestamp_mode");
  invalid(fixture, [](auto & root) {
    root["camera_defaults"]["sync_min_delay_ms"] = 150.0;
    root["camera_defaults"]["sync_max_delay_ms"] = 120.0;
  }, "min_delay < max_delay");

  auto root = valid_config();
  root["cameras"][size_t(0)]["algorithm_hz"] = 7;
  root["cameras"][size_t(1)]["algorothm_hz"] = 3;
  root["cameras"][size_t(0)]["timestamp_mode"] = "v4l2_dqbuf";
  root["cameras"][size_t(1)]["sync_offset_ms"] = 2.5;
  fixture.write(root);
  configs = camera_dev::LoadCameraPipelineConfigs(fixture.path.string());
  require(configs[0].algorithm_hz == 7 && configs[1].algorithm_hz == 3,
    "per-camera rates and old spelling failed");
  require(configs[0].driver_config.timestamp_mode == "v4l2_dqbuf",
    "per-camera timestamp_mode override failed");
  require(configs[1].driver_config.timestamp_mode == "auto" &&
    configs[1].driver_config.sync_offset_ms == 2.5,
    "default timestamp_mode or sync_offset_ms failed");
  std::cout << "PASS: configuration defaults, overrides and invalid configurations\n";
}

void calibration_metadata_test()
{
  camera_dev::RectifierConfig config;
  config.source_width = 32;
  config.source_height = 24;
  config.target_width = 16;
  config.target_height = 12;
  config.fx = 100.0;
  config.fy = 102.0;
  config.cx = 16.0;
  config.cy = 12.0;
  camera_dev::ImageRectifier metadata(config, false);
  require(metadata.isConfigured(), "calibration-only rectifier is not configured");
  require(metadata.cameraMatrix().at<double>(0, 0) == 50.0, "scaled fx is incorrect");
  require(metadata.cameraMatrix().at<double>(1, 2) == 6.0, "scaled cy is incorrect");
  cv::Mat input(12, 16, CV_8UC3);
  cv::Mat output;
  require(!metadata.rectify(input, output), "calibration-only mode attempted rectification");
}

}  // namespace

int main()
{
  try {
    config_tests();
    calibration_metadata_test();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
