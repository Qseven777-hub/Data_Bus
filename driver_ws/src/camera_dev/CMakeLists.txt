cmake_minimum_required(VERSION 3.8)  # ROS 2 要求至少 CMake 3.5
project(camera_dev)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
#debug 解决opencv4.5.2和4.5.4争夺问题
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH "/usr/local/lib")


# 仅在 Debug 模式下添加编译选项
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_compile_options(-Wall -Wextra -Wpedantic -g)
else()
  add_compile_options(-O2)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
file(GLOB OpenCV_LIBS "/usr/local/lib/libopencv_*.so.4.5.2")
set(OpenCV_INCLUDE_DIRS /usr/local/include/opencv4)
include_directories(${OpenCV_INCLUDE_DIRS})
pkg_check_modules(GSTREAMER REQUIRED
  gstreamer-1.0 gstreamer-app-1.0 gstreamer-base-1.0 gstreamer-video-1.0)

# Jetson V4L2/CUDA 后端按依赖启用；GStreamer 运行时仍需要 nvvidconv 插件。
find_path(JETSON_MULTIMEDIA_INCLUDE_DIR
  NAMES nvbufsurface.h
  HINTS
    /usr/src/jetson_multimedia_api/include
    /usr/include/aarch64-linux-gnu/nvidia
)
find_path(NVBUF_TRANSFORM_INCLUDE_DIR
  NAMES nvbufsurftransform.h
  HINTS
    /usr/src/jetson_multimedia_api/include
    /usr/include/aarch64-linux-gnu/nvidia
)
find_path(CUDA_EGL_INCLUDE_DIR
  NAMES cudaEGL.h
  HINTS /usr/local/cuda/include
)
find_library(NVBUF_SURFACE_LIBRARY
  NAMES nvbufsurface
  HINTS /usr/lib/aarch64-linux-gnu/nvidia /usr/lib/aarch64-linux-gnu/tegra
)
find_library(NVBUF_TRANSFORM_LIBRARY
  NAMES nvbufsurftransform
  HINTS /usr/lib/aarch64-linux-gnu/nvidia /usr/lib/aarch64-linux-gnu/tegra
)
find_library(CUDA_RUNTIME_LIBRARY
  NAMES cudart
  HINTS /usr/local/cuda/lib64
)
find_library(CUDA_DRIVER_LIBRARY
  NAMES cuda
  HINTS
    /usr/lib/aarch64-linux-gnu
    /usr/lib/aarch64-linux-gnu/tegra
    /usr/local/cuda/lib64/stubs
)
find_library(EGL_LIBRARY
  NAMES EGL
  HINTS /usr/lib/aarch64-linux-gnu
)

set(CAMERA_DEV_HAS_V4L2_CUDA OFF)
if(JETSON_MULTIMEDIA_INCLUDE_DIR
   AND NVBUF_TRANSFORM_INCLUDE_DIR
   AND CUDA_EGL_INCLUDE_DIR
   AND NVBUF_SURFACE_LIBRARY
   AND NVBUF_TRANSFORM_LIBRARY
   AND CUDA_RUNTIME_LIBRARY
   AND CUDA_DRIVER_LIBRARY
   AND EGL_LIBRARY)
  set(CAMERA_DEV_HAS_V4L2_CUDA ON)
  message(STATUS "Jetson V4L2 DMABUF/CUDA backend enabled")
else()
  message(WARNING
    "Jetson Multimedia API/CUDA EGL dependencies not found; "
    "v4l2_cuda backend will report unavailable at runtime. "
    "NvBufSurface=${NVBUF_SURFACE_LIBRARY}, "
    "NvBufTransform=${NVBUF_TRANSFORM_LIBRARY}, "
    "CudaEGL=${CUDA_EGL_INCLUDE_DIR}, CudaDriver=${CUDA_DRIVER_LIBRARY}")
endif()
message(STATUS "Found OpenCV libraries: ${OpenCV_LIBS}")
find_package(yaml_cpp_vendor REQUIRED)

# 头文件路径
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${GSTREAMER_INCLUDE_DIRS}
  ${CMAKE_CURRENT_BINARY_DIR}
)

add_library(camera_driver
  src/camera_driver.cpp
  src/miivii_sync_timestamp.cpp
  src/v4l2_cuda_backend.cpp
)
target_include_directories(camera_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
  ${GSTREAMER_INCLUDE_DIRS}
)
target_link_libraries(camera_driver
  ${OpenCV_LIBS}
  ${GSTREAMER_LIBRARIES}
  Threads::Threads
)
if(CAMERA_DEV_HAS_V4L2_CUDA)
  target_compile_definitions(camera_driver PRIVATE CAMERA_DEV_HAS_V4L2_CUDA=1)
  target_include_directories(camera_driver PRIVATE
    ${JETSON_MULTIMEDIA_INCLUDE_DIR}
    ${NVBUF_TRANSFORM_INCLUDE_DIR}
    ${CUDA_EGL_INCLUDE_DIR}
  )
  target_link_libraries(camera_driver
    ${NVBUF_SURFACE_LIBRARY}
    ${NVBUF_TRANSFORM_LIBRARY}
    ${CUDA_RUNTIME_LIBRARY}
    ${CUDA_DRIVER_LIBRARY}
    ${EGL_LIBRARY}
  )
endif()

add_library(image_rectifier
  src/image_rectifier.cpp
)
target_include_directories(image_rectifier PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(image_rectifier
  ${OpenCV_LIBS}
)

add_library(camera_manager
  src/camera_config_loader.cpp
  src/camera_manager.cpp
)
target_include_directories(camera_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(camera_manager
  PUBLIC
  camera_driver
  image_rectifier
  PRIVATE
  yaml-cpp
)

# 创建可执行节点（独立节点，非组件化）
add_executable(camera_dev_node
  src/main.cpp
  src/camera_node.cpp
)

ament_target_dependencies(camera_dev_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  ament_index_cpp)

# 链接依赖库（优先使用CMake自动找到的4.5.2库）
target_link_libraries(camera_dev_node
  camera_manager
  ${ament_LIBRARIES}
)

install(TARGETS
  camera_driver
  image_rectifier
  camera_manager
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS camera_dev_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

include(CTest)
if(BUILD_TESTING)
  add_executable(camera_config_validation_test test/camera_config_validation_test.cpp)
  target_link_libraries(camera_config_validation_test camera_manager yaml-cpp)
  add_test(NAME camera_config_validation COMMAND camera_config_validation_test)
  add_executable(camera_capture_utils_test test/capture_utils_test.cpp)
  target_include_directories(camera_capture_utils_test PRIVATE src)
  add_test(NAME camera_capture_utils COMMAND camera_capture_utils_test)
endif()

# 生成包配置
ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp sensor_msgs std_msgs cv_bridge ament_index_cpp yaml_cpp_vendor Threads)
ament_package()
