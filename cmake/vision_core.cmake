# Shared perception/planning core for simulation, replay and hardware adapters.
if(TARGET sp_vision_core)
  return()
endif()
get_filename_component(SP_VISION_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)
find_package(Threads REQUIRED)
find_package(nlohmann_json REQUIRED)
if(OpenVINO_GLIBCXX_USE_CXX11_ABI STREQUAL "0")
  message(FATAL_ERROR "OpenVINO C++ ABI=1 SDK required; see docs/ubuntu-24.04.md")
endif()
add_subdirectory("${SP_VISION_ROOT}/tasks/auto_aim/planner/tinympc" tinympc)
target_link_libraries(tinympcstatic PUBLIC Eigen3::Eigen)
set(SP_CORE_SOURCES
  tasks/auto_aim/armor.cpp tasks/auto_aim/classifier.cpp tasks/auto_aim/detector.cpp
  tasks/auto_aim/solver.cpp tasks/auto_aim/target.cpp tasks/auto_aim/tracker.cpp
  tasks/auto_aim/yolo.cpp tasks/auto_aim/yolos/yolov5.cpp
  tasks/auto_aim/yolos/yolov8.cpp tasks/auto_aim/yolos/yolo11.cpp
  tasks/auto_aim/planner/planner.cpp tools/extended_kalman_filter.cpp
  tools/img_tools.cpp tools/math_tools.cpp tools/trajectory.cpp tools/logger.cpp)
list(TRANSFORM SP_CORE_SOURCES PREPEND "${SP_VISION_ROOT}/")
add_library(sp_vision_core STATIC ${SP_CORE_SOURCES})
target_include_directories(sp_vision_core PUBLIC "${SP_VISION_ROOT}" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sp_vision_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS} yaml-cpp
  fmt::fmt spdlog::spdlog_header_only openvino::runtime tinympcstatic Threads::Threads
  nlohmann_json::nlohmann_json)
