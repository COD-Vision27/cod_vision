#include "yolo.hpp"

#include <algorithm>
#include <yaml-cpp/yaml.h>

#include "yolos/yolo11.hpp"
#include "yolos/yolov5.hpp"
#include "yolos/yolov8.hpp"

namespace auto_aim
{
void YOLOBase::sort_keypoints(std::vector<cv::Point2f> & keypoints)
{
  std::sort(keypoints.begin(), keypoints.end(),
    [](const auto & a, const auto & b) { return a.y < b.y; });
  // The four input points are decoded together. Emit TL, TR, BR, BL.
  if (keypoints[0].x > keypoints[1].x) std::swap(keypoints[0], keypoints[1]);
  if (keypoints[2].x <= keypoints[3].x) std::swap(keypoints[2], keypoints[3]);
}

YOLO::YOLO(const std::string & config_path, bool debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();

  if (yolo_name == "yolov8") {
    yolo_ = std::make_unique<YOLOV8>(config_path, debug);
  }

  else if (yolo_name == "yolo11") {
    yolo_ = std::make_unique<YOLO11>(config_path, debug);
  }

  else if (yolo_name == "yolov5") {
    yolo_ = std::make_unique<YOLOV5>(config_path, debug);
  }

  else {
    throw std::runtime_error("Unknown yolo name: " + yolo_name + "!");
  }
}

std::vector<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  return yolo_->detect(img, frame_count);
}

}  // namespace auto_aim