#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <memory>
#include <opencv2/opencv.hpp>

#include "armor.hpp"

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;
  virtual std::vector<Armor> detect(const cv::Mat & img, int frame_count) = 0;

protected:
  static void sort_keypoints(std::vector<cv::Point2f> & keypoints);
};

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);

  std::vector<Armor> detect(const cv::Mat & img, int frame_count = -1);

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP