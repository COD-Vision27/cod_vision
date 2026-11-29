#include "armor.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <cmath>
#include <opencv2/opencv.hpp>

namespace auto_aim
{
Lightbar::Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id)
: id(id)
{
  std::array<cv::Point2f, 4> corners;
  rotated_rect.points(corners.data());
  std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });

  center = rotated_rect.center;
  top = (corners[0] + corners[1]) / 2;
  bottom = (corners[2] + corners[3]) / 2;
  top2bottom = bottom - top;

  width = cv::norm(corners[0] - corners[1]);
  angle = std::atan2(top2bottom.y, top2bottom.x);
  angle_error = std::abs(angle - CV_PI / 2);
  length = cv::norm(top2bottom);
  ratio = length / width;
}

//传统构造函数
Armor::Armor(const Lightbar & left, const Lightbar & right)
: left(left), right(right)
{
  color = left.color;
  center = (left.center + right.center) / 2;

  points.emplace_back(left.top);
  points.emplace_back(right.top);
  points.emplace_back(right.bottom);
  points.emplace_back(left.bottom);

  auto left2right = right.center - left.center;
  auto width = cv::norm(left2right);
  auto max_lightbar_length = std::max(left.length, right.length);
  auto min_lightbar_length = std::min(left.length, right.length);
  ratio = width / max_lightbar_length;
  side_ratio = max_lightbar_length / min_lightbar_length;

  auto roll = std::atan2(left2right.y, left2right.x);
  auto left_rectangular_error = std::abs(left.angle - roll - CV_PI / 2);
  auto right_rectangular_error = std::abs(right.angle - roll - CV_PI / 2);
  rectangular_error = std::max(left_rectangular_error, right_rectangular_error);
}

Armor::Armor(
  int class_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> keypoints,
  cv::Point2f offset)
: points(std::move(keypoints)), class_id(class_id), box(box), confidence(confidence)
{
  update_keypoint_geometry(offset);

  if (class_id >= 0 && class_id < static_cast<int>(armor_properties.size())) {
    std::tie(color, name, type) = armor_properties[class_id];
  }
}

Armor::Armor(
  int color_id, int num_id, float confidence, const cv::Rect & box,
  std::vector<cv::Point2f> keypoints, cv::Point2f offset)
: points(std::move(keypoints)), box(box), confidence(confidence)
{
  update_keypoint_geometry(offset);

  color = color_id == 0 ? Color::blue : color_id == 1 ? Color::red : Color::extinguish;
  name = num_id == 0 ? ArmorName::sentry : num_id > 5 ? ArmorName(num_id) : ArmorName(num_id - 1);
  type = num_id == 1 ? ArmorType::big : ArmorType::small;
}

void Armor::update_keypoint_geometry(cv::Point2f offset)
{
  for (auto & point : points) point += offset;
  const auto & tl = points[0];
  const auto & tr = points[1];
  const auto & br = points[2];
  const auto & bl = points[3];
  center = (tl + tr + br + bl) / 4;

  const auto width = std::max(cv::norm(tl - bl), cv::norm(tr - br));
  const auto length = std::max(cv::norm(tl - tr), cv::norm(bl - br));
  ratio = length / width;

  const auto left2right = (tr + br) / 2 - (tl + bl) / 2;
  const auto roll = std::atan2(left2right.y, left2right.x);
  const auto left_angle = std::atan2((bl - tl).y, (bl - tl).x);
  const auto right_angle = std::atan2((br - tr).y, (br - tr).x);
  rectangular_error = std::max(
    std::abs(left_angle - roll - CV_PI / 2), std::abs(right_angle - roll - CV_PI / 2));
}

}  // namespace auto_aim
