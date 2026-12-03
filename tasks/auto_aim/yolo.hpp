#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <array>
#include <chrono>
#include <memory>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"

namespace auto_aim
{
struct AsyncDetectionResult
{
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  int frame_count = -1;
  std::vector<Armor> armors;
  double yolo_ms = 0.0;
};

class YOLOBase
{
public:
  virtual ~YOLOBase() = default;
  virtual std::vector<Armor> detect(const cv::Mat & img, int frame_count);

  bool submit_async(
    const cv::Mat & img, std::chrono::steady_clock::time_point timestamp, int frame_count = -1);
  std::optional<AsyncDetectionResult> pop_async();
  std::size_t async_pending() const;
  void reset_async();

protected:
  struct AsyncSlot
  {
    ov::InferRequest request;
    ov::Tensor input_tensor;
    cv::Mat input_buf;
    int prev_w = -1;
    int prev_h = -1;
    cv::Mat raw_img;
    std::chrono::steady_clock::time_point timestamp{};
    int frame_count = -1;
    double scale = 1.0;
    double submit_ms = 0.0;
  };

  struct PipelineState
  {
    int input_size = 640;
    bool reuse_infer_request = true;
    bool use_roi = false;
    cv::Rect roi;
    ov::Core core;
    ov::CompiledModel compiled_model;
    std::array<AsyncSlot, 2> slots;
    std::queue<int> pending;

    ~PipelineState() { reset(); }

    void init(
      const std::string & model_path, const std::string & device, int size, int infer_threads,
      bool reuse_req, bool enable_roi, const cv::Rect & roi_rect, const char * tag);

    bool prepare_slot(
      int slot_idx, const cv::Mat & raw_img, std::chrono::steady_clock::time_point timestamp,
      int frame_count);

    void reset();
  };

  PipelineState pipe_;

  virtual std::vector<Armor> parse(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) = 0;

  static void sort_keypoints(std::vector<cv::Point2f> & keypoints);
};

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);

  std::vector<Armor> detect(const cv::Mat & img, int frame_count = -1);

  bool submit_async(
    const cv::Mat & img, std::chrono::steady_clock::time_point timestamp, int frame_count = -1);
  std::optional<AsyncDetectionResult> pop_async();
  std::size_t async_pending() const;
  void reset_async();

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
