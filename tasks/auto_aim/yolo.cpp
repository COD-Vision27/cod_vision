#include "yolo.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <stdexcept>

#include "tools/logger.hpp"
#include "yolos/yolo11.hpp"
#include "yolos/yolov5.hpp"
#include "yolos/yolov8.hpp"

namespace auto_aim
{
void YOLOBase::sort_keypoints(std::vector<cv::Point2f> & keypoints)
{
  std::sort(
    keypoints.begin(), keypoints.end(), [](const auto & a, const auto & b) { return a.y < b.y; });
  // The four input points are decoded together. Emit TL, TR, BR, BL.
  if (keypoints[0].x > keypoints[1].x) std::swap(keypoints[0], keypoints[1]);
  if (keypoints[2].x <= keypoints[3].x) std::swap(keypoints[2], keypoints[3]);
}

void YOLOBase::PipelineState::init(
  const std::string & model_path, const std::string & device, int size, int infer_threads,
  bool reuse_req, bool enable_roi, const cv::Rect & roi_rect, const char * tag)
{
  input_size = size;
  reuse_infer_request = reuse_req;
  use_roi = enable_roi;
  roi = roi_rect;

  if (infer_threads < 0 || infer_threads > 256) {
    throw std::invalid_argument("inference_num_threads must be in [0,256] (0 = OpenVINO default)");
  }

  auto model = core.read_model(model_path);
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();

  input.tensor()
    .set_element_type(ov::element::u8)
    .set_shape({1, static_cast<ov::Dimension::value_type>(input_size),
                static_cast<ov::Dimension::value_type>(input_size), 3})
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);

  input.model().set_layout("NCHW");

  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);

  model = ppp.build();
  ov::AnyMap properties{{ov::hint::performance_mode.name(), ov::hint::PerformanceMode::LATENCY}};

  if (infer_threads > 0) {
    bool supports_threads = false;
    try {
      const auto supported = core.get_property(device, ov::supported_properties);
      for (const auto & prop : supported) {
        if (prop == ov::inference_num_threads.name() && prop.is_mutable()) {
          supports_threads = true;
          break;
        }
      }
    } catch (const std::exception &) {
      supports_threads = (device.rfind("CPU", 0) == 0);
    }
    if (supports_threads) {
      properties[ov::inference_num_threads.name()] = infer_threads;
    } else {
      tools::logger()->info(
        "[{}] Device '{}' does not support inference_num_threads={}; ignoring CPU thread property.",
        tag, device, infer_threads);
    }
  }

  compiled_model = core.compile_model(model, device, properties);

  // Pre-allocate dual ping-pong input buffers and InferRequests (#3/#5b/#6).
  for (auto & slot : slots) {
    slot.input_buf = cv::Mat(input_size, input_size, CV_8UC3, cv::Scalar(0, 0, 0));
    slot.prev_w = -1;
    slot.prev_h = -1;
    slot.input_tensor = ov::Tensor(
      ov::element::u8, {1, static_cast<size_t>(input_size), static_cast<size_t>(input_size), 3},
      slot.input_buf.data);
    slot.request = compiled_model.create_infer_request();
    slot.request.set_input_tensor(slot.input_tensor);
  }
}

bool YOLOBase::PipelineState::prepare_slot(
  int slot_idx, const cv::Mat & raw_img, std::chrono::steady_clock::time_point timestamp,
  int frame_count)
{
  if (raw_img.empty()) {
    tools::logger()->warn("Empty img!, camera drop!");
    return false;
  }

  cv::Mat bgr_img;
  if (use_roi) {
    if (roi.width == -1) roi.width = raw_img.cols;
    if (roi.height == -1) roi.height = raw_img.rows;
    bgr_img = raw_img(roi);
  } else {
    bgr_img = raw_img;
  }

  const double x_scale = static_cast<double>(input_size) / bgr_img.rows;
  const double y_scale = static_cast<double>(input_size) / bgr_img.cols;
  const double scale = std::min(x_scale, y_scale);
  const int h = static_cast<int>(bgr_img.rows * scale);
  const int w = static_cast<int>(bgr_img.cols * scale);

  auto & slot = slots[slot_idx];
  // Only re-zero padding when the active letterbox region dimensions change.
  if (slot.prev_w != w || slot.prev_h != h) {
    slot.input_buf.setTo(cv::Scalar(0, 0, 0));
    slot.prev_w = w;
    slot.prev_h = h;
  }
  cv::resize(bgr_img, slot.input_buf(cv::Rect(0, 0, w, h)), {w, h});

  slot.raw_img = raw_img;
  slot.timestamp = timestamp;
  slot.frame_count = frame_count;
  slot.scale = scale;
  return true;
}

void YOLOBase::PipelineState::reset()
{
  while (!pending.empty()) {
    const int idx = pending.front();
    pending.pop();
    try {
      slots[idx].request.wait();
    } catch (...) {
    }
    slots[idx].raw_img.release();
  }
}

std::vector<Armor> YOLOBase::detect(const cv::Mat & raw_img, int frame_count)
{
  if (!pipe_.pending.empty()) pipe_.reset();
  if (!pipe_.prepare_slot(0, raw_img, {}, frame_count)) return {};

  auto & slot = pipe_.slots[0];
  ov::InferRequest req =
    pipe_.reuse_infer_request ? slot.request : pipe_.compiled_model.create_infer_request();
  if (!pipe_.reuse_infer_request) req.set_input_tensor(slot.input_tensor);
  req.infer();

  auto output_tensor = req.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());

  auto armors = parse(slot.scale, output, slot.raw_img, frame_count);
  slot.raw_img.release();
  return armors;
}

bool YOLOBase::submit_async(
  const cv::Mat & img, std::chrono::steady_clock::time_point timestamp, int frame_count)
{
  if (pipe_.pending.size() >= pipe_.slots.size()) return false;
  const int slot_idx = pipe_.pending.empty() ? 0 : (1 - pipe_.pending.back());

  const auto t0 = std::chrono::steady_clock::now();
  if (!pipe_.prepare_slot(slot_idx, img, timestamp, frame_count)) return false;

  auto & slot = pipe_.slots[slot_idx];
  slot.request.set_input_tensor(slot.input_tensor);
  slot.request.start_async();
  const auto t1 = std::chrono::steady_clock::now();
  slot.submit_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  pipe_.pending.push(slot_idx);
  return true;
}

std::optional<AsyncDetectionResult> YOLOBase::pop_async()
{
  if (pipe_.pending.empty()) return std::nullopt;
  const int slot_idx = pipe_.pending.front();
  pipe_.pending.pop();

  auto & slot = pipe_.slots[slot_idx];
  const auto t0 = std::chrono::steady_clock::now();
  slot.request.wait();

  auto output_tensor = slot.request.get_output_tensor();
  auto output_shape = output_tensor.get_shape();
  cv::Mat output(output_shape[1], output_shape[2], CV_32F, output_tensor.data());

  AsyncDetectionResult res;
  res.img = std::move(slot.raw_img);
  slot.raw_img.release();
  res.timestamp = slot.timestamp;
  res.frame_count = slot.frame_count;
  res.armors = parse(slot.scale, output, res.img, res.frame_count);
  const auto t1 = std::chrono::steady_clock::now();
  res.yolo_ms = slot.submit_ms + std::chrono::duration<double, std::milli>(t1 - t0).count();
  return res;
}

std::size_t YOLOBase::async_pending() const { return pipe_.pending.size(); }

void YOLOBase::reset_async() { pipe_.reset(); }

YOLO::YOLO(const std::string & config_path, bool debug)
{
  auto yaml = YAML::LoadFile(config_path);
  auto yolo_name = yaml["yolo_name"].as<std::string>();

  if (yolo_name == "yolov8") {
    yolo_ = std::make_unique<YOLOV8>(config_path, debug);
  } else if (yolo_name == "yolo11") {
    yolo_ = std::make_unique<YOLO11>(config_path, debug);
  } else if (yolo_name == "yolov5") {
    yolo_ = std::make_unique<YOLOV5>(config_path, debug);
  } else {
    throw std::runtime_error("Unknown yolo name: " + yolo_name + "!");
  }
}

std::vector<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  return yolo_->detect(img, frame_count);
}

bool YOLO::submit_async(
  const cv::Mat & img, std::chrono::steady_clock::time_point timestamp, int frame_count)
{
  return yolo_->submit_async(img, timestamp, frame_count);
}

std::optional<AsyncDetectionResult> YOLO::pop_async() { return yolo_->pop_async(); }

std::size_t YOLO::async_pending() const { return yolo_->async_pending(); }

void YOLO::reset_async() { yolo_->reset_async(); }

}  // namespace auto_aim
