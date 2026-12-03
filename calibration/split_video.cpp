#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "tools/exiter.hpp"

namespace fs = std::filesystem;

namespace
{
const char * keys =
  "{help h usage ? |                              | 输出命令行参数说明 }"
  "{start-index s  | 0                            | 视频起始帧下标（从0开始） }"
  "{end-index e    |                              | 视频结束帧下标（含该帧，默认到末尾） }"
  "{output-path p  | records/Big/2024-05-14_11-6-26 | 输出avi和txt文件的公共路径前缀 }"
  "{no-preview     |                              | 批量裁剪，不显示预览窗口 }"
  "{@input-path    |                              | 输入avi和txt文件的公共路径前缀 }";

// Keep previous outputs recoverable while exposing the live text file to preview users.
class ClipOutputs
{
public:
  explicit ClipOutputs(const std::string & prefix)
  : paths{prefix + ".avi", prefix + ".txt"}, backup_dir(prefix + ".split-video-backup")
  {
    if (!fs::create_directory(backup_dir)) {
      throw std::runtime_error("Output already in use or awaiting recovery: " + backup_dir.string());
    }
  }

  void prepare(const std::array<fs::path, 2> & inputs)
  {
    for (const auto & path : paths) {
      const auto status = fs::symlink_status(path);
      if (!fs::exists(status)) continue;
      if (!fs::is_regular_file(status) || fs::equivalent(path, inputs[0]) ||
          fs::equivalent(path, inputs[1])) {
        throw std::runtime_error("Cannot replace output: " + path.string());
      }
    }
    for (size_t i = 0; i < paths.size(); ++i) {
      if (fs::exists(paths[i])) fs::rename(paths[i], backup_dir / paths[i].filename());
      ++prepared;
    }
  }

  ~ClipOutputs()
  {
    bool clean = true;
    for (size_t i = 0; i < prepared; ++i) {
      std::error_code ec;
      const auto backup = backup_dir / paths[i].filename();
      if (committed) {
        fs::remove(backup, ec);
      } else {
        const bool has_backup = fs::exists(backup, ec);
        if (!ec) {
          if (has_backup) fs::rename(backup, paths[i], ec);
          else fs::remove(paths[i], ec);
        }
      }
      if (ec) clean = false;
    }
    std::error_code ec;
    if (clean) fs::remove(backup_dir, ec);
    if (!clean || ec) std::cerr << "Check saved outputs in " << backup_dir << '\n';
  }

  const std::array<fs::path, 2> paths;
  bool committed = false;

private:
  const fs::path backup_dir;
  size_t prepared = 0;
};

int read_index(const cv::CommandLineParser & cli, const char * key)
{
  const auto value = cli.get<std::string>(key);
  size_t parsed = 0;
  const int index = std::stoi(value, &parsed);
  if (parsed != value.size()) throw std::invalid_argument("Invalid frame index: " + value);
  return index;
}

void read_record(std::ifstream & text, std::string & line, int64_t frame)
{
  if (!std::getline(text, line) || line.find_first_not_of(" \t\r") == std::string::npos) {
    throw std::runtime_error("Missing text record at frame " + std::to_string(frame));
  }
}

void split_video(const std::string & input, const std::string & output, int start, int end, bool preview)
{
  const std::array<fs::path, 2> inputs{input + ".avi", input + ".txt"};
  cv::VideoCapture video(inputs[0].string());
  std::ifstream text(inputs[1]);
  if (!video.isOpened() || !text) throw std::runtime_error("Cannot open input pair: " + input);
  if (start && !video.set(cv::CAP_PROP_POS_FRAMES, start)) {
    throw std::runtime_error("Cannot seek to frame " + std::to_string(start));
  }
  std::string line;
  for (int i = 0; i < start; ++i) read_record(text, line, i);

  ClipOutputs outputs(output);
  outputs.prepare(inputs);
  const cv::Size size(video.get(cv::CAP_PROP_FRAME_WIDTH), video.get(cv::CAP_PROP_FRAME_HEIGHT));
  cv::VideoWriter writer(outputs.paths[0].string(), static_cast<int>(video.get(cv::CAP_PROP_FOURCC)),
                         video.get(cv::CAP_PROP_FPS), size);
  if (!writer.isOpened()) throw std::runtime_error("Cannot open output video: " + output);
  std::ofstream rows(outputs.paths[1]);
  rows.exceptions(std::ios::badbit | std::ios::failbit);

  tools::Exiter exiter;
  cv::Mat image;
  int64_t count = 0;
  for (int64_t frame = start; !exiter.exit() && (end < 0 || frame <= end); ++frame) {
    if (!video.read(image)) {
      if (!count || end >= 0 || text.peek() != std::char_traits<char>::eof() || text.bad()) {
        throw std::runtime_error("Missing video at frame " + std::to_string(frame));
      }
      break;
    }
    read_record(text, line, frame);
    writer.write(image);
    rows << line << '\n';
    ++count;

    if (preview) {
      rows.flush();
      cv::resize(image, image, cv::Size(image.cols * 0.8, image.rows * 0.8));
      cv::imshow("result", image);
      if (cv::waitKey(1) == 'q') break;
    }
  }
  if (preview) cv::destroyAllWindows();
  rows.close();
  writer.release();
  if (!preview && exiter.exit()) {
    throw std::runtime_error("Interrupted before completing clip: " + output);
  }
  if (!preview && end >= 0 && count != static_cast<int64_t>(end) - start + 1) {
    throw std::runtime_error("Incomplete clip before end frame " + std::to_string(end));
  }
  // VideoWriter exposes no write result. Check the frame count in the finalized AVI.
  cv::VideoCapture saved(outputs.paths[0].string());
  if (!count || !saved.isOpened() || saved.get(cv::CAP_PROP_FRAME_COUNT) != count) {
    throw std::runtime_error("Incomplete output video: " + output);
  }
  outputs.committed = true;
}
}  // namespace

int main(int argc, char * argv[])
{
  try {
    cv::CommandLineParser cli(argc, argv, keys);
    if (cli.has("help")) {
      cli.printMessage();
      return 0;
    }
    const auto input = cli.get<std::string>(0);
    const auto output = cli.get<std::string>("output-path");
    const int start = read_index(cli, "start-index");
    const bool has_end = cli.has("end-index");
    const int end = has_end ? read_index(cli, "end-index") : -1;
    if (!cli.check() || input.empty() || output.empty() || start < 0 || (has_end && end < start)) {
      cli.printErrors();
      throw std::runtime_error("Expected input and output prefixes and a valid inclusive frame range");
    }
    split_video(input, output, start, end, !cli.has("no-preview"));
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "split_video: " << error.what() << '\n';
    return 1;
  }
}
