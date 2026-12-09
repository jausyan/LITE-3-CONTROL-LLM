#pragma once
#include <string>
#include <vector>

#include <memory>

#include <opencv2/dnn.hpp>

#include "lite3_vision/backend.hpp"
#include "lite3_vision/types.hpp"

namespace lite3_vision
{
struct DetectorConfig
{
  std::string model_path;
  std::string backend{"onnxruntime"};
  int input_w{320}, input_h{320};
  bool letterbox{true};
  float conf{0.4f}, nms{0.45f};
};

// frame -> square-ish network input (keeps the aspect ratio when letterbox is on)
cv::Mat make_input(const cv::Mat & frame, const DetectorConfig & c, Letterbox & lb);

// YOLOv8 output [1, 4+classes, N] (or transposed) -> detections in frame pixels, after NMS
std::vector<Detection> decode_yolo(
  const cv::Mat & out, const cv::Size & frame, const DetectorConfig & c, const Letterbox & lb);

class Detector
{
public:
  explicit Detector(const DetectorConfig & c);
  std::vector<Detection> infer(const cv::Mat & frame);

private:
  DetectorConfig cfg_;
  std::unique_ptr<Backend> backend_;
};
}  // namespace lite3_vision
