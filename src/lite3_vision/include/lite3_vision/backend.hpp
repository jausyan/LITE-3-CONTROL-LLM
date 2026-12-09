#pragma once
#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace lite3_vision
{
// runs the network: blob [1,3,H,W] -> raw output tensor (3-D)
class Backend
{
public:
  virtual ~Backend() = default;
  virtual bool forward(const cv::Mat & blob, cv::Mat & out) = 0;
};

// "onnxruntime" (default, handles YOLOv8 exports) or "opencv" (cv::dnn, only simple exports)
std::unique_ptr<Backend> make_backend(const std::string & kind, const std::string & model_path);
}  // namespace lite3_vision
