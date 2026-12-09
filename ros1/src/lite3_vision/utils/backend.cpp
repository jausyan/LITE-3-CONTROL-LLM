#include "lite3_vision/backend.hpp"

#include <stdexcept>

#include <opencv2/dnn.hpp>

#ifdef LITE3_ORT
#include <onnxruntime_cxx_api.h>
#endif

namespace lite3_vision
{
namespace
{
class OpenCvBackend : public Backend
{
public:
  explicit OpenCvBackend(const std::string & path) : net_(cv::dnn::readNetFromONNX(path)) {}
  bool forward(const cv::Mat & blob, cv::Mat & out) override
  {
    net_.setInput(blob);
    std::vector<cv::Mat> outs;
    net_.forward(outs, net_.getUnconnectedOutLayersNames());
    if (outs.empty()) {return false;}
    out = outs[0];
    return true;
  }

private:
  cv::dnn::Net net_;
};

#ifdef LITE3_ORT
class OrtBackend : public Backend
{
public:
  explicit OrtBackend(const std::string & path)
  : env_(ORT_LOGGING_LEVEL_WARNING, "lite3"), session_(nullptr)
  {
    Ort::SessionOptions opt;
    opt.SetIntraOpNumThreads(2);
    opt.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = Ort::Session(env_, path.c_str(), opt);
  }

  bool forward(const cv::Mat & blob, cv::Mat & out) override
  {
    std::vector<int64_t> shape(blob.size.p, blob.size.p + blob.dims);
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value in = Ort::Value::CreateTensor<float>(
      mem, const_cast<float *>(blob.ptr<float>()), blob.total(), shape.data(), shape.size());
    const char * in_names[] = {"images"};
    const char * out_names[] = {"output0"};
    auto res = session_.Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, 1);
    auto info = res[0].GetTensorTypeAndShapeInfo();
    auto d = info.GetShape();
    if (d.size() != 3) {return false;}
    int dims[3] = {static_cast<int>(d[0]), static_cast<int>(d[1]), static_cast<int>(d[2])};
    out = cv::Mat(3, dims, CV_32F, res[0].GetTensorMutableData<float>()).clone();
    return true;
  }

private:
  Ort::Env env_;
  Ort::Session session_;
};
#endif
}  // namespace

std::unique_ptr<Backend> make_backend(const std::string & kind, const std::string & path)
{
  if (kind == "opencv") {return std::unique_ptr<Backend>(new OpenCvBackend(path));}
#ifdef LITE3_ORT
  if (kind == "onnxruntime") {return std::unique_ptr<Backend>(new OrtBackend(path));}
#endif
  throw std::runtime_error("backend '" + kind + "' not available in this build");
}
}  // namespace lite3_vision
