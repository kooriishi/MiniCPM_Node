#include "minicpm_realtime/funasr_vad.hpp"

#include <funasrruntime.h>

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace minicpm_realtime {
namespace {
constexpr int kSampleRate = 16000;
constexpr int kMinimumWindowMs = 100;
}  // namespace

class FunAsrVad::Impl {
 public:
  Impl(std::string model_path, int window_ms)
      : window_samples_(static_cast<std::size_t>(window_ms) * kSampleRate / 1000U) {
    if (model_path.empty() || window_ms < kMinimumWindowMs) {
      throw std::invalid_argument("FunASR VAD needs a model path and window >= 100 ms");
    }
    std::map<std::string, std::string> paths;
    paths["model-dir"] = std::move(model_path);
    paths["quantize"] = "false";
    handle_ = FsmnVadInit(paths, 1);
    if (handle_ == nullptr) {
      throw std::runtime_error("FsmnVadInit failed");
    }
    window_.reserve(window_samples_);
  }

  ~Impl() {
    if (handle_ != nullptr) {
      FsmnVadUninit(handle_);
    }
  }

  bool detect(const std::int16_t* samples, std::size_t sample_count) {
    if (samples == nullptr && sample_count != 0U) {
      throw std::invalid_argument("null VAD samples");
    }
    window_.insert(window_.end(), samples, samples + sample_count);
    if (window_.size() > window_samples_) {
      window_.erase(window_.begin(),
                    window_.begin() + static_cast<std::ptrdiff_t>(
                                          window_.size() - window_samples_));
    }
    if (window_.size() < static_cast<std::size_t>(kSampleRate / 10)) {
      return false;
    }

    FUNASR_RESULT result = FsmnVadInferBuffer(
        handle_, reinterpret_cast<const char*>(window_.data()),
        static_cast<int>(window_.size() * sizeof(std::int16_t)), nullptr, true,
        kSampleRate, "pcm");
    if (result == nullptr) {
      return false;
    }
    auto* segments = FsmnVadGetResult(result, 0);
    const bool speech = segments != nullptr && !segments->empty();
    FsmnVadFreeResult(result);
    return speech;
  }

  void reset() { window_.clear(); }

 private:
  FUNASR_HANDLE handle_ = nullptr;
  const std::size_t window_samples_;
  std::vector<std::int16_t> window_;
};

FunAsrVad::FunAsrVad(const std::string& model_path, int window_ms)
    : impl_(std::make_unique<Impl>(model_path, window_ms)) {}

FunAsrVad::~FunAsrVad() = default;

bool FunAsrVad::detect(const std::int16_t* samples, std::size_t sample_count) {
  return impl_->detect(samples, sample_count);
}

void FunAsrVad::reset() { impl_->reset(); }

}  // namespace minicpm_realtime
