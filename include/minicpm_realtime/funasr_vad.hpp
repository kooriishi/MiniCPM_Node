#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace minicpm_realtime {

// Thin owner around the same offline FSMN-VAD buffer API used by voicews.
// Input is fixed to the AEC contract: 16 kHz, mono, PCM16, 10 ms frames.
class FunAsrVad {
 public:
  FunAsrVad(const std::string& model_path, int window_ms);
  ~FunAsrVad();

  FunAsrVad(const FunAsrVad&) = delete;
  FunAsrVad& operator=(const FunAsrVad&) = delete;

  bool detect(const std::int16_t* samples, std::size_t sample_count);
  void reset();

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace minicpm_realtime
