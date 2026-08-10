#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

struct SpeexResamplerState_;

namespace minicpm_realtime {

std::vector<std::int16_t> decodeToMonoPcm16(
    const std::vector<std::uint8_t>& data,
    const std::string& encoding,
    unsigned int channels);

std::vector<std::uint8_t> pcm16ToBytes(const std::int16_t* samples, std::size_t count);
std::vector<std::uint8_t> float32ToBytes(const float* samples, std::size_t count);

class StreamingResampler {
 public:
  StreamingResampler(int input_rate, int output_rate);
  ~StreamingResampler();

  StreamingResampler(const StreamingResampler&) = delete;
  StreamingResampler& operator=(const StreamingResampler&) = delete;

  std::vector<std::int16_t> process(const std::int16_t* input, std::size_t count);

 private:
  int input_rate_;
  int output_rate_;
  SpeexResamplerState_* state_ = nullptr;
};

}  // namespace minicpm_realtime
