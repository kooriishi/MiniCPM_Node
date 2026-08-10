#include "minicpm_realtime/audio_utils.hpp"

#include <speex/speex_resampler.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace minicpm_realtime {
namespace {

std::int16_t readS16Le(const std::uint8_t* bytes) {
  const auto value = static_cast<std::uint16_t>(bytes[0]) | (static_cast<std::uint16_t>(bytes[1]) << 8U);
  return static_cast<std::int16_t>(value);
}

float readF32Le(const std::uint8_t* bytes) {
  std::uint32_t value = static_cast<std::uint32_t>(bytes[0]) |
                        (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                        (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                        (static_cast<std::uint32_t>(bytes[3]) << 24U);
  float sample = 0.0F;
  std::memcpy(&sample, &value, sizeof(sample));
  return std::isfinite(sample) ? sample : 0.0F;
}

}  // namespace

std::vector<std::int16_t> decodeToMonoPcm16(const std::vector<std::uint8_t>& data,const std::string& encoding, unsigned int channels) {

  if (channels == 0U) {
    throw std::invalid_argument("audio channels must be greater than zero");
  }
  const std::size_t bytes_per_sample = encoding == "pcm_s16le" ? 2U : encoding == "pcm_f32le" ? 4U : 0U;

  if (bytes_per_sample == 0U) {
    throw std::invalid_argument("unsupported audio encoding: " + encoding);
  }
  const std::size_t frame_bytes = bytes_per_sample * channels;
  if (data.size() % frame_bytes != 0U) {
    throw std::invalid_argument("audio byte count is not aligned to complete frames");
  }

  const std::size_t frames = data.size() / frame_bytes;
  std::vector<std::int16_t> output(frames);
  for (std::size_t frame = 0; frame < frames; ++frame) {
    double sum = 0.0;
    for (unsigned int channel = 0; channel < channels; ++channel) {
      const auto* source = data.data() + frame * frame_bytes + channel * bytes_per_sample;
      if (encoding == "pcm_s16le") {
        sum += readS16Le(source);
      } else {
        const float sample = std::clamp(readF32Le(source), -1.0F, 1.0F);
        sum += sample * 32767.0F;
      }
    }
    const double mono = sum / static_cast<double>(channels);
    output[frame] = static_cast<std::int16_t>(std::clamp(
        std::lround(mono),
        static_cast<long>(std::numeric_limits<std::int16_t>::min()),
        static_cast<long>(std::numeric_limits<std::int16_t>::max())));
  }
  return output;
}

std::vector<std::uint8_t> pcm16ToBytes(const std::int16_t* samples, std::size_t count) {
  std::vector<std::uint8_t> output(count * 2U);
  for (std::size_t i = 0; i < count; ++i) {
    const auto value = static_cast<std::uint16_t>(samples[i]);
    output[2U * i] = static_cast<std::uint8_t>(value & 0xffU);
    output[2U * i + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xffU);
  }
  return output;
}

std::vector<std::uint8_t> float32ToBytes(const float* samples, std::size_t count) {
  static_assert(sizeof(float) == 4U, "MiniCPM protocol requires 32-bit float");
  std::vector<std::uint8_t> output(count * sizeof(float));
  for (std::size_t i = 0; i < count; ++i) {
    std::uint32_t value = 0;
    std::memcpy(&value, &samples[i], sizeof(value));
    output[4U * i] = static_cast<std::uint8_t>(value & 0xffU);
    output[4U * i + 1U] = static_cast<std::uint8_t>((value >> 8U) & 0xffU);
    output[4U * i + 2U] = static_cast<std::uint8_t>((value >> 16U) & 0xffU);
    output[4U * i + 3U] = static_cast<std::uint8_t>((value >> 24U) & 0xffU);
  }
  return output;
}

StreamingResampler::StreamingResampler(int input_rate, int output_rate)
    : input_rate_(input_rate), output_rate_(output_rate) {
  if (input_rate_ <= 0 || output_rate_ <= 0) {
    throw std::invalid_argument("resampler rates must be positive");
  }
  if (input_rate_ == output_rate_) {
    return;
  }
  int error = RESAMPLER_ERR_SUCCESS;
  state_ = speex_resampler_init(
      1, static_cast<spx_uint32_t>(input_rate_),
      static_cast<spx_uint32_t>(output_rate_),
      SPEEX_RESAMPLER_QUALITY_DEFAULT, &error);
  if (state_ == nullptr || error != RESAMPLER_ERR_SUCCESS) {
    throw std::runtime_error(std::string("failed to create Speex resampler: ") + speex_resampler_strerror(error));
  }
  speex_resampler_skip_zeros(state_);
}

StreamingResampler::~StreamingResampler() {
  if (state_ != nullptr) {
    speex_resampler_destroy(state_);
  }
}

std::vector<std::int16_t> StreamingResampler::process(const std::int16_t* input, std::size_t count) {
  if (count == 0U) {
    return {};
  }
  if (input == nullptr) {
    throw std::invalid_argument("resampler received null input");
  }
  if (state_ == nullptr) {
    return {input, input + count};
  }

  const auto estimate = static_cast<std::size_t>(std::ceil(static_cast<double>(count) * output_rate_ / input_rate_));
  std::vector<std::int16_t> output(estimate + 64U);
  spx_uint32_t input_count = static_cast<spx_uint32_t>(count);
  spx_uint32_t output_count = static_cast<spx_uint32_t>(output.size());
  const int status = speex_resampler_process_int(state_, 0, reinterpret_cast<const spx_int16_t*>(input), &input_count,
      reinterpret_cast<spx_int16_t*>(output.data()), &output_count);

  if (status != RESAMPLER_ERR_SUCCESS || input_count != count) {
    throw std::runtime_error(std::string("Speex resampling failed: ") + speex_resampler_strerror(status));
  }
  output.resize(output_count);
  return output;
}

}  // namespace minicpm_realtime
