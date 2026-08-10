#pragma once

#include <array>
#include <cstdint>
#include <memory>

namespace minicpm_realtime {

inline constexpr int kAecSampleRate = 16000;
inline constexpr int kAecFrameMs = 10;
inline constexpr std::size_t kAecFrameSamples = 160;
using AecFrame = std::array<std::int16_t, kAecFrameSamples>;

class WebRtcAec {
 public:
  explicit WebRtcAec(int stream_delay_ms);
  ~WebRtcAec();

  WebRtcAec(const WebRtcAec&) = delete;
  WebRtcAec& operator=(const WebRtcAec&) = delete;

  AecFrame process(const AecFrame& render, const AecFrame& capture);
  void reset();

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace minicpm_realtime
