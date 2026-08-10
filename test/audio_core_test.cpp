#include "minicpm_realtime/audio_utils.hpp"
#include "minicpm_realtime/base64.hpp"
#include "minicpm_realtime/webrtc_aec.hpp"

#include <algorithm>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace {

bool expect(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
  }
  return condition;
}

}  // namespace

int main() {
  bool ok = true;

  const std::string source = "MiniCPM AEC";
  const auto encoded = minicpm_realtime::base64Encode(
      reinterpret_cast<const std::uint8_t*>(source.data()), source.size());
  const auto decoded = minicpm_realtime::base64Decode(encoded);
  ok &= expect(
      std::string(decoded.begin(), decoded.end()) == source,
      "Base64 round trip");
  ok &= expect(
      minicpm_realtime::base64Encode(
          reinterpret_cast<const std::uint8_t*>("M"), 1U) == "TQ==",
      "Base64 padding");

  const std::vector<std::uint8_t> stereo_s16 = {
      0xe8, 0x03, 0x18, 0xfc,  // +1000, -1000 -> 0
      0xd0, 0x07, 0xd0, 0x07,  // +2000, +2000 -> +2000
  };
  const auto mono = minicpm_realtime::decodeToMonoPcm16(
      stereo_s16, "pcm_s16le", 2U);
  ok &= expect(mono.size() == 2U && mono[0] == 0 && mono[1] == 2000,
               "PCM16 stereo downmix");

  std::vector<std::int16_t> zeros_48k(480U, 0);
  minicpm_realtime::StreamingResampler resampler(48000, 16000);
  std::size_t resampled_samples = 0U;
  for (int frame = 0; frame < 10; ++frame) {
    resampled_samples +=
        resampler.process(zeros_48k.data(), zeros_48k.size()).size();
  }
  ok &= expect(
      resampled_samples >= 1500U && resampled_samples <= 1700U,
      "48 kHz to 16 kHz streaming resample output size over 100 ms");

  minicpm_realtime::WebRtcAec aec(20);
  minicpm_realtime::AecFrame silence{};
  const auto clean = aec.process(silence, silence);
  ok &= expect(
      std::all_of(clean.begin(), clean.end(), [](std::int16_t sample) {
        return sample == 0;
      }),
      "WebRTC AEC silence processing");

  if (ok) {
    std::cout << "audio_core_test: PASS\n";
    return 0;
  }
  return 1;
}
