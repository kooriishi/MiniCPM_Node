#include "minicpm_realtime/funasr_vad.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

std::uint32_t littleEndian32(const std::array<char, 4>& bytes) {
  return static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[0])) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[1])) << 8U) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[2])) << 16U) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(bytes[3])) << 24U);
}

std::vector<std::int16_t> loadWavPcm16(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("cannot open VAD example WAV");
  }
  std::array<char, 12> riff{};
  input.read(riff.data(), static_cast<std::streamsize>(riff.size()));
  if (!input || std::memcmp(riff.data(), "RIFF", 4) != 0 ||
      std::memcmp(riff.data() + 8, "WAVE", 4) != 0) {
    throw std::runtime_error("invalid WAV header");
  }
  while (input) {
    std::array<char, 4> chunk_id{};
    std::array<char, 4> size_bytes{};
    input.read(chunk_id.data(), 4);
    input.read(size_bytes.data(), 4);
    if (!input) {
      break;
    }
    const auto size = littleEndian32(size_bytes);
    if (std::memcmp(chunk_id.data(), "data", 4) == 0) {
      std::vector<std::int16_t> samples(size / sizeof(std::int16_t));
      input.read(reinterpret_cast<char*>(samples.data()),
                 static_cast<std::streamsize>(samples.size() * sizeof(std::int16_t)));
      if (!input) {
        throw std::runtime_error("truncated WAV data");
      }
      return samples;
    }
    input.seekg(static_cast<std::streamoff>(size + (size & 1U)), std::ios::cur);
  }
  throw std::runtime_error("WAV has no data chunk");
}

}  // namespace

int main() {
  try {
    minicpm_realtime::FunAsrVad vad(FUNASR_VAD_MODEL_DIR, 200);
    std::array<std::int16_t, 160> silence{};
    for (int i = 0; i < 30; ++i) {
      if (vad.detect(silence.data(), silence.size())) {
        throw std::runtime_error("VAD classified silence as speech");
      }
    }

    vad.reset();
    const auto example = loadWavPcm16(FUNASR_VAD_EXAMPLE_WAV);
    bool detected = false;
    for (std::size_t offset = 0; offset + 160U <= example.size(); offset += 160U) {
      if (vad.detect(example.data() + offset, 160U)) {
        detected = true;
        break;
      }
    }
    if (!detected) {
      throw std::runtime_error("VAD did not detect speech in its example WAV");
    }
    std::cout << "FunASR VAD model load, silence rejection, and speech detection passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
