#include "minicpm_realtime/base64.hpp"

#include <array>
#include <stdexcept>

namespace minicpm_realtime {
namespace {

constexpr char kAlphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

const std::array<int, 256>& decodeTable() {
  static const std::array<int, 256> table = [] {
    std::array<int, 256> result{};
    result.fill(-1); 
    for (int i = 0; i < 64; ++i) {
      result[static_cast<unsigned char>(kAlphabet[i])] = i;
    }
    return result;
  }();
  return table;
}

}  // namespace

std::string base64Encode(const std::uint8_t* data, std::size_t size) {
  if (data == nullptr && size != 0U) {
    throw std::invalid_argument("base64Encode received a null data pointer");
  }
  std::string output;
  output.reserve(((size + 2U) / 3U) * 4U);
  for (std::size_t i = 0; i < size; i += 3U) {
    const std::uint32_t a = data[i];
    const std::uint32_t b = i + 1U < size ? data[i + 1U] : 0U;
    const std::uint32_t c = i + 2U < size ? data[i + 2U] : 0U;
    const std::uint32_t packed = (a << 16U) | (b << 8U) | c;
    output.push_back(kAlphabet[(packed >> 18U) & 0x3fU]);
    output.push_back(kAlphabet[(packed >> 12U) & 0x3fU]);
    output.push_back(i + 1U < size ? kAlphabet[(packed >> 6U) & 0x3fU] : '=');
    output.push_back(i + 2U < size ? kAlphabet[packed & 0x3fU] : '=');
  }
  return output;
}

std::vector<std::uint8_t> base64Decode(const std::string& encoded) {
  std::vector<std::uint8_t> output;
  output.reserve((encoded.size() / 4U) * 3U);
  std::uint32_t accumulator = 0;
  int bits = 0;
  bool saw_padding = false;
  for (const unsigned char character : encoded) {
    if (character == '=') {
      saw_padding = true;
      continue;
    }
    if (character == ' ' || character == '\n' || character == '\r' || character == '\t') {
      continue;
    }
    if (saw_padding) {
      throw std::invalid_argument("invalid base64: data follows padding");
    }
    const int value = decodeTable()[character];
    if (value < 0) {
      throw std::invalid_argument("invalid base64 character");
    }
    accumulator = (accumulator << 6U) | static_cast<std::uint32_t>(value);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      output.push_back(static_cast<std::uint8_t>((accumulator >> bits) & 0xffU));
    }
  }
  return output;
}

}  // namespace minicpm_realtime
