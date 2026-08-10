#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace minicpm_realtime {

std::string base64Encode(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> base64Decode(const std::string& encoded);

}  // namespace minicpm_realtime
