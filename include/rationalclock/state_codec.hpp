#pragma once

#include "rationalclock/types.hpp"
#include <string>

namespace rationalclock {

std::string encode_state_v2(const StreamState& state);
StreamState decode_state(const std::string& text, const KernelSpec& v1_kernel = {});
void save_state(const std::string& path, const StreamState& state);
StreamState load_state(const std::string& path, const KernelSpec& v1_kernel = {});

} // namespace rationalclock

