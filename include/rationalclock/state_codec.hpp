#pragma once

#include "rationalclock/types.hpp"
#include <string>

namespace rationalclock {

std::string encode_state_v2(const StreamState& state);
// v3 carries the same extended generation/transition payload but labels the
// format version 3. Decoding accepts v1 (with the explicit v1 kernel), v2 and
// v3; the extended keys are optional so older v2 documents keep loading.
std::string encode_state_v3(const StreamState& state);
StreamState decode_state(const std::string& text, const KernelSpec& v1_kernel = {});
void save_state(const std::string& path, const StreamState& state);
StreamState load_state(const std::string& path, const KernelSpec& v1_kernel = {});

} // namespace rationalclock

