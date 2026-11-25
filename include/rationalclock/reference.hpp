#pragma once

#include "rationalclock/types.hpp"
#include <vector>

namespace rationalclock {

AudioBlock slow_reference(const AudioBlock& input, Rate rate, KernelSpec spec,
                          bool include_tail);
double max_abs_error(const AudioBlock& a, const AudioBlock& b);
std::vector<SpectrumPoint> spectrum(const std::vector<float>& mono,
                                    double sample_rate,
                                    const std::vector<double>& frequencies);
AudioBlock make_sine(std::uint32_t channels, std::uint64_t frames,
                     double sample_rate, const std::vector<double>& frequencies,
                     double amplitude = 0.8);

} // namespace rationalclock

