#pragma once

#include "rationalclock/types.hpp"
#include <vector>

namespace rationalclock {

AudioBlock slow_reference(const AudioBlock& input, Rate rate, KernelSpec spec,
                          bool include_tail);
// Independent sample-by-sample oracle for ordinal-keyed scheduled rate
// changes. Implements the same boundary contract as Resampler: an entry at
// ordinal K selects the new rate/kernel for output frame K (the coordinate
// of that frame was accumulated with the previous generation's step).
AudioBlock slow_reference_scheduled(const AudioBlock& input, Rate initial_rate,
                                    KernelSpec spec,
                                    const std::vector<RateScheduleEntry>& schedule,
                                    bool include_tail);
double max_abs_error(const AudioBlock& a, const AudioBlock& b);
std::vector<SpectrumPoint> spectrum(const std::vector<float>& mono,
                                    double sample_rate,
                                    const std::vector<double>& frequencies);
AudioBlock make_sine(std::uint32_t channels, std::uint64_t frames,
                     double sample_rate, const std::vector<double>& frequencies,
                     double amplitude = 0.8);

} // namespace rationalclock

