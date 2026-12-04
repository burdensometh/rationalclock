#pragma once

#include "rationalclock/types.hpp"
#include <vector>

namespace rationalclock {

class PolyphaseKernel {
public:
  PolyphaseKernel(KernelSpec spec, Rate rate);
  const KernelSpec& spec() const { return spec_; }
  const Rate& rate() const { return rate_; }
  const std::vector<double>& phase(std::uint32_t index) const;
  std::uint32_t nearest_phase(std::uint64_t numerator,
                              std::uint64_t denominator) const;
  double response(double cycles_per_input_sample) const;
  std::string identity() const;

private:
  KernelSpec spec_;
  Rate rate_;
  std::vector<std::vector<double>> table_;
};

double sinc(double x);

// Named quality tiers map to concrete, validated KernelSpec presets. They are
// convenience entry points; the transition machinery accepts any KernelSpec.
KernelSpec quality_tier_spec(QualityTier tier);

} // namespace rationalclock

