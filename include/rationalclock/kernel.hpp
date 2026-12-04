#pragma once

#include "rationalclock/types.hpp"
#include <vector>

namespace rationalclock {

// Exact placement of an output fraction inside the continuous phase table.
struct PhaseSample {
  std::uint32_t base_index{0};   // floor(frac * phases), always in [0, phases-1]
  std::uint32_t center_shift{0}; // 1 when the blend wraps to the next input center
  double weight{0.0};            // weight of the following row, in [0, 1)
};

class PolyphaseKernel {
public:
  PolyphaseKernel(KernelSpec spec, Rate rate);
  const KernelSpec& spec() const { return spec_; }
  const Rate& rate() const { return rate_; }
  const std::vector<double>& phase(std::uint32_t index) const;
  std::uint32_t nearest_phase(std::uint64_t numerator,
                              std::uint64_t denominator) const;
  // Locate an exact rational fraction without quantizing it.
  PhaseSample locate(std::uint64_t numerator, std::uint64_t denominator) const;
  // Linearly interpolate the two neighboring phase rows. At the table boundary
  // the following row is row 0 applied at the next input center, so the blended
  // kernel stays continuous across fractions and its coefficients still sum to 1.
  std::vector<double> blend(const PhaseSample& sample) const;
  double response(double cycles_per_input_sample) const;
  std::string identity() const;

private:
  KernelSpec spec_;
  Rate rate_;
  std::vector<std::vector<double>> table_;
};

double sinc(double x);

} // namespace rationalclock

