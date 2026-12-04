#include "rationalclock/kernel.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace rationalclock {
namespace {
constexpr double pi = 3.1415926535897932384626433832795;

double window_value(WindowKind kind, std::uint32_t i, std::uint32_t n) {
  if (n <= 1) return 1.0;
  const double x = 2.0 * pi * static_cast<double>(i) / static_cast<double>(n - 1);
  if (kind == WindowKind::Hann) return 0.5 - 0.5 * std::cos(x);
  return 0.42 - 0.5 * std::cos(x) + 0.08 * std::cos(2.0 * x);
}
}

void KernelSpec::validate() const {
  if (taps < 3 || taps > 4095) throw Error("kernel taps must be between 3 and 4095");
  if ((taps % 2) == 0) throw Error("kernel taps must be odd so the center is unambiguous");
  if (phases < 2 || phases > 65536) throw Error("kernel phases outside supported range");
  if (!(cutoff > 0.0 && cutoff <= 1.0)) throw Error("kernel cutoff must be in (0,1]");
}

std::string KernelSpec::identity() const {
  std::ostringstream out;
  out << "t" << taps << "-p" << phases << "-c" << std::fixed << std::setprecision(6)
      << cutoff << "-" << (window == WindowKind::Hann ? "hann" : "blackman");
  return out.str();
}

double sinc(double x) {
  if (std::abs(x) < 1e-14) return 1.0;
  const double a = pi * x;
  return std::sin(a) / a;
}

PolyphaseKernel::PolyphaseKernel(KernelSpec spec, Rate rate)
    : spec_(spec), rate_(rate) {
  spec_.validate();
  rate_.validate();
  const double anti_alias = std::min(1.0, static_cast<double>(rate.output_hz) /
                                            static_cast<double>(rate.input_hz));
  const double cutoff = spec_.cutoff * anti_alias;
  const auto half = static_cast<int>(spec_.taps / 2);
  table_.resize(spec_.phases);
  for (std::uint32_t p = 0; p < spec_.phases; ++p) {
    const double frac = static_cast<double>(p) / spec_.phases;
    auto& row = table_[p];
    row.resize(spec_.taps);
    double sum = 0.0;
    for (std::uint32_t i = 0; i < spec_.taps; ++i) {
      const double x = static_cast<double>(static_cast<int>(i) - half) - frac;
      row[i] = cutoff * sinc(cutoff * x) * window_value(spec_.window, i, spec_.taps);
      sum += row[i];
    }
    if (std::abs(sum) < 1e-15) throw Error("kernel normalization failed");
    for (double& v : row) v /= sum;
  }
}

const std::vector<double>& PolyphaseKernel::phase(std::uint32_t index) const {
  if (index >= table_.size()) throw Error("phase index out of range");
  return table_[index];
}

std::uint32_t PolyphaseKernel::nearest_phase(std::uint64_t numerator,
                                             std::uint64_t denominator) const {
  if (denominator == 0 || numerator >= denominator) throw Error("invalid fractional position");
  using Wide = unsigned __int128;
  Wide scaled = static_cast<Wide>(numerator) * spec_.phases;
  auto p = static_cast<std::uint64_t>((scaled + denominator / 2) / denominator);
  if (p == spec_.phases) p = spec_.phases - 1;
  return static_cast<std::uint32_t>(p);
}

PhaseSample PolyphaseKernel::locate(std::uint64_t numerator,
                                    std::uint64_t denominator) const {
  if (denominator == 0 || numerator >= denominator) throw Error("invalid fractional position");
  using Wide = unsigned __int128;
  // q = frac * phases, kept as an exact rational so chunk boundaries cannot
  // change which rows are selected or the blending weight.
  Wide scaled_num = static_cast<Wide>(numerator) * spec_.phases;
  const auto base = static_cast<std::uint64_t>(scaled_num / denominator);
  Wide remainder = scaled_num - static_cast<Wide>(base) * denominator;
  PhaseSample out;
  out.weight = static_cast<double>(remainder) / static_cast<double>(denominator);
  out.base_index = static_cast<std::uint32_t>(base);
  // At the last table row the following row does not exist on this center:
  // it is row 0 of the next input center (the fraction never reaches 1, so the
  // blend weight stays strictly below 1).
  out.center_shift = (base + 1 >= spec_.phases) ? 1u : 0u;
  return out;
}

std::vector<double> PolyphaseKernel::blend(const PhaseSample& sample) const {
  if (sample.base_index >= table_.size() || sample.weight < 0.0 ||
      sample.weight >= 1.0 || (sample.center_shift != 0 && sample.center_shift != 1)) {
    throw Error("invalid phase sample");
  }
  const auto taps = spec_.taps;
  const auto& low = table_[sample.base_index];
  std::vector<double> out(taps);
  const double w = sample.weight;
  if (sample.center_shift == 0) {
    const auto& high = table_[sample.base_index + 1];
    for (std::uint32_t i = 0; i < taps; ++i)
      out[i] = low[i] + w * (high[i] - low[i]);
  } else {
    // The limiting kernel at frac -> 1 is the row-0 shape evaluated one input
    // center later: h(i-half-1) = row0[i-1]. Row 0's last tap is the
    // zero-valued window edge, so the wrapped vector still sums to one.
    for (std::uint32_t i = 0; i < taps; ++i) {
      const double high = (i > 0) ? table_[0][i - 1] : 0.0;
      out[i] = low[i] + w * (high - low[i]);
    }
  }
  return out;
}

double PolyphaseKernel::response(double cycles) const {
  const auto& row = table_[0];
  const int half = static_cast<int>(spec_.taps / 2);
  double re = 0.0, im = 0.0;
  for (std::size_t i = 0; i < row.size(); ++i) {
    const double angle = -2.0 * pi * cycles * (static_cast<int>(i) - half);
    re += row[i] * std::cos(angle);
    im += row[i] * std::sin(angle);
  }
  return std::sqrt(re * re + im * im);
}

std::string PolyphaseKernel::identity() const { return spec_.identity() + "@" + rate_.text(); }

} // namespace rationalclock

