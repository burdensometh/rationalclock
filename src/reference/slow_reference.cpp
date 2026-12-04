#include "rationalclock/reference.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/timeline.hpp"
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace rationalclock {
namespace { constexpr double pi=3.1415926535897932384626433832795; }

AudioBlock slow_reference(const AudioBlock& input, Rate rate, KernelSpec spec, bool include_tail) {
  input.validate(); PolyphaseKernel kernel(spec,rate); Timeline timeline(rate); std::vector<float> out;
  const auto half=static_cast<std::int64_t>(spec.taps/2);
  while(true){auto p=timeline.position();if(include_tail){if(p.frame-half>=static_cast<std::int64_t>(input.frames))break;}else if(p.frame>=static_cast<std::int64_t>(input.frames))break;
    const auto& row=kernel.phase(kernel.nearest_phase(p.fraction_num,p.fraction_den));
    for(std::uint32_t c=0;c<input.channels;++c){double sum=0;for(std::size_t i=0;i<row.size();++i){auto f=p.frame+static_cast<std::int64_t>(i)-half;if(f>=0&&f<static_cast<std::int64_t>(input.frames))sum+=input.at(f,c)*row[i];}out.push_back(static_cast<float>(sum));}
    timeline.advance();
  }
  return AudioBlock::interleaved(input.channels,std::move(out));
}

AudioBlock slow_reference_scheduled(const AudioBlock& input, Rate initial_rate, KernelSpec spec,
                                    const std::vector<RateScheduleEntry>& schedule,
                                    bool include_tail) {
  input.validate(); initial_rate.validate(); spec.validate();
  std::vector<RateScheduleEntry> plan = schedule;
  for (auto& e : plan) e.validate();
  std::sort(plan.begin(), plan.end(), [](const RateScheduleEntry& a, const RateScheduleEntry& b) {
    return a.at_output < b.at_output;
  });
  for (std::size_t i = 1; i < plan.size(); ++i)
    if (plan[i - 1].at_output == plan[i].at_output)
      throw Error("scheduled reference received duplicate output ordinal");

  Timeline timeline(initial_rate);
  std::vector<std::uint32_t> kernel_rates;
  std::vector<PolyphaseKernel> kernels;
  auto kernel_for = [&](std::uint32_t output_hz) -> PolyphaseKernel& {
    for (std::size_t i = 0; i < kernel_rates.size(); ++i)
      if (kernel_rates[i] == output_hz) return kernels[i];
    kernel_rates.push_back(output_hz);
    kernels.emplace_back(spec, Rate{initial_rate.input_hz, output_hz});
    return kernels.back();
  };

  std::vector<float> out;
  const auto half = static_cast<std::int64_t>(spec.taps / 2);
  std::uint64_t ordinal = 0;
  std::size_t cursor = 0;
  while (true) {
    // Convention A: the entry at this ordinal selects the new generation
    // before the boundary frame is computed.
    if (cursor < plan.size() && plan[cursor].at_output == ordinal) {
      timeline.switch_output_rate(plan[cursor].output_hz);
      ++cursor;
    }
    PolyphaseKernel& kernel = kernel_for(timeline.rate().output_hz);
    auto p = timeline.position();
    if (include_tail) {
      if (p.frame - half >= static_cast<std::int64_t>(input.frames)) break;
    } else if (p.frame >= static_cast<std::int64_t>(input.frames)) {
      break;
    }
    const auto& row = kernel.phase(kernel.nearest_phase(p.fraction_num, p.fraction_den));
    for (std::uint32_t c = 0; c < input.channels; ++c) {
      double sum = 0.0;
      for (std::size_t i = 0; i < row.size(); ++i) {
        auto f = p.frame + static_cast<std::int64_t>(i) - half;
        if (f >= 0 && f < static_cast<std::int64_t>(input.frames))
          sum += input.at(f, c) * row[i];
      }
      out.push_back(static_cast<float>(sum));
    }
    timeline.advance();
    ++ordinal;
  }
  return AudioBlock::interleaved(input.channels, std::move(out));
}

double max_abs_error(const AudioBlock& a,const AudioBlock& b){a.validate();b.validate();if(a.channels!=b.channels||a.frames!=b.frames)throw Error("cannot compare audio with different shapes");double e=0;for(std::uint64_t f=0;f<a.frames;++f)for(std::uint32_t c=0;c<a.channels;++c)e=std::max(e,std::abs(static_cast<double>(a.at(f,c))-b.at(f,c)));return e;}

std::vector<SpectrumPoint> spectrum(const std::vector<float>& mono,double rate,const std::vector<double>& frequencies){if(rate<=0)throw Error("spectrum sample rate must be positive");std::vector<SpectrumPoint> out;for(double hz:frequencies){if(hz<0||hz>rate/2)throw Error("spectrum frequency outside Nyquist interval");double re=0,im=0;for(std::size_t n=0;n<mono.size();++n){double a=-2*pi*hz*n/rate;re+=mono[n]*std::cos(a);im+=mono[n]*std::sin(a);}double mag=mono.empty()?0:2*std::sqrt(re*re+im*im)/mono.size();out.push_back({hz,mag});}return out;}

AudioBlock make_sine(std::uint32_t channels,std::uint64_t frames,double rate,const std::vector<double>& freq,double amplitude){if(channels==0||freq.size()!=channels||rate<=0||amplitude<0||amplitude>1)throw Error("invalid sine fixture");std::vector<float> out;out.reserve(frames*channels);for(std::uint64_t f=0;f<frames;++f)for(std::uint32_t c=0;c<channels;++c)out.push_back(static_cast<float>(amplitude*std::sin(2*pi*freq[c]*f/rate)));return AudioBlock::interleaved(channels,std::move(out));}

} // namespace rationalclock

