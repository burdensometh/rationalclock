#include "rationalclock/reference.hpp"
#include "rationalclock/kernel.hpp"
#include "rationalclock/timeline.hpp"
#include <algorithm>
#include <cmath>

namespace rationalclock {
namespace { constexpr double pi=3.1415926535897932384626433832795; }

AudioBlock slow_reference(const AudioBlock& input, Rate rate, KernelSpec spec, bool include_tail) {
  input.validate(); PolyphaseKernel kernel(spec,rate); Timeline timeline(rate); std::vector<float> out;
  const auto half=static_cast<std::int64_t>(spec.taps/2);
  while(true){auto p=timeline.position();
    const auto sample=kernel.locate(p.fraction_num,p.fraction_den);
    const auto center=p.frame+static_cast<std::int64_t>(sample.center_shift);
    if(include_tail){if(center-half>=static_cast<std::int64_t>(input.frames))break;}
    else if(center>=static_cast<std::int64_t>(input.frames))break;
    const auto row=kernel.blend(sample);
    for(std::uint32_t c=0;c<input.channels;++c){double sum=0;for(std::size_t i=0;i<row.size();++i){auto f=center+static_cast<std::int64_t>(i)-half;if(f>=0&&f<static_cast<std::int64_t>(input.frames))sum+=input.at(f,c)*row[i];}out.push_back(static_cast<float>(sum));}
    timeline.advance();
  }
  return AudioBlock::interleaved(input.channels,std::move(out));
}

double max_abs_error(const AudioBlock& a,const AudioBlock& b){a.validate();b.validate();if(a.channels!=b.channels||a.frames!=b.frames)throw Error("cannot compare audio with different shapes");double e=0;for(std::uint64_t f=0;f<a.frames;++f)for(std::uint32_t c=0;c<a.channels;++c)e=std::max(e,std::abs(static_cast<double>(a.at(f,c))-b.at(f,c)));return e;}

std::vector<SpectrumPoint> spectrum(const std::vector<float>& mono,double rate,const std::vector<double>& frequencies){if(rate<=0)throw Error("spectrum sample rate must be positive");std::vector<SpectrumPoint> out;for(double hz:frequencies){if(hz<0||hz>rate/2)throw Error("spectrum frequency outside Nyquist interval");double re=0,im=0;for(std::size_t n=0;n<mono.size();++n){double a=-2*pi*hz*n/rate;re+=mono[n]*std::cos(a);im+=mono[n]*std::sin(a);}double mag=mono.empty()?0:2*std::sqrt(re*re+im*im)/mono.size();out.push_back({hz,mag});}return out;}

AudioBlock make_sine(std::uint32_t channels,std::uint64_t frames,double rate,const std::vector<double>& freq,double amplitude){if(channels==0||freq.size()!=channels||rate<=0||amplitude<0||amplitude>1)throw Error("invalid sine fixture");std::vector<float> out;out.reserve(frames*channels);for(std::uint64_t f=0;f<frames;++f)for(std::uint32_t c=0;c<channels;++c)out.push_back(static_cast<float>(amplitude*std::sin(2*pi*freq[c]*f/rate)));return AudioBlock::interleaved(channels,std::move(out));}

} // namespace rationalclock

