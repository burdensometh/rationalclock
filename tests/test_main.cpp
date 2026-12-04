#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

using namespace rationalclock;
namespace {
int failures=0;
#define CHECK(x) do{if(!(x)){std::cerr<<"FAIL "<<__FILE__<<":"<<__LINE__<<" "#x"\n";++failures;}}while(0)

AudioBlock collect(Resampler& r,std::size_t n=29){std::vector<float> out;std::uint32_t ch=r.snapshot().buffer.channels;for(int guard=0;!r.finished()&&guard<100000;++guard){auto b=r.pull(n);out.insert(out.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!r.finished())throw Error("no progress while collecting");}CHECK(r.finished());return AudioBlock::interleaved(ch,std::move(out));}

void push_slices(Resampler& r,const AudioBlock& in,const std::vector<std::uint64_t>& sizes){std::uint64_t at=0;std::size_t k=0;while(at<in.frames){auto n=std::min<std::uint64_t>(sizes[k++%sizes.size()],in.frames-at);std::vector<float> s;for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<in.channels;++c)s.push_back(in.at(at+f,c));r.push(AudioBlock::interleaved(in.channels,std::move(s)));while(true){auto b=r.pull(7);if(b.frames==0)break;}at+=n;}}

void test_chunk_reference(){auto in=make_sine(2,311,48000,{1100,7300});Resampler r(2,{48000,44100});std::vector<float> streamed;std::uint64_t at=0;for(auto n:{1u,2u,17u,3u,64u,5u,91u,128u}){if(at>=in.frames)break;n=static_cast<unsigned>(std::min<std::uint64_t>(n,in.frames-at));std::vector<float>s;for(std::uint64_t f=0;f<n;++f)for(unsigned c=0;c<2;++c)s.push_back(in.at(at+f,c));r.push(AudioBlock::interleaved(2,std::move(s)));auto b=r.pull(1000);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());at+=n;}if(at<in.frames){std::vector<float>s;for(;at<in.frames;++at)for(unsigned c=0;c<2;++c)s.push_back(in.at(at,c));r.push(AudioBlock::interleaved(2,std::move(s)));}r.begin_flush();while(!r.finished()){auto b=r.pull(13);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());}auto got=AudioBlock::interleaved(2,std::move(streamed));auto ref=slow_reference(in,{48000,44100},{},true);CHECK(got.frames==ref.frames);CHECK(max_abs_error(got,ref)<1e-6);}

void test_layout_equivalence(){auto in=make_sine(2,180,32000,{503,4001});std::vector<float> planar,mono0,mono1;for(unsigned c=0;c<2;++c)for(std::uint64_t f=0;f<in.frames;++f)planar.push_back(in.at(f,c));for(std::uint64_t f=0;f<in.frames;++f){mono0.push_back(in.at(f,0));mono1.push_back(in.at(f,1));}Resampler a(2,{32000,48000}),b(2,{32000,48000}),left(1,{32000,48000}),right(1,{32000,48000});a.push(in);b.push(AudioBlock::planar(2,in.frames,std::move(planar)));left.push(AudioBlock::interleaved(1,std::move(mono0)));right.push(AudioBlock::interleaved(1,std::move(mono1)));a.begin_flush();b.begin_flush();left.begin_flush();right.begin_flush();auto x=collect(a),y=collect(b),lx=collect(left),rx=collect(right);CHECK(x.frames==y.frames);CHECK(x.frames==lx.frames);CHECK(x.frames==rx.frames);CHECK(max_abs_error(x,y)==0.0);for(std::uint64_t f=0;f<x.frames;++f){CHECK(x.at(f,0)==lx.at(f,0));CHECK(x.at(f,1)==rx.at(f,0));}}

void test_snapshot_resume(){auto in=make_sine(1,240,48000,{991});Resampler uninterrupted(1,{48000,44100}),first(1,{48000,44100});std::vector<float> a(in.samples.begin(),in.samples.begin()+120),b(in.samples.begin()+120,in.samples.end());uninterrupted.push(in);uninterrupted.begin_flush();auto expected=collect(uninterrupted);first.push(AudioBlock::interleaved(1,a));auto prefix=first.pull(50);auto encoded=encode_state_v2(first.snapshot());Resampler restored(decode_state(encoded));restored.push(AudioBlock::interleaved(1,b));restored.begin_flush();auto suffix=collect(restored);std::vector<float> joined=prefix.samples;joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());auto actual=AudioBlock::interleaved(1,std::move(joined));CHECK(actual.frames==expected.frames);CHECK(max_abs_error(actual,expected)<1e-7);}

void test_flush_idempotent(){Resampler r(1,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann});r.push(AudioBlock::interleaved(1,{1,0,0,0}));r.begin_flush();r.begin_flush();auto x=collect(r,1);CHECK(x.frames==6);r.begin_flush();auto y=r.pull(10);CHECK(y.frames==0);}

void test_rate_switch_continuity(){Resampler r(1,{48000,48000});auto in=make_sine(1,500,48000,{1000});r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+250)));auto before=r.pull(180);auto p=r.timeline().position();r.change_output_rate(32000);auto q=r.timeline().position();CHECK(p.frame==q.frame&&p.fraction_num*q.fraction_den==q.fraction_num*p.fraction_den);r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin()+250,in.samples.end())));r.begin_flush();auto after=collect(r);CHECK(before.frames>0&&after.frames>0);CHECK(r.metrics().rate_changes==1);CHECK(r.metrics().emitted_output_frames==before.frames+after.frames);}

void test_v1_migration(){std::string v1="RATIONALCLOCK_STATE\nversion=1\ninput_hz=4\noutput_hz=3\nposition_num=4\nposition_den=3\noutput_count=1\nchannels=2\nbase_frame=0\ncommitted_frames=3\ninterleaved=1,10,2,20,3,30\n";auto s=decode_state(v1,KernelSpec{5,32,0.9,WindowKind::Hann});CHECK(s.version==2);CHECK(s.buffer.planes[0][1]==2);CHECK(s.buffer.planes[1][1]==20);CHECK(s.emitted_frames==1);}

void test_wav_roundtrip(){auto in=AudioBlock::interleaved(2,{-1,-.5f,0,.5f,1,.25f});std::string path="rationalclock-test.wav";write_wav_pcm16(path,44100,in);auto got=read_wav(path);CHECK(got.sample_rate==44100);CHECK(got.audio.frames==3);CHECK(std::abs(got.audio.at(1,1)-.5)<1e-4);CHECK(got.audio.at(0,0)==-1.0f);std::remove(path.c_str());}

void test_spectrum_and_alias(){auto tone=make_sine(1,4800,48000,{3000},.5);auto s=spectrum(tone.samples,48000,{3000,10000});CHECK(s[0].magnitude>.49&&s[0].magnitude<.51);CHECK(s[1].magnitude<1e-4);PolyphaseKernel down({},Rate{48000,16000});CHECK(down.response(.45)<.01);CHECK(down.response(.02)>.95);}

void test_errors(){bool threw=false;try{Resampler r(2,{48000,44100});r.push(AudioBlock::interleaved(1,{0}));}catch(const Error&){threw=true;}CHECK(threw);threw=false;try{quantize_pcm16(NAN);}catch(const Error&){threw=true;}CHECK(threw);}

double row_response(const std::vector<double>& row,double cycles){const int half=static_cast<int>(row.size()/2);constexpr double pi=3.14159265358979323846;double re=0,im=0;for(std::size_t i=0;i<row.size();++i){const double a=-2*pi*cycles*(static_cast<int>(i)-half);re+=row[i]*std::cos(a);im+=row[i]*std::sin(a);}return std::sqrt(re*re+im*im);}

AudioBlock run_chunked(const AudioBlock& in,Rate rate,KernelSpec spec,std::size_t pull,const std::vector<std::uint64_t>& chunks){
  Resampler r(in.channels,rate,spec);std::vector<float> all;std::uint64_t at=0;std::size_t k=0;
  while(at<in.frames){auto n=std::min<std::uint64_t>(chunks[k++%chunks.size()],in.frames-at);std::vector<float> s;
    for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<in.channels;++c)s.push_back(in.at(at+f,c));
    r.push(AudioBlock::interleaved(in.channels,std::move(s)));auto b=r.pull(pull);
    all.insert(all.end(),b.samples.begin(),b.samples.end());at+=n;}
  r.begin_flush();int guard=0;while(!r.finished()){if(++guard>1000000)throw Error("drain guard");auto b=r.pull(pull);all.insert(all.end(),b.samples.begin(),b.samples.end());}
  return AudioBlock::interleaved(in.channels,std::move(all));
}

// With few phases, a fraction near 1 must blend across the table boundary onto
// the next input center instead of quantizing back onto the current center.
void test_phase_interpolation_boundary(){
  KernelSpec spec{31,4,0.94,WindowKind::Blackman};
  PolyphaseKernel k(spec,{48000,44100});
  auto near_one=k.locate(999999,1000000);
  CHECK(near_one.base_index==3&&near_one.center_shift==1);
  CHECK(near_one.weight>0.999&&near_one.weight<1.0);
  auto zero=k.locate(0,1);CHECK(zero.base_index==0&&zero.center_shift==0&&zero.weight==0.0);
  CHECK(k.locate(1,2).center_shift==0);
  // Continuous across the boundary: the kernel just below frac=1 at center C and
  // the one just above frac=0 at center C+1 weight identical physical samples.
  const std::uint64_t D=1000000,eps=1;
  auto left=k.blend(k.locate(D-eps,D)),right=k.blend(k.locate(eps,D));
  double e=0;for(std::size_t i=1;i<left.size();++i)e=std::max(e,std::abs(left[i]-right[i-1]));
  e=std::max(e,std::abs(left[0]));e=std::max(e,std::abs(right.back()));
  CHECK(e<1e-5);
  // Interpolation must be substantially closer to the fine-grid truth than quantization.
  double quant_err=0,interp_err=0;
  KernelSpec fine_spec{31,2048,0.94,WindowKind::Blackman};
  PolyphaseKernel fine(fine_spec,{48000,44100});
  for(std::uint64_t n=1;n<32;++n){auto q=k.phase(k.nearest_phase(n,32));auto b=k.blend(k.locate(n,32));auto truth=fine.phase(fine.nearest_phase(n,32));
    for(std::size_t i=0;i<q.size();++i){quant_err=std::max(quant_err,std::abs(q[i]-truth[i]));interp_err=std::max(interp_err,std::abs(b[i]-truth[i]));}}
  CHECK(interp_err<quant_err/10.0);
}

// Every interpolated kernel, including the wrapped boundary blend, has unit DC gain.
void test_interpolated_dc_gain(){
  for(auto window:{WindowKind::Hann,WindowKind::Blackman}){
    KernelSpec spec{23,3,0.9,window};
    PolyphaseKernel k(spec,{48000,16000});
    for(std::uint64_t d=2;d<=257;d+=7)for(std::uint64_t n=0;n<d;++n){
      auto row=k.blend(k.locate(n,d));double sum=0;for(double v:row)sum+=v;
      CHECK(std::abs(sum-1.0)<1e-12);}
    for(std::uint32_t p=0;p<3;++p){double sum=0;for(double v:k.phase(p))sum+=v;CHECK(std::abs(sum-1.0)<1e-13);}
  }
}

// Interpolation must not let the downsampling stopband leave the original spec.
void test_interpolated_stopband(){
  KernelSpec spec{31,8,0.94,WindowKind::Blackman};
  PolyphaseKernel k(spec,{48000,16000});
  double worst_designed=0,worst_blend=0,passband_dev=0;
  for(std::uint32_t p=0;p<8;++p)worst_designed=std::max(worst_designed,k.response(0.45));
  for(std::uint64_t n=0;n<64;++n){auto row=k.blend(k.locate(n,64));
    worst_blend=std::max(worst_blend,row_response(row,0.45));
    passband_dev=std::max(passband_dev,std::abs(1.0-row_response(row,0.02)));}
  CHECK(worst_designed<0.01);CHECK(worst_blend<0.01);CHECK(passband_dev<0.05);
}

// Chunk and pull-size boundaries cannot change kernel selection: every schedule
// produces sample-identical counts and waveforms, matching the slow reference.
void test_low_phase_chunk_invariance(){
  auto in=make_sine(2,500,48000,{1100,7300});
  KernelSpec spec{21,4,0.94,WindowKind::Blackman};Rate rate{48000,44100};
  auto a=run_chunked(in,rate,spec,1,{1,2,3});
  auto b=run_chunked(in,rate,spec,64,{128});
  auto c=run_chunked(in,rate,spec,7,{5,11,29,2});
  auto ref=slow_reference(in,rate,spec,true);
  CHECK(a.frames==b.frames&&b.frames==c.frames&&c.frames==ref.frames);
  CHECK(max_abs_error(a,b)==0.0);CHECK(max_abs_error(a,c)==0.0);
  CHECK(max_abs_error(a,ref)<1e-6);
}

// Snapshot/resume stays sample-identical when the resumed stream hits a boundary wrap.
void test_low_phase_snapshot(){
  auto in=make_sine(1,300,48000,{991});
  KernelSpec spec{15,4,0.9,WindowKind::Hann};Rate rate{48000,44100};
  Resampler full(1,rate,spec);full.push(in);full.begin_flush();auto expected=collect(full);
  Resampler r(1,rate,spec);
  r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+140)));
  auto prefix=r.pull(23);
  Resampler restored(decode_state(encode_state_v2(r.snapshot())));
  restored.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin()+140,in.samples.end())));
  restored.begin_flush();auto suffix=collect(restored);
  std::vector<float> joined=prefix.samples;joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
  auto actual=AudioBlock::interleaved(1,std::move(joined));
  CHECK(actual.frames==expected.frames);CHECK(max_abs_error(actual,expected)==0.0);
}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"phase_interpolation_boundary",test_phase_interpolation_boundary},{"interpolated_dc_gain",test_interpolated_dc_gain},{"interpolated_stopband",test_interpolated_stopband},{"low_phase_chunk_invariance",test_low_phase_chunk_invariance},{"low_phase_snapshot",test_low_phase_snapshot}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

