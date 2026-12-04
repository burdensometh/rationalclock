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

AudioBlock feed_and_drain(Resampler& r,const AudioBlock& in,const std::vector<std::uint64_t>& push_sizes,std::size_t pull_size){
  std::uint64_t at=0;std::size_t k=0;std::vector<float> out;
  while(at<in.frames){
    auto n=std::min<std::uint64_t>(push_sizes[k++%push_sizes.size()],in.frames-at);
    std::vector<float> s;for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<in.channels;++c)s.push_back(in.at(at+f,c));
    r.push(AudioBlock::interleaved(in.channels,std::move(s)));
    auto b=r.pull(pull_size);out.insert(out.end(),b.samples.begin(),b.samples.end());at+=n;
  }
  r.begin_flush();
  while(!r.finished()){auto b=r.pull(pull_size);out.insert(out.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!r.finished())throw Error("no progress while draining");}
  return AudioBlock::interleaved(in.channels,std::move(out));
}

void test_chunk_reference(){auto in=make_sine(2,311,48000,{1100,7300});Resampler r(2,{48000,44100});std::vector<float> streamed;std::uint64_t at=0;for(auto n:{1u,2u,17u,3u,64u,5u,91u,128u}){if(at>=in.frames)break;n=static_cast<unsigned>(std::min<std::uint64_t>(n,in.frames-at));std::vector<float>s;for(std::uint64_t f=0;f<n;++f)for(unsigned c=0;c<2;++c)s.push_back(in.at(at+f,c));r.push(AudioBlock::interleaved(2,std::move(s)));auto b=r.pull(1000);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());at+=n;}if(at<in.frames){std::vector<float>s;for(;at<in.frames;++at)for(unsigned c=0;c<2;++c)s.push_back(in.at(at,c));r.push(AudioBlock::interleaved(2,std::move(s)));}r.begin_flush();while(!r.finished()){auto b=r.pull(13);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());}auto got=AudioBlock::interleaved(2,std::move(streamed));auto ref=slow_reference(in,{48000,44100},{},true);CHECK(got.frames==ref.frames);CHECK(max_abs_error(got,ref)<1e-6);}

void test_layout_equivalence(){auto in=make_sine(2,180,32000,{503,4001});std::vector<float> planar,mono0,mono1;for(unsigned c=0;c<2;++c)for(std::uint64_t f=0;f<in.frames;++f)planar.push_back(in.at(f,c));for(std::uint64_t f=0;f<in.frames;++f){mono0.push_back(in.at(f,0));mono1.push_back(in.at(f,1));}Resampler a(2,{32000,48000}),b(2,{32000,48000}),left(1,{32000,48000}),right(1,{32000,48000});a.push(in);b.push(AudioBlock::planar(2,in.frames,std::move(planar)));left.push(AudioBlock::interleaved(1,std::move(mono0)));right.push(AudioBlock::interleaved(1,std::move(mono1)));a.begin_flush();b.begin_flush();left.begin_flush();right.begin_flush();auto x=collect(a),y=collect(b),lx=collect(left),rx=collect(right);CHECK(x.frames==y.frames);CHECK(x.frames==lx.frames);CHECK(x.frames==rx.frames);CHECK(max_abs_error(x,y)==0.0);for(std::uint64_t f=0;f<x.frames;++f){CHECK(x.at(f,0)==lx.at(f,0));CHECK(x.at(f,1)==rx.at(f,0));}}

void test_snapshot_resume(){auto in=make_sine(1,240,48000,{991});Resampler uninterrupted(1,{48000,44100}),first(1,{48000,44100});std::vector<float> a(in.samples.begin(),in.samples.begin()+120),b(in.samples.begin()+120,in.samples.end());uninterrupted.push(in);uninterrupted.begin_flush();auto expected=collect(uninterrupted);first.push(AudioBlock::interleaved(1,a));auto prefix=first.pull(50);auto encoded=encode_state_v2(first.snapshot());Resampler restored(decode_state(encoded));restored.push(AudioBlock::interleaved(1,b));restored.begin_flush();auto suffix=collect(restored);std::vector<float> joined=prefix.samples;joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());auto actual=AudioBlock::interleaved(1,std::move(joined));CHECK(actual.frames==expected.frames);CHECK(max_abs_error(actual,expected)<1e-7);}

void test_flush_idempotent(){Resampler r(1,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann});r.push(AudioBlock::interleaved(1,{1,0,0,0}));r.begin_flush();r.begin_flush();auto x=collect(r,1);CHECK(x.frames==6);r.begin_flush();auto y=r.pull(10);CHECK(y.frames==0);}

void test_rate_switch_continuity(){Resampler r(1,{48000,48000});auto in=make_sine(1,500,48000,{1000});r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+250)));auto before=r.pull(180);auto p=r.timeline().position();r.change_output_rate(32000);auto q=r.timeline().position();CHECK(p.frame==q.frame&&p.fraction_num*q.fraction_den==q.fraction_num*p.fraction_den);r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin()+250,in.samples.end())));r.begin_flush();auto after=collect(r);CHECK(before.frames>0&&after.frames>0);CHECK(r.metrics().rate_changes==1);CHECK(r.metrics().emitted_output_frames==before.frames+after.frames);}

void test_v1_migration(){std::string v1="RATIONALCLOCK_STATE\nversion=1\ninput_hz=4\noutput_hz=3\nposition_num=4\nposition_den=3\noutput_count=1\nchannels=2\nbase_frame=0\ncommitted_frames=3\ninterleaved=1,10,2,20,3,30\n";auto s=decode_state(v1,KernelSpec{5,32,0.9,WindowKind::Hann});CHECK(s.version==2);CHECK(s.buffer.planes[0][1]==2);CHECK(s.buffer.planes[1][1]==20);CHECK(s.emitted_frames==1);}

void test_wav_roundtrip(){auto in=AudioBlock::interleaved(2,{-1,-.5f,0,.5f,1,.25f});std::string path="rationalclock-test.wav";write_wav_pcm16(path,44100,in);auto got=read_wav(path);CHECK(got.sample_rate==44100);CHECK(got.audio.frames==3);CHECK(std::abs(got.audio.at(1,1)-.5)<1e-4);CHECK(got.audio.at(0,0)==-1.0f);std::remove(path.c_str());}

void test_spectrum_and_alias(){auto tone=make_sine(1,4800,48000,{3000},.5);auto s=spectrum(tone.samples,48000,{3000,10000});CHECK(s[0].magnitude>.49&&s[0].magnitude<.51);CHECK(s[1].magnitude<1e-4);PolyphaseKernel down({},Rate{48000,16000});CHECK(down.response(.45)<.01);CHECK(down.response(.02)>.95);}

void test_errors(){bool threw=false;try{Resampler r(2,{48000,44100});r.push(AudioBlock::interleaved(1,{0}));}catch(const Error&){threw=true;}CHECK(threw);threw=false;try{quantize_pcm16(NAN);}catch(const Error&){threw=true;}CHECK(threw);}

void test_batch_matches_scalar_8ch(){
  // Representative workload: 8 channels, 96 kHz -> 44.1 kHz, uneven chunks.
  auto in=make_sine(8,4096,96000,{311,740,1203,2977,5501,8803,13001,19900});
  auto ref=slow_reference(in,{96000,44100},{},true);
  // Large pulls keep every drain inside the batched fast path.
  Resampler fast(8,{96000,44100});
  auto fast_out=feed_and_drain(fast,in,{137,64,255,33},4096);
  CHECK(fast_out.frames==ref.frames);
  CHECK(max_abs_error(fast_out,ref)==0.0); // bit-identical to scalar math
  // Pulls below the batch threshold exercise the scalar fallback only.
  Resampler small(8,{96000,44100});
  auto small_out=feed_and_drain(small,in,{5,2,11,1},3);
  CHECK(small_out.frames==ref.frames);
  CHECK(max_abs_error(small_out,ref)==0.0);
  // Mixed pull sizes alternate fast and scalar pulls; counts must agree.
  Resampler mixed(8,{96000,44100});
  auto mixed_out=feed_and_drain(mixed,in,{100,7,300,1},37);
  CHECK(mixed_out.frames==ref.frames);
  CHECK(max_abs_error(mixed_out,ref)<1e-6);
  CHECK(fast.metrics().emitted_output_frames==ref.frames);
  CHECK(fast.metrics().convolution_samples==ref.frames*8*31);
}

void test_batch_channel_isolation(){
  // Distinct per-channel content: shared scheduling must never mix samples.
  const unsigned channels=8;const std::uint64_t frames=900;
  std::vector<float> samples;samples.reserve(channels*frames);
  for(std::uint64_t f=0;f<frames;++f)for(unsigned c=0;c<channels;++c)
    samples.push_back(0.6f*std::sin(2.0*3.14159265358979*(170.0+c*330.0)*static_cast<double>(f)/96000.0)
                      +0.2f*static_cast<float>(c)/static_cast<float>(channels));
  auto in=AudioBlock::interleaved(channels,std::move(samples));
  Resampler multi(channels,{96000,44100});
  auto got=feed_and_drain(multi,in,{250,90,400},512);
  for(unsigned c=0;c<channels;++c){
    std::vector<float> mono;mono.reserve(frames);
    for(std::uint64_t f=0;f<frames;++f)mono.push_back(in.at(f,c));
    Resampler one(1,{96000,44100});
    auto expect=feed_and_drain(one,AudioBlock::interleaved(1,std::move(mono)),{250,90,400},512);
    CHECK(got.frames==expect.frames);
    for(std::uint64_t f=0;f<got.frames;++f)CHECK(got.at(f,c)==expect.at(f,0));
  }
}

void test_gather_window_zero_padding(){
  AudioBuffer buf(2);
  std::vector<float> s;for(int f=0;f<6;++f){s.push_back(static_cast<float>(f+1));s.push_back(static_cast<float>(-(f+1)));}
  buf.append(AudioBlock::interleaved(2,std::move(s)));
  float win[8];
  // Fully resident window matches sample() point for point.
  buf.gather_window(1,4,0,win);
  for(int i=0;i<4;++i)CHECK(win[i]==buf.sample(1+i,0));
  // Head zero padding: frames -2,-1 are outside the committed range.
  buf.gather_window(-2,5,1,win);
  CHECK(win[0]==0.0f&&win[1]==0.0f);
  for(int i=2;i<5;++i)CHECK(win[i]==buf.sample(i-2,1));
  // Tail zero padding beyond end_frame().
  buf.gather_window(4,4,0,win);
  CHECK(win[0]==5.0f&&win[1]==6.0f&&win[2]==0.0f&&win[3]==0.0f);
  // Entirely outside the committed range is all zeros, never an out-of-range read.
  buf.gather_window(60,3,0,win);
  CHECK(win[0]==0.0f&&win[1]==0.0f&&win[2]==0.0f);
  // Scalar sample() and gathered windows agree on arbitrary alignment.
  for(std::int64_t start=-3;start<9;++start){
    buf.gather_window(start,5,0,win);
    for(int i=0;i<5;++i)CHECK(win[i]==buf.sample(start+i,0));
  }
}

void test_small_block_scalar_fallback(){
  auto in=make_sine(3,350,48000,{440,1200,7700});
  Resampler a(3,{48000,44100}),b(3,{48000,44100});
  // Pulls of 1..3 frames stay below the fast-path threshold: no batch scratch
  // is ever grown, and output counts/samples still match the reference.
  auto out_a=feed_and_drain(a,in,{3,1,2,4},2);
  auto out_b=feed_and_drain(b,in,{3,1,2,4},64);
  auto ref=slow_reference(in,{48000,44100},{},true);
  CHECK(out_a.frames==ref.frames&&out_b.frames==ref.frames);
  CHECK(max_abs_error(out_a,ref)==0.0);
  CHECK(max_abs_error(out_b,ref)==0.0);
  CHECK(a.metrics().emitted_output_frames==b.metrics().emitted_output_frames);
  CHECK(a.metrics().convolution_samples==b.metrics().convolution_samples);
}

void test_batch_rate_switch(){
  Resampler r(2,{96000,48000});
  auto in=make_sine(2,1600,96000,{1000,7000});
  r.push(AudioBlock::interleaved(2,std::vector<float>(in.samples.begin(),in.samples.begin()+900)));
  auto before=r.pull(200); // batched region at the first rate
  CHECK(before.frames>0);
  r.change_output_rate(44100);
  r.push(AudioBlock::interleaved(2,std::vector<float>(in.samples.begin()+900,in.samples.end())));
  r.begin_flush();
  std::vector<float> tail;
  while(!r.finished()){auto b=r.pull(128);tail.insert(tail.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!r.finished())throw Error("no progress");}
  CHECK(r.metrics().rate_changes==1);
  CHECK(r.metrics().emitted_output_frames==before.frames+tail.size()/2);
  for(float v:tail)CHECK(std::isfinite(v));
}

void test_batch_snapshot_resume(){
  auto in=make_sine(4,600,96000,{300,1700,4400,12000});
  Resampler first(4,{96000,44100}),uninterrupted(4,{96000,44100});
  uninterrupted.push(in);uninterrupted.begin_flush();
  auto expected=collect(uninterrupted,512);
  std::vector<float> head(in.samples.begin(),in.samples.begin()+300*4);
  first.push(AudioBlock::interleaved(4,std::move(head)));
  auto prefix=first.pull(120);
  auto encoded=encode_state_v2(first.snapshot());
  Resampler restored(decode_state(encoded));
  std::vector<float> rest(in.samples.begin()+300*4,in.samples.end());
  restored.push(AudioBlock::interleaved(4,std::move(rest)));
  restored.begin_flush();
  auto suffix=collect(restored,512);
  std::vector<float> joined=prefix.samples;
  joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
  auto actual=AudioBlock::interleaved(4,std::move(joined));
  CHECK(actual.frames==expected.frames);
  CHECK(max_abs_error(actual,expected)<1e-7);
}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"batch_matches_scalar_8ch",test_batch_matches_scalar_8ch},{"batch_channel_isolation",test_batch_channel_isolation},{"gather_window_zero_padding",test_gather_window_zero_padding},{"small_block_scalar_fallback",test_small_block_scalar_fallback},{"batch_rate_switch",test_batch_rate_switch},{"batch_snapshot_resume",test_batch_snapshot_resume}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

