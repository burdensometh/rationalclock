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
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

