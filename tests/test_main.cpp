#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/loop.hpp"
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

AudioBlock loop_reference_concat(const LoopSource& source){
  const auto& in=source.input();
  std::vector<float> samples;
  for(std::uint32_t round=0;round<source.rounds();++round)
    for(std::uint64_t f=0;f<source.frame_count();++f)
      for(std::uint32_t c=0;c<in.channels;++c)
        samples.push_back(in.at(source.first_frame()+f,c));
  return AudioBlock::interleaved(in.channels,std::move(samples));
}

AudioBlock run_transcoder(LoopTranscoder& t,std::size_t piece){
  std::vector<float> out;
  while(!t.finished()){auto b=t.process(piece);out.insert(out.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!t.finished())throw Error("loop transcoder made no progress");}
  return AudioBlock::interleaved(t.source().channels(),std::move(out));
}

void test_loop_sharding_equivalence(){
  auto in=make_sine(2,200,48000,{1234.0,7700.0},0.6);
  LoopSource source(in,37,81,3);
  auto concat=loop_reference_concat(source);
  auto ref=slow_reference(concat,{48000,44100},{},true);
  // one-shot helper over several uneven push/pull shardings
  std::vector<std::vector<std::uint64_t>> push_patterns={{1},{137},{7,1,29,3},{33,64,5}};
  std::vector<std::vector<std::size_t>> pull_patterns={{1},{113},{17,5,41}};
  for(const auto& pp:push_patterns)for(const auto& qp:pull_patterns){
    auto got=transcode_loop(source,{48000,44100},{},pp,qp);
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)==0.0);
  }
  // stateful driver with its own chunking must agree as well
  for(auto piece:{1u,7u,97u,512u}){
    LoopTranscoder t(source,2,{48000,44100},{},23);
    auto got=run_transcoder(t,piece);
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)==0.0);
  }
  // single-round loop is just a plain finite interval
  LoopSource once(in,37,81,1);
  auto once_concat=loop_reference_concat(once);
  auto once_ref=slow_reference(once_concat,{48000,44100},{},true);
  auto once_got=transcode_loop(once,{48000,44100});
  CHECK(once_got.frames==once_ref.frames);
  CHECK(max_abs_error(once_got,once_ref)==0.0);
}

void test_loop_junction_continuity(){
  // 1:1 rate, 5-tap kernel: the center output frame at the junction convolves
  // two real samples from each side of the round boundary and never sees the
  // out-of-interval samples of the original recording.
  KernelSpec spec{5,64,0.9,WindowKind::Hann};
  std::vector<float> input;
  for(std::uint64_t f=0;f<12;++f)input.push_back(0.1f*static_cast<float>(f+1));
  auto block=AudioBlock::interleaved(1,std::move(input));
  LoopSource source(block,2,6,3); // values 0.3..0.8 repeated
  auto concat=loop_reference_concat(source);
  CHECK(concat.frames==18);
  CHECK(std::abs(concat.at(5,0)-0.8f)<1e-7&&std::abs(concat.at(6,0)-0.3f)<1e-7);
  CHECK(std::abs(concat.at(11,0)-0.8f)<1e-7&&std::abs(concat.at(12,0)-0.3f)<1e-7);
  auto ref=slow_reference(concat,{10,10},spec,true);
  auto got=transcode_loop(source,{10,10},spec,{2},{3});
  CHECK(got.frames==ref.frames);
  CHECK(max_abs_error(got,ref)==0.0);
  // the window around each junction draws only interval samples (0.3..0.8):
  // poison every sample outside the interval with a large sentinel and prove
  // no output frame can have been contaminated.
  std::vector<float> poisoned;
  for(std::uint64_t f=0;f<12;++f)poisoned.push_back((f>=2&&f<8)?0.1f*static_cast<float>(f+1):100.0f);
  auto pblock=AudioBlock::interleaved(1,std::move(poisoned));
  LoopSource psource(pblock,2,6,3);
  auto pgot=transcode_loop(psource,{10,10},spec,{1},{1});
  for(std::uint64_t f=0;f<pgot.frames;++f)CHECK(std::abs(pgot.at(f,0))<2.0f);
  // junction-center output matches the hand-computed symmetric convolution.
  // The boundary sits between concat frames 11 (last frame of a round, 0.8)
  // and 12 (first frame of the next, 0.3); the output centered on frame 11
  // draws two real interval samples from each adjacent round. Its full 5-tap
  // window stays inside the concatenated signal, so no global head/tail
  // padding participates.
  PolyphaseKernel kernel(spec,Rate{10,10});
  const auto& row=kernel.phase(0);
  double hand=0.0;
  for(std::size_t i=0;i<row.size();++i){
    const long frame=static_cast<long>(11+i-2);       // window around concat frame 11
    const long relative=frame;                         // concat starts at interval frame 0
    const long wrapped=2+(relative%6+6)%6;             // fold back into [first, first+6)
    hand+=static_cast<double>(block.at(static_cast<std::uint64_t>(wrapped),0))*row[i];
  }
  CHECK(std::abs(pgot.at(11,0)-static_cast<float>(hand))<1e-7);
  CHECK(std::abs(got.at(11,0)-static_cast<float>(hand))<1e-7);
}

void test_loop_snapshot_reopen(){
  auto in=make_sine(2,240,48000,{991.0,2330.0});
  LoopSource source(in,11,128,4);
  auto concat=loop_reference_concat(source);
  auto ref=slow_reference(concat,{48000,44100},{},true);
  // split while rounds are still being delivered
  LoopTranscoder first(source,2,{48000,44100},{},29);
  std::vector<float> prefix;
  while(first.delivered_frames()<300&&!first.finished()){
    auto b=first.process(37);
    prefix.insert(prefix.end(),b.samples.begin(),b.samples.end());
  }
  CHECK(first.delivered_frames()>=300&&first.delivered_frames()<source.total_frames());
  CHECK(first.phase()==StreamPhase::Accepting);
  auto text=encode_loop_state(first.snapshot());
  auto restored_state=decode_loop_state(text);
  CHECK(restored_state.delivered_frames==first.delivered_frames());
  CHECK(restored_state.flushed==false);
  CHECK(restored_state.stream.buffer.committed_frames==first.delivered_frames());
  LoopTranscoder reopened(source,restored_state,29);
  auto suffix=run_transcoder(reopened,53);
  std::vector<float> joined=prefix;
  joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
  auto actual=AudioBlock::interleaved(2,std::move(joined));
  CHECK(actual.frames==ref.frames);
  CHECK(max_abs_error(actual,ref)==0.0);
  CHECK(reopened.metrics().flushed);
  // in-memory snapshot path, split after the flush has begun
  LoopTranscoder late(source,2,{48000,44100},{},41);
  std::vector<float> before;
  while(late.delivered_frames()<source.total_frames()&&!late.finished()){
    auto b=late.process(19);
    before.insert(before.end(),b.samples.begin(),b.samples.end());
  }
  late.begin_flush();
  auto tail1=late.process(11);
  CHECK(late.phase()!=StreamPhase::Accepting);
  LoopTranscoder late2(source,late.snapshot(),41);
  CHECK(late2.delivered_frames()==source.total_frames());
  auto tail2=run_transcoder(late2,23);
  std::vector<float> all=before;
  all.insert(all.end(),tail1.samples.begin(),tail1.samples.end());
  all.insert(all.end(),tail2.samples.begin(),tail2.samples.end());
  auto all_block=AudioBlock::interleaved(2,std::move(all));
  CHECK(all_block.frames==ref.frames);
  CHECK(max_abs_error(all_block,ref)==0.0);
}

void test_loop_rate_switch(){
  auto in=make_sine(1,300,48000,{1500.0});
  LoopSource source(in,5,90,3);
  auto concat=loop_reference_concat(source);
  LoopTranscoder t(source,1,{48000,44100},{},31);
  std::vector<float> out;
  std::uint64_t guard=0;
  while(!t.finished()&&guard<100000){
    auto b=t.process(23);
    out.insert(out.end(),b.samples.begin(),b.samples.end());
    if(t.delivered_frames()>=140&&t.metrics().rate_changes==0){
      t.change_output_rate(32000);
      CHECK(t.phase()==StreamPhase::Accepting);
    }
    ++guard;
  }
  CHECK(t.finished());
  CHECK(t.metrics().rate_changes==1);
  // reference: same concatenated input, same rate change at the same output point
  Resampler ref(1,{48000,44100});
  std::vector<float> ref_out;
  ref.push(AudioBlock::interleaved(1,std::vector<float>(
      concat.samples.begin(),concat.samples.begin()+140)));
  while(true){auto b=ref.pull(23);ref_out.insert(ref_out.end(),b.samples.begin(),b.samples.end());if(b.frames==0)break;}
  ref.change_output_rate(32000);
  ref.push(AudioBlock::interleaved(1,std::vector<float>(
      concat.samples.begin()+140,concat.samples.end())));
  ref.begin_flush();
  while(!ref.finished()){auto b=ref.pull(23);ref_out.insert(ref_out.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!ref.finished())throw Error("reference loop stalled");}
  auto ref_block=AudioBlock::interleaved(1,std::move(ref_out));
  auto got=AudioBlock::interleaved(1,std::move(out));
  CHECK(got.frames==ref_block.frames);
  CHECK(max_abs_error(got,ref_block)==0.0);
  CHECK(t.metrics().emitted_output_frames==got.frames);
}

void test_loop_errors(){
  auto in=make_sine(1,40,48000,{440.0});
  bool threw=false;
  try{LoopSource s(in,0,0,2);}catch(const Error&){threw=true;}
  CHECK(threw);threw=false;
  try{LoopSource s(in,0,10,0);}catch(const Error&){threw=true;}
  CHECK(threw);threw=false;
  try{LoopSource s(in,35,10,2);}catch(const Error&){threw=true;}
  CHECK(threw);threw=false;
  try{LoopSource s(in,40,1,1);}catch(const Error&){threw=true;}
  CHECK(threw);
  LoopSource source(in,2,16,2);
  LoopTranscoder t(source,1,{48000,44100},{},8);
  while(t.delivered_frames()<20&&!t.finished())t.process(3);
  CHECK(t.phase()==StreamPhase::Accepting);
  threw=false;
  try{t.begin_flush();}catch(const Error&){threw=true;} // rounds still pending
  CHECK(threw);
  threw=false;
  try{t.change_output_rate(24000);t.change_output_rate(24000);}catch(const Error&){threw=true;}
  CHECK(!threw);
  CHECK(t.metrics().rate_changes==1);
  auto good=t.snapshot();
  auto tampered=good;
  tampered.delivered_frames=source.total_frames()+1;
  threw=false;
  try{LoopTranscoder bad(source,tampered);}catch(const Error&){threw=true;}
  CHECK(threw);
  tampered=good;
  tampered.flushed=true;
  threw=false;
  try{LoopTranscoder bad(source,tampered);}catch(const Error&){threw=true;}
  CHECK(threw);
  threw=false;
  try{decode_loop_state("not-a-loop-state\n");}catch(const Error&){threw=true;}
  CHECK(threw);
  threw=false;
  try{transcode_loop(source,{48000,44100},{},{0},{1});}catch(const Error&){threw=true;}
  CHECK(threw);
}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"loop_sharding_equivalence",test_loop_sharding_equivalence},{"loop_junction_continuity",test_loop_junction_continuity},{"loop_snapshot_reopen",test_loop_snapshot_reopen},{"loop_rate_switch",test_loop_rate_switch},{"loop_errors",test_loop_errors}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

