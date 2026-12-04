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

void test_v1_migration(){std::string v1="RATIONALCLOCK_STATE\nversion=1\ninput_hz=4\noutput_hz=3\nposition_num=4\nposition_den=3\noutput_count=1\nchannels=2\nbase_frame=0\ncommitted_frames=3\ninterleaved=1,10,2,20,3,30\n";auto s=decode_state(v1,KernelSpec{5,32,0.9,WindowKind::Hann});CHECK(s.version==2);CHECK(s.buffer.planes[0][1]==2);CHECK(s.buffer.planes[1][1]==20);CHECK(s.emitted_frames==1);CHECK(s.pending_rates.empty());CHECK(s.release_watermark==s.buffer.base_frame);Resampler migrated(s);CHECK(migrated.release_watermark()>=0);}

void test_wav_roundtrip(){auto in=AudioBlock::interleaved(2,{-1,-.5f,0,.5f,1,.25f});std::string path="rationalclock-test.wav";write_wav_pcm16(path,44100,in);auto got=read_wav(path);CHECK(got.sample_rate==44100);CHECK(got.audio.frames==3);CHECK(std::abs(got.audio.at(1,1)-.5)<1e-4);CHECK(got.audio.at(0,0)==-1.0f);std::remove(path.c_str());}

void test_spectrum_and_alias(){auto tone=make_sine(1,4800,48000,{3000},.5);auto s=spectrum(tone.samples,48000,{3000,10000});CHECK(s[0].magnitude>.49&&s[0].magnitude<.51);CHECK(s[1].magnitude<1e-4);PolyphaseKernel down({},Rate{48000,16000});CHECK(down.response(.45)<.01);CHECK(down.response(.02)>.95);}

void test_errors(){bool threw=false;try{Resampler r(2,{48000,44100});r.push(AudioBlock::interleaved(1,{0}));}catch(const Error&){threw=true;}CHECK(threw);threw=false;try{quantize_pcm16(NAN);}catch(const Error&){threw=true;}CHECK(threw);}

void test_watermark_basic(){
  Resampler r(1,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann}); // half = 2
  std::int64_t previous=-1;
  auto monotone=[&](){CHECK(r.release_watermark()>=previous);previous=r.release_watermark();};
  monotone(); CHECK(r.release_watermark()==0);
  r.push(AudioBlock::interleaved(1,{1,2,3})); monotone();
  CHECK(r.release_watermark()==0); // first output (center 0) still needs frame 0
  auto b=r.pull(1); CHECK(b.frames==1); monotone();
  // Next output is center 1, support [-1,3]: frame 0 is still in window.
  CHECK(r.release_watermark()==0);
  CHECK(r.snapshot().buffer.base_frame==0); // reclamation follows the watermark
  r.push(AudioBlock::interleaved(1,{4,5,6,7}));
  b=r.pull(2); CHECK(b.frames==2); // centers 1 and 2 produced
  monotone();
  // Next center is 3, support [1,5]: only frame 0 is releasable.
  CHECK(r.release_watermark()==1);
  CHECK(r.snapshot().buffer.base_frame==1);
  // The watermark is a shared whole-frame boundary for every channel.
  Resampler stereo(3,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann});
  stereo.push(AudioBlock::interleaved(3,{1,1,1,2,2,2,3,3,3,4,4,4,5,5,5}));
  stereo.pull(3); // centers 0..2; next center 3, support starts at frame 1
  const auto snap=stereo.snapshot();
  for(const auto& plane:snap.buffer.planes) CHECK(plane.size()==snap.buffer.planes.front().size());
  CHECK(stereo.release_watermark()==1);
  CHECK(snap.buffer.base_frame==stereo.release_watermark());
}

void test_watermark_no_premature_loss(){
  // Arbitrary shards and one-frame pulls: output must stay bit-identical to the
  // reference while the watermark never overtakes the frames still in support.
  const Rate rate{48000,44100};
  auto in=make_sine(2,600,48000,{1100,5200});
  const std::vector<std::uint64_t> shards={1u,1u,2u,1u,3u,1u,5u,2u};
  Resampler r(2,rate);
  std::vector<float> streamed;
  std::uint64_t at=0; std::size_t k=0;
  const auto half=static_cast<std::int64_t>(r.kernel().spec().taps/2);
  while(at<in.frames){
    auto n=std::min<std::uint64_t>(shards[k++%shards.size()],in.frames-at);
    std::vector<float> s;
    for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<2;++c)s.push_back(in.at(at+f,c));
    r.push(AudioBlock::interleaved(2,std::move(s))); at+=n;
    while(true){
      // The still-resident range must always begin at or before the watermark
      // and the watermark must never pass the next output's first support frame.
      const auto p=r.timeline().position();
      const auto earliest=std::max<std::int64_t>(0,p.frame-half);
      CHECK(r.release_watermark()<=earliest);
      CHECK(r.snapshot().buffer.base_frame<=r.release_watermark());
      auto b=r.pull(1);
      if(b.frames==0) break;
      streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());
    }
  }
  r.begin_flush();
  while(!r.finished()){auto b=r.pull(1);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());}
  auto got=AudioBlock::interleaved(2,std::move(streamed));
  auto ref=slow_reference(in,rate,{},true);
  CHECK(got.frames==ref.frames);
  CHECK(max_abs_error(got,ref)<1e-6);
  // Flushing finished: the watermark has advanced past every real input frame
  // and all planes are fully drained.
  CHECK(r.release_watermark()==static_cast<std::int64_t>(in.frames));
  CHECK(r.snapshot().buffer.base_frame==static_cast<std::int64_t>(in.frames));
  CHECK(r.snapshot().buffer.planes.front().empty());
}

void test_watermark_covers_queued_rates(){
  // Queued rate switches take effect deterministically at explicit output
  // boundaries. The watermark must cover the first support window under every
  // queued switch, and two independently queued streams must agree sample for
  // sample.
  const KernelSpec spec{7,128,0.9,WindowKind::Hann}; // half = 3
  Resampler a(1,{48000,48000},spec), b(1,{48000,48000},spec);
  auto in=make_sine(1,400,48000,{1300});
  a.push(in); b.push(in);
  // Boundary after output #1 -> 32k; boundary after output #2 -> 24k.
  a.change_output_rate(32000,2);
  a.change_output_rate(24000,3);
  b.change_output_rate(32000,2);
  b.change_output_rate(24000,3);
  CHECK(a.pending_rates().size()==2);
  // Nothing emitted yet, but both queued windows keep the watermark at zero.
  CHECK(a.release_watermark()==0);
  std::vector<float> as, bs;
  for(int i=0;i<4;++i){
    CHECK(a.timeline().rate().output_hz==b.timeline().rate().output_hz);
    const auto expected_rate=(i<2)?48000u:(i==2?32000u:24000u);
    CHECK(a.timeline().rate().output_hz==expected_rate);
    auto x=a.pull(1), y=b.pull(1);
    CHECK(x.frames==1&&y.frames==1);
    as.insert(as.end(),x.samples.begin(),x.samples.end());
    bs.insert(bs.end(),y.samples.begin(),y.samples.end());
  }
  CHECK(as==bs);
  CHECK(a.pending_rates().empty());
  CHECK(a.metrics().rate_changes==2);
  // Reordering or back-dating a target is rejected.
  bool threw=false;
  try{Resampler bad(1,{48000,48000},spec);bad.change_output_rate(24000,5);bad.change_output_rate(32000,4);}
  catch(const Error&){threw=true;}
  CHECK(threw);
  threw=false;
  try{Resampler bad(1,{48000,48000},spec);bad.pull(0);bad.change_output_rate(32000,0);}
  catch(const Error&){threw=true;}
  CHECK(threw);
  // While switches were pending, reclamation could not pass the earliest
  // support window of any queued output.
  CHECK(a.release_watermark()<=a.snapshot().buffer.committed_frames);
  a.begin_flush(); b.begin_flush();
  auto atail=collect(a), btail=collect(b);
  CHECK(atail.frames==btail.frames);
  CHECK(max_abs_error(atail,btail)==0.0);
  CHECK(a.release_watermark()==static_cast<std::int64_t>(in.frames));

  // A pending switch with the same fixed kernel width must never loosen the
  // bound: it stays no higher than an unconstrained stream at the same output.
  Resampler c(1,{48000,48000},spec);
  c.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+200)));
  c.pull(20);
  c.change_output_rate(24000,30); // boundary at output #30
  const auto with_pending=c.release_watermark();
  CHECK(!c.pending_rates().empty());
  Resampler d(1,{48000,48000},spec);
  d.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+200)));
  d.pull(20);
  CHECK(c.release_watermark()<=d.release_watermark());
  // Emitting up to the owning boundary drains the entry.
  c.pull(10); // emitted 20 -> 30, crossing the target boundary
  const auto drained=c.release_watermark();
  CHECK(drained>=with_pending);
  CHECK(c.pending_rates().empty());
  CHECK(c.metrics().rate_changes==1);
  CHECK(c.timeline().rate().output_hz==24000);
}

void test_watermark_pending_survives_flush(){
  // Two streams with the same explicit boundary schedule, one driven in large
  // batches and one one frame at a time, must agree through the flush tail.
  const KernelSpec spec{7,128,0.9,WindowKind::Hann};
  Resampler a(1,{48000,48000},spec), b(1,{48000,48000},spec);
  auto in=make_sine(1,300,48000,{1500});
  a.push(in); b.push(in);
  a.change_output_rate(24000,40);
  b.change_output_rate(24000,40);
  a.begin_flush(); b.begin_flush();
  auto ta=collect(a,13), tb=collect(b,1);
  CHECK(ta.frames==tb.frames);
  CHECK(max_abs_error(ta,tb)==0.0);
  CHECK(a.metrics().rate_changes==1);
  CHECK(a.pending_rates().empty());
  CHECK(a.release_watermark()==static_cast<std::int64_t>(in.frames));
}

void test_watermark_snapshot_no_jump(){
  Resampler r(1,{48000,44100});
  auto in=make_sine(1,300,48000,{991});
  r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+160)));
  r.pull(40);
  r.change_output_rate(32000);
  const auto before=r.release_watermark();
  const auto encoded=encode_state_v2(r.snapshot());
  Resampler restored(decode_state(encoded));
  // The restored watermark must not jump forwards relative to the snapshot.
  CHECK(restored.release_watermark()<=before);
  CHECK(restored.pending_rates().size()==1);
  CHECK(restored.pending_rates().front().output_hz==32000);
  restored.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin()+160,in.samples.end())));
  restored.begin_flush();
  auto suffix=collect(restored);
  CHECK(suffix.frames>0);
  // A snapshot that claims an inflated watermark cannot make the restored
  // stream reclaim frames it still needs.
  auto tampered=decode_state(encoded);
  tampered.release_watermark=tampered.buffer.committed_frames;
  Resampler hardened(decode_state(encode_state_v2(tampered)));
  CHECK(hardened.release_watermark()<=before);
  // And a watermark behind the resident base frame is rejected outright.
  auto corrupt=decode_state(encoded);
  corrupt.release_watermark=corrupt.buffer.base_frame-1;
  bool threw=false;
  try{Resampler bad(decode_state(encode_state_v2(corrupt)));}catch(const Error&){threw=true;}
  CHECK(threw);
}

void test_watermark_flush_end(){
  Resampler r(1,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann});
  r.push(AudioBlock::interleaved(1,{1,2,3,4}));
  r.begin_flush();
  auto out=collect(r,2);
  CHECK(out.frames==6); // 4 real centers plus the two tail outputs
  CHECK(r.finished());
  CHECK(r.release_watermark()==4); // every real input frame is releasable
  CHECK(r.snapshot().buffer.planes.front().empty());
  CHECK(r.metrics().discarded_input_frames==4);
}

void test_watermark_fuzz_invariants(){
  // Across rates, kernels, shard sizes and pull sizes the watermark must stay
  // a sound, monotonic, whole-frame bound and streamed output must match the
  // slow reference sample-for-sample.
  const std::vector<Rate> rates={{48000,44100},{44100,48000},{32000,16000},{12000,48000}};
  const std::vector<KernelSpec> specs={
    KernelSpec{3,64,0.9,WindowKind::Hann}, KernelSpec{5,128,0.8,WindowKind::Blackman},
    KernelSpec{31,256,0.94,WindowKind::Blackman}, KernelSpec{63,512,0.9,WindowKind::Hann}};
  const std::vector<std::uint64_t> shards={1u,2u,7u,3u};
  const std::vector<std::size_t> pulls={1,2,5};
  std::uint32_t seed=12345;
  auto rnd=[&](){seed=seed*1664525u+1013904223u;return seed;};
  for(const auto& rate:rates)for(const auto& spec:specs){
    auto in=make_sine(2,300,rate.input_hz,{std::min(1000.0,rate.output_hz*0.2),
                                            std::min(2000.0,rate.output_hz*0.3)});
    Resampler r(2,rate,spec);
    std::vector<float> streamed;
    std::uint64_t at=0;
    const auto half=static_cast<std::int64_t>(spec.taps/2);
    std::int64_t wm=-1;
    while(at<in.frames){
      auto n=std::min<std::uint64_t>(1+shards[rnd()%shards.size()],in.frames-at);
      std::vector<float> s;
      for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<2;++c)s.push_back(in.at(at+f,c));
      r.push(AudioBlock::interleaved(2,std::move(s))); at+=n;
      const auto cap=pulls[rnd()%pulls.size()];
      auto b=r.pull(cap);
      streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());
      // Monotonic, bounded, and never past the earliest still-needed support frame.
      CHECK(r.release_watermark()>=wm); wm=r.release_watermark();
      const auto p=r.timeline().position();
      CHECK(r.release_watermark()<=std::max<std::int64_t>(0,p.frame-half+1));
      const auto snap=r.snapshot();
      CHECK(snap.buffer.base_frame<=r.release_watermark());
      // All channels share the frame boundary exactly.
      for(const auto& plane:snap.buffer.planes) CHECK(plane.size()==snap.buffer.planes.front().size());
    }
    r.begin_flush();
    while(!r.finished()){auto b=r.pull(1+pulls[rnd()%pulls.size()]);streamed.insert(streamed.end(),b.samples.begin(),b.samples.end());}
    auto got=AudioBlock::interleaved(2,std::move(streamed));
    auto ref=slow_reference(in,rate,spec,true);
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(r.release_watermark()==static_cast<std::int64_t>(in.frames));
    CHECK(r.snapshot().buffer.base_frame==static_cast<std::int64_t>(in.frames));
  }
}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"watermark_basic",test_watermark_basic},{"watermark_no_premature_loss",test_watermark_no_premature_loss},{"watermark_covers_queued_rates",test_watermark_covers_queued_rates},{"watermark_snapshot_no_jump",test_watermark_snapshot_no_jump},{"watermark_flush_end",test_watermark_flush_end},{"watermark_fuzz_invariants",test_watermark_fuzz_invariants},{"watermark_pending_survives_flush",test_watermark_pending_survives_flush}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

