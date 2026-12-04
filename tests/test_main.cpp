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

void test_scheduled_rate_equivalence(){
  const std::uint32_t ch=1;
  const std::uint64_t N=900;
  const KernelSpec spec{31,1024,0.94,WindowKind::Blackman};
  auto in=make_sine(ch,N,48000,{1234.0});
  const std::vector<RateScheduleEntry> sched={{120,32000},{300,22050},{520,48000}};
  auto ref=slow_reference_scheduled(in,{48000,48000},spec,sched,true);
  CHECK(ref.frames==567); // exact deterministic length for this schedule/tail rule

  // Mode A: a single push and oversized pulls.
  {
    Resampler r(ch,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    r.push(in); r.begin_flush();
    auto got=collect(r,4096);
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(r.metrics().rate_changes==static_cast<std::uint64_t>(sched.size()));
    CHECK(r.snapshot().rate_generation==static_cast<std::uint64_t>(sched.size()));
    CHECK(r.rate_schedule_size()==0);
    CHECK(got.at(0,0)==ref.at(0,0)); // first sample of the initial segment
    for(const auto& e:sched) CHECK(got.at(e.at_output,0)==ref.at(e.at_output,0));
  }

  // Mode B: fine-grained input slicing and varying pull sizes.
  {
    Resampler r(ch,{48000,48000},spec);
    for(const auto& e:sched) r.schedule_rate_change(e.at_output,e.output_hz);
    std::vector<float> out;
    const std::vector<std::uint64_t> ps={1,2,17,3,64,5,91,128,37};
    const std::vector<std::size_t> qs={7,13,29,1000,11};
    std::uint64_t at=0; std::size_t pk=0,qk=0; int guard=0;
    while(true){
      if(at<in.frames){
        auto n=std::min<std::uint64_t>(ps[pk++%ps.size()],in.frames-at);
        std::vector<float> s; s.reserve(static_cast<std::size_t>(n));
        for(std::uint64_t f=0;f<n;++f) s.push_back(in.at(at+f,0));
        r.push(AudioBlock::interleaved(ch,std::move(s)));
        at+=n;
      }
      auto b=r.pull(qs[qk++%qs.size()]);
      out.insert(out.end(),b.samples.begin(),b.samples.end());
      if(at==in.frames && r.phase()==StreamPhase::Accepting) r.begin_flush();
      if(r.finished()) break;
      if(++guard>200000) throw Error("scheduled equivalence driver stuck");
    }
    auto got=AudioBlock::interleaved(ch,std::move(out));
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(got.at(0,0)==ref.at(0,0)); // first sample of the initial segment
    for(const auto& e:sched) CHECK(got.at(e.at_output,0)==ref.at(e.at_output,0));
  }

  // Mode C: in-memory snapshot/resume between the first and second boundary.
  {
    Resampler r(ch,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    std::vector<float> head; head.reserve(420);
    for(std::uint64_t f=0;f<420;++f) head.push_back(in.at(f,0));
    r.push(AudioBlock::interleaved(ch,std::move(head)));
    std::vector<float> prefix; std::size_t qk=0;
    const std::vector<std::size_t> qs={7,13,29}; int guard=0;
    while(r.metrics().emitted_output_frames<180){
      auto b=r.pull(qs[qk++%qs.size()]);
      prefix.insert(prefix.end(),b.samples.begin(),b.samples.end());
      if(++guard>100000) throw Error("snapshot prefix driver stuck");
    }
    auto st=r.snapshot();
    CHECK(st.rate_generation==1);
    CHECK(st.rate_schedule.size()==2);
    CHECK(st.rate_schedule[0].at_output==300);
    CHECK(st.rate_schedule[1].at_output==520);
    Resampler restored(st);
    std::vector<float> tail;
    for(std::uint64_t f=420;f<in.frames;++f) tail.push_back(in.at(f,0));
    restored.push(AudioBlock::interleaved(ch,std::move(tail)));
    restored.begin_flush();
    auto suffix=collect(restored,17);
    std::vector<float> joined=prefix;
    joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
    auto got=AudioBlock::interleaved(ch,std::move(joined));
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(restored.snapshot().rate_generation==3);
    CHECK(restored.rate_schedule_size()==0);
    CHECK(got.at(0,0)==ref.at(0,0)); // first sample of the initial segment
    for(const auto& e:sched) CHECK(got.at(e.at_output,0)==ref.at(e.at_output,0));
  }

  // Mode D: text codec snapshot/resume after the second boundary.
  {
    Resampler r(ch,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    const std::vector<std::uint64_t> ps={53,7,101}; std::size_t pk=0;
    std::uint64_t pushed=0; std::vector<float> prefix; std::size_t qk=0;
    const std::vector<std::size_t> qs={11,23}; int guard=0;
    while(r.metrics().emitted_output_frames<340){
      if(pushed<700){
        auto n=std::min<std::uint64_t>(ps[pk++%ps.size()],700-pushed);
        std::vector<float> s;
        for(std::uint64_t f=pushed;f<pushed+n;++f) s.push_back(in.at(f,0));
        r.push(AudioBlock::interleaved(ch,std::move(s)));
        pushed+=n;
      }
      auto b=r.pull(qs[qk++%qs.size()]);
      prefix.insert(prefix.end(),b.samples.begin(),b.samples.end());
      if(++guard>100000) throw Error("codec resume prefix driver stuck");
    }
    auto st=decode_state(encode_state_v2(r.snapshot()));
    CHECK(st.rate_generation==2);
    CHECK(st.rate_schedule.size()==1);
    CHECK(st.rate_schedule[0].at_output==520);
    Resampler restored(st);
    std::vector<float> rest;
    for(std::uint64_t f=pushed;f<in.frames;++f) rest.push_back(in.at(f,0));
    if(!rest.empty()) restored.push(AudioBlock::interleaved(ch,std::move(rest)));
    restored.begin_flush();
    auto suffix=collect(restored,19);
    std::vector<float> joined=prefix;
    joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
    auto got=AudioBlock::interleaved(ch,std::move(joined));
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(got.at(0,0)==ref.at(0,0)); // first sample of the initial segment
    for(const auto& e:sched) CHECK(got.at(e.at_output,0)==ref.at(e.at_output,0));
  }
}

void test_schedule_boundary_ownership(){
  const KernelSpec spec{9,64,0.9,WindowKind::Hann};
  auto in=make_sine(1,260,10.0,{1.7});
  const std::uint64_t K=25;
  const std::vector<RateScheduleEntry> sched={{K,6}};
  auto scheduled=slow_reference_scheduled(in,{10,10},spec,sched,true);
  auto plain=slow_reference(in,{10,10},spec,true);
  Resampler r(1,{10,10},spec);
  r.schedule_rate_change(K,6);
  r.push(in); r.begin_flush();
  auto got=collect(r,7);
  CHECK(got.frames==scheduled.frames);
  CHECK(max_abs_error(got,scheduled)<1e-6);
  CHECK(r.metrics().rate_changes==1);
  // Every frame before the boundary keeps the old step/kernel and is bit
  // identical to the uninterrupted old-generation stream.
  for(std::uint64_t f=0;f<K && f<plain.frames;++f)
    CHECK(got.at(f,0)==plain.at(f,0));
  // The boundary sample belongs wholly to the new side and matches the
  // segmented oracle (and differs from the old-rate value at that ordinal).
  CHECK(got.at(K,0)==scheduled.at(K,0));
  CHECK(got.at(K,0)!=plain.at(K,0));
}

void test_schedule_cancel_contract(){
  auto in=make_sine(1,700,48000,{1300.0});
  const KernelSpec spec{15,256,0.9,WindowKind::Hann};
  {
    Resampler r(1,{48000,44100},spec);
    r.push(in);
    auto before=r.pull(30);
    CHECK(before.frames==30);
    const auto p1=r.timeline().snapshot();
    r.schedule_rate_change(999,22050);
    CHECK(r.rate_schedule_size()==1);
    CHECK(r.has_rate_schedule_entry(999));
    // Cancelling a pending switch is a pure plan mutation: position and the
    // active rate are exactly unchanged.
    CHECK(r.cancel_rate_change(999)==true);
    CHECK(r.cancel_rate_change(999)==false);
    const auto p2=r.timeline().snapshot();
    CHECK(p1.position_num==p2.position_num);
    CHECK(p1.position_den==p2.position_den);
    CHECK(p1.output_count==p2.output_count);
    CHECK(r.timeline().rate().output_hz==44100);
    CHECK(r.rate_schedule_size()==0);
  }
  // A schedule that is cancelled before it fires produces the identical
  // stream to a run that never scheduled it, under identical chunking.
  auto run=[&](bool scheduleThenCancel){
    Resampler r(1,{48000,44100},spec);
    if(scheduleThenCancel){
      r.schedule_rate_change(123,22050);
      CHECK(r.cancel_scheduled_rate_change(123)==true);
    }
    std::vector<float> out;
    const std::vector<std::uint64_t> ps={3,19,7,64};
    const std::vector<std::size_t> qs={5,13,29};
    std::uint64_t at=0; std::size_t pk=0,qk=0; int guard=0;
    while(true){
      if(at<in.frames){
        auto n=std::min<std::uint64_t>(ps[pk++%ps.size()],in.frames-at);
        std::vector<float> s;
        for(std::uint64_t f=0;f<n;++f) s.push_back(in.at(at+f,0));
        r.push(AudioBlock::interleaved(1,std::move(s)));
        at+=n;
      }
      auto b=r.pull(qs[qk++%qs.size()]);
      out.insert(out.end(),b.samples.begin(),b.samples.end());
      if(at==in.frames && r.phase()==StreamPhase::Accepting) r.begin_flush();
      if(r.finished()) break;
      if(++guard>200000) throw Error("cancel equivalence driver stuck");
    }
    return AudioBlock::interleaved(1,std::move(out));
  };
  auto plain=run(false);
  auto cancelled=run(true);
  CHECK(plain.frames==cancelled.frames);
  CHECK(max_abs_error(plain,cancelled)==0.0);
  // Cancelling a far-future entry while flushing leaves the tail unchanged.
  {
    Resampler r(1,{48000,44100},spec);
    r.schedule_rate_change(100000,16000);
    r.push(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+120)));
    r.begin_flush();
    r.cancel_all_rate_changes();
    CHECK(r.rate_schedule_size()==0);
    auto got=collect(r,9);
    auto ref=slow_reference(AudioBlock::interleaved(1,std::vector<float>(in.samples.begin(),in.samples.begin()+120)),
                            {48000,44100},spec,true);
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
  }
}

void test_schedule_validation_and_aliases(){
  bool threw=false;
  auto expectThrow=[&](const std::function<void()>& fn){
    threw=false;
    try{ fn(); }catch(const Error&){ threw=true; }
    CHECK(threw);
  };
  expectThrow([]{ Resampler r(1,{48000,44100}); r.schedule_rate_change(10,32000);
                   r.schedule_rate_change(10,48000); });
  expectThrow([]{ Resampler r(1,{48000,44100}); r.schedule_rate_change(10,0); });
  expectThrow([]{ Resampler r(1,{48000,44100}); r.schedule_rate_change(10,900000); });
  expectThrow([]{ Resampler r(1,{48000,44100});
                   r.schedule_rate_changes({{10,32000},{10,48000}}); });
  {
    Resampler r(1,{48000,44100});
    auto in=make_sine(1,200,48000,{440.0});
    r.push(in); r.pull(50);
    expectThrow([&]{ r.schedule_rate_change(10,32000); }); // ordinal already delivered
  }
  {
    Resampler r(1,{10,10},KernelSpec{5,64,0.9,WindowKind::Hann});
    r.push(AudioBlock::interleaved(1,{1,0,0,0}));
    r.begin_flush();
    expectThrow([&]{ r.schedule_rate_change(2,8); });
  }
  // The documented naming variants all drive the same plan.
  {
    Resampler r(1,{48000,48000});
    r.schedule_output_rate_change(3,32000);
    r.schedule_rate(7,22050);
    r.add_rate_schedule_entry(11,48000);
    r.schedule(13,16000);
    r.schedule_rate_change(RateScheduleEntry{17, 44100});
    CHECK(r.rate_schedule_size()==5);
    CHECK(r.rate_schedule()[0].at_output==3);
    CHECK(r.scheduled_rate_changes().size()==5);
    CHECK(r.pending_rate_changes().size()==5);
    CHECK(r.cancel_scheduled_rate_change(7)==true);
    CHECK(r.remove_rate_schedule_entry(11)==true);
    CHECK(r.cancel_rate_change(99999)==false);
    CHECK(r.rate_schedule_size()==3);
    r.clear_rate_schedule();
    CHECK(r.rate_schedule_size()==0);
    CHECK(r.pending_rate_changes().empty());
  }
  // Persisted schedules are validated on decode.
  const std::string bad_rate=
    "RATIONALCLOCK_STATE\nversion=2\ninput_hz=48000\noutput_hz=44100\n"
    "position_num=0\nposition_den=1\noutput_count=0\nchannels=1\nbase_frame=0\ncommitted_frames=0\n"
    "taps=5\nphases=32\ncutoff=0.9\nwindow=hann\nphase=accepting\nemitted_frames=0\nrate_generation=0\n"
    "rate_schedule_count=1\nrate_schedule_0=5:0\nplane0=\n";
  expectThrow([&]{ decode_state(bad_rate); });
  const std::string dup_ordinal=
    "RATIONALCLOCK_STATE\nversion=2\ninput_hz=48000\noutput_hz=44100\n"
    "position_num=0\nposition_den=1\noutput_count=0\nchannels=1\nbase_frame=0\ncommitted_frames=0\n"
    "taps=5\nphases=32\ncutoff=0.9\nwindow=hann\nphase=accepting\nemitted_frames=0\nrate_generation=0\n"
    "rate_schedule_count=2\nrate_schedule_0=10:32000\nrate_schedule_1=10:48000\nplane0=\n";
  expectThrow([&]{ decode_state(dup_ordinal); });
  const std::string past_boundary=
    "RATIONALCLOCK_STATE\nversion=2\ninput_hz=48000\noutput_hz=44100\n"
    "position_num=4\nposition_den=3\noutput_count=1\nchannels=1\nbase_frame=0\ncommitted_frames=4\n"
    "taps=5\nphases=32\ncutoff=0.9\nwindow=hann\nphase=accepting\nemitted_frames=1\nrate_generation=0\n"
    "rate_schedule_count=1\nrate_schedule_0=0:32000\nplane0=0,0,0,0\n";
  expectThrow([&]{ decode_state(past_boundary); });
}

void test_schedule_generation_resume(){
  auto in=make_sine(1,500,48000,{991.0});
  const KernelSpec spec{15,128,0.9,WindowKind::Hann};
  const std::vector<RateScheduleEntry> sched={{50,32000},{150,22050}};
  auto ref=slow_reference_scheduled(in,{48000,48000},spec,sched,true);
  // Snapshot exactly at the first boundary ordinal while the entry is still
  // pending: the schedule must survive codec roundtrip and fire once after
  // resume, alongside the later boundary.
  {
    Resampler r(1,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    r.push(in);
    auto pre=r.pull(50);
    CHECK(pre.frames==50);
    auto st=decode_state(encode_state_v2(r.snapshot()));
    CHECK(st.rate_generation==0);
    CHECK(st.rate_schedule.size()==2);
    Resampler restored(st);
    restored.begin_flush();
    auto suffix=collect(restored,13);
    std::vector<float> joined=pre.samples;
    joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
    auto got=AudioBlock::interleaved(1,std::move(joined));
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(restored.snapshot().rate_generation==2);
    CHECK(restored.metrics().rate_changes==2);
    CHECK(restored.rate_schedule_size()==0);
  }
  // Snapshot after the first boundary fired: it must not fire a second time
  // after restore; only the pending later boundary remains.
  {
    Resampler r(1,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    r.push(in);
    auto pre=r.pull(80);
    CHECK(pre.frames==80);
    CHECK(r.snapshot().rate_generation==1);
    auto st=r.snapshot();
    CHECK(st.rate_schedule.size()==1);
    CHECK(st.rate_schedule[0].at_output==150);
    Resampler restored(st);
    restored.begin_flush();
    auto suffix=collect(restored,13);
    std::vector<float> joined=pre.samples;
    joined.insert(joined.end(),suffix.samples.begin(),suffix.samples.end());
    auto got=AudioBlock::interleaved(1,std::move(joined));
    CHECK(got.frames==ref.frames);
    CHECK(max_abs_error(got,ref)<1e-6);
    CHECK(restored.snapshot().rate_generation==2);
    CHECK(restored.rate_schedule_size()==0);
  }
  // File-backed snapshot preserves the schedule as well.
  {
    Resampler r(1,{48000,48000},spec);
    r.schedule_rate_changes(sched);
    r.push(in); r.pull(60);
    save_state("rationalclock-schedule-test.rcs", r.snapshot());
    auto st=load_state("rationalclock-schedule-test.rcs");
    CHECK(st.rate_generation==1);
    CHECK(st.rate_schedule.size()==1);
    CHECK(st.rate_schedule[0].at_output==150);
    std::remove("rationalclock-schedule-test.rcs");
  }
}
} // namespace
int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"schedule_equivalence",test_scheduled_rate_equivalence},{"schedule_boundary_ownership",test_schedule_boundary_ownership},{"schedule_cancel_contract",test_schedule_cancel_contract},{"schedule_validation_aliases",test_schedule_validation_and_aliases},{"schedule_generation_resume",test_schedule_generation_resume}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

