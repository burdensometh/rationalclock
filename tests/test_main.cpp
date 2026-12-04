#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"
#include "rationalclock/export_session.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>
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

// ---------------------------------------------------------------------------
// Recoverable export session tests
// ---------------------------------------------------------------------------
std::string read_binary_file(const std::string& path){
  std::ifstream in(path,std::ios::binary);
  if(!in) throw Error("cannot read file: "+path);
  std::ostringstream ss; ss<<in.rdbuf();
  if(in.bad()) throw Error("failed reading file: "+path);
  return ss.str();
}
void write_binary_file(const std::string& path,const std::string& data){
  std::ofstream out(path,std::ios::binary|std::ios::trunc);
  if(!out) throw Error("cannot write file: "+path);
  out.write(data.data(),static_cast<std::streamsize>(data.size()));
  if(!out) throw Error("write failed: "+path);
}
void append_binary_bytes(const std::string& path,const std::string& data){
  std::ofstream out(path,std::ios::binary|std::ios::app);
  if(!out) throw Error("cannot append file: "+path);
  out.write(data.data(),static_cast<std::streamsize>(data.size()));
  if(!out) throw Error("append failed: "+path);
}
std::string read_file_range(const std::string& path,std::uint64_t offset,std::uint64_t length){
  std::ifstream in(path,std::ios::binary);
  if(!in) throw Error("cannot open file range: "+path);
  in.seekg(static_cast<std::streamoff>(offset));
  std::string out(static_cast<std::size_t>(length),'\0');
  in.read(&out[0],static_cast<std::streamsize>(length));
  if(!in) throw Error("cannot read file range: "+path);
  return out;
}
void remove_session_files(const std::string& wav,const std::string& ck){
  std::remove(wav.c_str()); std::remove(ck.c_str()); std::remove((ck+".tmp").c_str());
}
ExportSessionConfig export_test_config(std::uint32_t channels=2,std::uint32_t out_hz=44100,
                                       std::uint32_t in_hz=48000,
                                       const std::string& identity="rc-test-source-identity"){
  ExportSessionConfig c;
  c.channels=channels; c.sample_rate=out_hz;
  c.source_rate=Rate{in_hz,out_hz};
  c.kernel=KernelSpec{};
  c.source_identity=identity;
  return c;
}
void push_source_slice(Resampler& r,const AudioBlock& in,std::uint64_t at,std::uint64_t n){
  std::vector<float> chunk; chunk.reserve(static_cast<std::size_t>(n)*in.channels);
  for(std::uint64_t f=0;f<n;++f)
    for(std::uint32_t c=0;c<in.channels;++c) chunk.push_back(in.at(at+f,c));
  r.push(AudioBlock::interleaved(in.channels,std::move(chunk)));
}
// Feed [from,to) in slices; after each push drain every emittable frame into
// the session and commit the bound resampler state.
std::uint64_t export_forward(WavExportSession& s,Resampler& r,const AudioBlock& in,
                             std::uint64_t from,std::uint64_t to,std::uint64_t slice){
  std::uint64_t at=from;
  while(at<to){
    const std::uint64_t n=std::min<std::uint64_t>(slice,to-at);
    push_source_slice(r,in,at,n);
    while(true){ auto b=r.pull(256); if(b.frames==0) break; s.write(b); }
    s.commit(r.snapshot());
    at+=n;
  }
  return at;
}
void export_flush(WavExportSession& s,Resampler& r){
  r.begin_flush();
  while(!r.finished()){
    auto b=r.pull(113);
    if(b.frames!=0) s.write(b);
    s.commit(r.snapshot());
  }
}

void test_sha256_vectors(){
  CHECK(sha256_hex(std::string(""))=="e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha256_hex(std::string("abc"))=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(sha256_hex(std::string("abcdefghijklmnopqrstuvwxyz"))=="71c480df93d6ae2f1efad1447c66c9525e316218cf51fc8d9ed832f2daf18b73");
}

void test_export_session_happy(){
  auto in=make_sine(2,700,48000,{997.0,3103.0},0.7);
  const std::string wav="rc-exp-happy.wav", ck="rc-exp-happy.rcp", one="rc-exp-happy-one.wav";
  remove_session_files(wav,ck); std::remove(one.c_str());
  const auto cfg=export_test_config();
  std::string session_bytes; ExportResult res{};
  {
    Resampler r(2,Rate{48000,44100});
    auto s=WavExportSession::create(wav,ck,cfg,r.snapshot());
    export_forward(s,r,in,0,in.frames,53);
    export_flush(s,r);
    res=s.finish();
    CHECK(s.sealed());
    session_bytes=read_binary_file(wav);
  }
  {
    Resampler r(2,Rate{48000,44100});
    r.push(in); r.begin_flush();
    auto expected=collect(r,29);
    write_wav_pcm16(one,44100,expected);
    CHECK(session_bytes==read_binary_file(one));
    auto got=read_wav(wav);
    auto ref=slow_reference(in,Rate{48000,44100},{},true);
    CHECK(got.sample_rate==44100);
    CHECK(got.audio.frames==ref.frames);
    CHECK(res.frames==got.audio.frames);
    CHECK(max_abs_error(got.audio,ref)<2e-5);
  }
  remove_session_files(wav,ck); std::remove(one.c_str());
}

void test_export_session_crash_resume(){
  auto in=make_sine(2,1400,48000,{997.0,3103.0},0.7);
  const std::string wav="rc-exp-crash.wav", ck="rc-exp-crash.rcp";
  const std::string clean_wav="rc-exp-clean.wav", clean_ck="rc-exp-clean.rcp";
  const std::string one="rc-exp-crash-one.wav";
  remove_session_files(wav,ck); remove_session_files(clean_wav,clean_ck); std::remove(one.c_str());
  const auto cfg=export_test_config();

  // Clean session run with a different slice schedule.
  {
    Resampler r(2,Rate{48000,44100});
    auto s=WavExportSession::create(clean_wav,clean_ck,cfg,r.snapshot());
    export_forward(s,r,in,0,in.frames,97);
    export_flush(s,r);
    auto res=s.finish();
    CHECK(res.frames>1000);
  }
  // One-shot reference WAV.
  {
    Resampler r(2,Rate{48000,44100});
    r.push(in); r.begin_flush();
    auto expected=collect(r,29);
    write_wav_pcm16(one,44100,expected);
  }

  // Crash scenario: exactly three committed 137-frame slices, then one further
  // slice whose output is written but never committed; destruction flushes it.
  std::uint64_t bound_input_frames=0;
  std::uint64_t committed_frames_at_crash=0;
  {
    Resampler r(2,Rate{48000,44100});
    auto s=WavExportSession::create(wav,ck,cfg,r.snapshot());
    std::uint64_t at=0; int commits=0;
    while(at<in.frames && commits<3){
      const std::uint64_t n=std::min<std::uint64_t>(137,in.frames-at);
      push_source_slice(r,in,at,n);
      while(true){ auto b=r.pull(256); if(b.frames==0) break; s.write(b); }
      s.commit(r.snapshot());
      at+=n; ++commits;
      committed_frames_at_crash=r.snapshot().emitted_frames;
    }
    bound_input_frames=r.snapshot().buffer.committed_frames;
    CHECK(bound_input_frames==411);
    if(at<in.frames){
      const std::uint64_t n=std::min<std::uint64_t>(137,in.frames-at);
      push_source_slice(r,in,at,n);
      while(true){ auto b=r.pull(256); if(b.frames==0) break; s.write(b); }
      // No commit: these bytes are the uncommitted tail.
    }
    // Session destructor closes the WAV, flushing the uncommitted PCM tail.
  }
  // Simulate a torn partial-frame write on top of the uncommitted tail.
  append_binary_bytes(wav,std::string("\xDE\xAD\xBE\xEF\x01\x02\x03",7));
  const std::uint64_t size_crashed=static_cast<std::uint64_t>(std::filesystem::file_size(wav));

  {
    auto s=WavExportSession::resume(wav,ck,cfg);
    CHECK(s.ledger().size()==3);
    CHECK(s.committed_frames()==committed_frames_at_crash);
    const std::uint64_t committed_bytes=s.committed_pcm_bytes();
    CHECK(committed_bytes==committed_frames_at_crash*4);
    CHECK(committed_bytes%4==0); // complete stereo PCM16 frames
    const std::uint64_t size_after_trunc=static_cast<std::uint64_t>(std::filesystem::file_size(wav));
    CHECK(size_after_trunc==44+committed_bytes);
    CHECK(size_crashed>size_after_trunc); // uncommitted tail (whole frames + torn bytes) removed
    const std::string committed_data_prefix=read_file_range(wav,44,committed_bytes);

    // Rebuild the source from the checkpoint-bound state and continue feeding
    // exactly the input frames the bound state has not consumed.
    Resampler r(decode_state(s.bound_source_state()));
    CHECK(r.snapshot().buffer.committed_frames==bound_input_frames);
    export_forward(s,r,in,bound_input_frames,in.frames,137);
    export_flush(s,r);
    ExportResult res=s.finish();
    CHECK(res.segments>3);

    const std::string final_wav=read_binary_file(wav);
    CHECK(final_wav.size()==44+res.pcm_bytes);
    // Committed PCM bytes were never rewritten or re-quantized.
    CHECK(final_wav.compare(44,static_cast<std::size_t>(committed_bytes),committed_data_prefix)==0);
    // The recovered export is byte-identical to uninterrupted exports.
    CHECK(final_wav==read_binary_file(clean_wav));
    CHECK(final_wav==read_binary_file(one));

    auto got=read_wav(wav);
    auto ref=slow_reference(in,Rate{48000,44100},{},true);
    CHECK(got.audio.frames==ref.frames);
    CHECK(max_abs_error(got.audio,ref)<2e-5);

    // Every checkpoint binding is internally consistent.
    const ExportCheckpoint& cp=s.checkpoint();
    CHECK(cp.sealed);
    CHECK(cp.config.matches(cfg));
    std::uint64_t expect_frames=0, expect_bytes=0;
    for(std::size_t i=0;i<cp.ledger.size();++i){
      const ExportSegment& seg=cp.ledger[i];
      CHECK(seg.index==i);
      CHECK(seg.first_frame==expect_frames);
      CHECK(seg.pcm_offset==expect_bytes);
      CHECK(seg.frame_count!=0);
      CHECK(seg.pcm_bytes==seg.frame_count*4);
      CHECK(sha256_hex(read_file_range(wav,44+seg.pcm_offset,seg.pcm_bytes))==seg.pcm_sha256);
      expect_frames+=seg.frame_count;
      expect_bytes+=seg.pcm_bytes;
    }
    CHECK(expect_frames==cp.committed_frames);
    CHECK(expect_bytes==cp.committed_pcm_bytes);
    CHECK(cp.source_state_sha256==sha256_hex(cp.source_state_text));
    CHECK(cp.prefix_sha256==sha256_file_hex(wav));
  }
  remove_session_files(wav,ck); remove_session_files(clean_wav,clean_ck); std::remove(one.c_str());
}

void test_export_session_mismatch_refuses(){
  const std::string wav="rc-exp-mismatch.wav", ck="rc-exp-mismatch.rcp";
  remove_session_files(wav,ck);
  const auto cfg=export_test_config();
  {
    auto in=make_sine(2,240,48000,{1200.0,2600.0});
    Resampler r(2,Rate{48000,44100});
    auto s=WavExportSession::create(wav,ck,cfg,r.snapshot());
    push_source_slice(r,in,0,in.frames);
    auto b=r.pull(64); if(b.frames) s.write(b); s.commit(r.snapshot());
    auto b2=r.pull(64); if(b2.frames) s.write(b2); s.commit(r.snapshot());
    CHECK(s.ledger().size()==2);
  }
  const std::string wav_before=read_binary_file(wav);
  const std::string ck_before=read_binary_file(ck);

  auto expect_refuse=[&](const ExportSessionConfig& bad){
    bool threw=false;
    try{ WavExportSession::resume(wav,ck,bad); }
    catch(const Error&){ threw=true; }
    CHECK(threw);
  };
  auto bad=cfg; bad.sample_rate=48000; expect_refuse(bad);
  bad=cfg; bad.channels=1; expect_refuse(bad);
  bad=cfg; bad.source_rate=Rate{48000,32000}; expect_refuse(bad);
  bad=cfg; bad.source_rate=Rate{44100,44100}; expect_refuse(bad);
  bad=cfg; bad.kernel.taps=15; expect_refuse(bad);
  bad=cfg; bad.kernel.phases=64; expect_refuse(bad);
  bad=cfg; bad.kernel.cutoff=0.5; expect_refuse(bad);
  bad=cfg; bad.kernel.window=WindowKind::Hann; expect_refuse(bad);
  bad=cfg; bad.source_identity="a-different-source"; expect_refuse(bad);
  // Every refused resume leaves both files byte-for-byte untouched.
  CHECK(read_binary_file(wav)==wav_before);
  CHECK(read_binary_file(ck)==ck_before);

  bool threw=false;
  try{ WavExportSession::resume(wav,"rc-exp-missing.rcp",cfg); }catch(const Error&){ threw=true; }
  CHECK(threw);
  threw=false;
  try{ Resampler r(2,Rate{48000,44100}); WavExportSession::create(wav,ck,cfg,r.snapshot()); }
  catch(const Error&){ threw=true; }
  CHECK(threw); // checkpoint already exists -> create refuses

  // Tampered committed WAV byte -> prefix verification fails and no truncation
  // or rewrite happens.
  std::string wav_tampered=wav_before;
  wav_tampered[44+10] = static_cast<char>(static_cast<unsigned char>(wav_tampered[44+10]) ^ 0xFF);
  write_binary_file(wav,wav_tampered);
  threw=false;
  try{ WavExportSession::resume(wav,ck,cfg); }catch(const Error&){ threw=true; }
  CHECK(threw);
  CHECK(read_binary_file(wav)==wav_tampered);

  // Tampered checkpoint payload -> self-checksum failure.
  write_binary_file(wav,wav_before);
  std::string ck_tampered=ck_before;
  const std::string needle="prefix_sha256=";
  const auto pos=ck_tampered.find(needle);
  CHECK(pos!=std::string::npos);
  const auto hex_pos=pos+needle.size();
  ck_tampered[hex_pos] = (ck_tampered[hex_pos]=='0' ? '1' : '0');
  write_binary_file(ck,ck_tampered);
  threw=false;
  try{ WavExportSession::resume(wav,ck,cfg); }catch(const Error&){ threw=true; }
  CHECK(threw);
  CHECK(read_binary_file(ck)==ck_tampered);

  remove_session_files(wav,ck);
}

void test_export_session_seal_idempotent(){
  const std::string wav="rc-exp-seal.wav", ck="rc-exp-seal.rcp";
  remove_session_files(wav,ck);
  const auto cfg=export_test_config(1,44100,48000,"rc-seal-mono-source");
  auto in=make_sine(1,500,48000,{880.0},0.7);
  std::string sealed_bytes;
  {
    Resampler r(1,Rate{48000,44100});
    auto s=WavExportSession::create(wav,ck,cfg,r.snapshot());
    export_forward(s,r,in,0,in.frames,64);
    export_flush(s,r);
    ExportResult res=s.finish();
    CHECK(res.frames>0);
    CHECK(res.pcm_bytes==res.frames*2);
    sealed_bytes=read_binary_file(wav);
    auto u32le=[&](std::size_t off){
      return static_cast<std::uint32_t>(static_cast<unsigned char>(sealed_bytes[off])) |
             (static_cast<std::uint32_t>(static_cast<unsigned char>(sealed_bytes[off+1]))<<8) |
             (static_cast<std::uint32_t>(static_cast<unsigned char>(sealed_bytes[off+2]))<<16) |
             (static_cast<std::uint32_t>(static_cast<unsigned char>(sealed_bytes[off+3]))<<24);
    };
    CHECK(u32le(4)==36u+static_cast<std::uint32_t>(res.pcm_bytes));
    CHECK(u32le(40)==static_cast<std::uint32_t>(res.pcm_bytes));
    CHECK(sealed_bytes.size()==44+res.pcm_bytes);
    auto again=s.finish();
    CHECK(again.frames==res.frames);
    CHECK(read_binary_file(wav)==sealed_bytes); // repeated finish is a no-op
  }
  {
    auto s=WavExportSession::resume(wav,ck,cfg);
    CHECK(s.sealed());
    const std::string before=read_binary_file(wav);
    auto res=s.finish();
    CHECK(res.frames>0);
    CHECK(read_binary_file(wav)==before);
    auto got=read_wav(wav);
    CHECK(got.sample_rate==44100);
    CHECK(got.audio.channels==1);
  }
  remove_session_files(wav,ck);
}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors},{"sha256_vectors",test_sha256_vectors},{"export_session_happy",test_export_session_happy},{"export_session_crash_resume",test_export_session_crash_resume},{"export_session_mismatch_refuses",test_export_session_mismatch_refuses},{"export_session_seal_idempotent",test_export_session_seal_idempotent}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

