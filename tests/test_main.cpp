#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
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

void test_wav_roundtrip(){auto in=AudioBlock::interleaved(2,{-1,-.5f,0,.5f,1,.25f});std::string path="rationalclock-test.wav";write_wav_pcm16(path,44100,in);auto got=read_wav(path);CHECK(got.sample_rate==44100);CHECK(got.audio.frames==3);CHECK(std::abs(got.audio.at(1,1)-.5)<1e-4);CHECK(got.audio.at(0,0)==-1.0f);CHECK(got.valid_bits==16&&got.container_bits==16);CHECK(!got.extensible);CHECK(got.channel_mask==0);std::remove(path.c_str());}

// --- helpers for the extensible WAV tests ---------------------------------
std::vector<char> make_fmt_payload(std::uint16_t format,std::uint16_t channels,
                                   std::uint32_t rate,std::uint16_t block_align,
                                   std::uint16_t bits,std::uint16_t valid_bits,
                                   std::uint32_t mask,const unsigned char* guid){
  std::vector<char> p;auto u16=[&](std::uint16_t v){p.push_back(static_cast<char>(v&0xff));p.push_back(static_cast<char>((v>>8)&0xff));};auto u32=[&](std::uint32_t v){for(int i=0;i<4;++i)p.push_back(static_cast<char>((v>>(8*i))&0xff));};
  u16(format);u16(channels);u32(rate);u32(rate*block_align);u16(block_align);u16(bits);
  if(format==0xFFFE){u16(22);u16(valid_bits);u32(mask);
    static const unsigned char pcm_guid[16]={0x01,0,0,0,0,0,0x10,0,0x80,0,0,0xAA,0,0x38,0x9B,0x71};
    const unsigned char* g=guid?guid:pcm_guid;
    for(int i=0;i<16;++i)p.push_back(static_cast<char>(g[i]));}
  return p;
}
void write_chunk(std::ostream& out,const char* tag,const std::vector<char>& body){
  out.write(tag,4);std::uint32_t n=static_cast<std::uint32_t>(body.size());
  for(int i=0;i<4;++i)out.put(static_cast<char>((n>>(8*i))&0xff));
  if(!body.empty())out.write(body.data(),static_cast<std::streamsize>(body.size()));
  if(n&1)out.put('\0');
}
std::vector<char> frame_bytes(const std::vector<float>& vals){
  std::vector<char> b;for(float v:vals){auto q=quantize_pcm16(v);b.push_back(static_cast<char>(q&0xff));b.push_back(static_cast<char>((q>>8)&0xff));}return b;
}
std::string write_raw_wav(const std::vector<std::pair<std::string,std::vector<char>>>& chunks,const std::vector<char>* pre_fmt_unknown=nullptr){
  std::string path="rationalclock-raw.wav";std::ofstream out(path,std::ios::binary|std::ios::trunc);
  std::uint32_t body=0;for(auto& c:chunks){body+=8+static_cast<std::uint32_t>(c.second.size())+(c.second.size()&1);}
  if(pre_fmt_unknown)body+=8+static_cast<std::uint32_t>(pre_fmt_unknown->size())+((*pre_fmt_unknown).size()&1);
  out.write("RIFF",4);std::uint32_t riff=4+body;for(int i=0;i<4;++i)out.put(static_cast<char>((riff>>(8*i))&0xff));
  out.write("WAVE",4);
  if(pre_fmt_unknown)write_chunk(out,"LIST",*pre_fmt_unknown);
  for(auto& c:chunks)write_chunk(out,c.first.c_str(),c.second);
  out.close();return path;
}

void test_wav_extensible_multichannel(){
  auto in=AudioBlock::interleaved(6,{1,2,3,4,5,6, 7,8,9,10,11,12});
  write_wav_pcm16("rc-6ch.wav",48000,in);
  // Extensible header: format tag 0xFFFE, mask 0x3F (5.1).
  std::ifstream hdr("rc-6ch.wav",std::ios::binary);std::vector<char> all(48);hdr.read(all.data(),48);
  CHECK(std::string(all.data(),4)=="RIFF");CHECK(std::string(all.data()+8,4)=="WAVE");
  std::uint16_t fmt=0;std::memcpy(&fmt,all.data()+20,2);CHECK(fmt==0xFFFE);
  std::uint32_t mask=0;std::memcpy(&mask,all.data()+40,4);CHECK(mask==0x3F);
  std::remove("rc-6ch.wav");
}
void test_wav_extensible_roundtrip(){
  auto in=AudioBlock::interleaved(4,{1,-1,.5f,-.5f, .75f,-.75f,.25f,-.25f});
  write_wav_extensible("rc-ext.wav",32000,0x33,in);
  auto got=read_wav("rc-ext.wav");CHECK(got.sample_rate==32000);CHECK(got.audio.channels==4);
  CHECK(got.audio.frames==2);CHECK(got.channel_mask==0x33);CHECK(got.valid_bits==16&&got.container_bits==16);
  CHECK(got.extensible);CHECK(std::abs(got.audio.at(0,0)-1)<1e-4);CHECK(std::abs(got.audio.at(0,3)+.5)<1e-4);
  CHECK(std::abs(got.audio.at(1,1)+.75)<1e-4);CHECK(std::abs(got.audio.at(1,2)-.25)<1e-4);
  std::remove("rc-ext.wav");
}
void test_wav_channel_order_preserved(){
  auto in=AudioBlock::interleaved(3,{0.1f,0.2f,0.3f, 0.4f,0.5f,0.6f});
  write_wav_extensible("rc-order.wav",44100,0x7,in);
  auto got=read_wav("rc-order.wav");CHECK(got.audio.frames==2);
  for(int f=0;f<2;++f)for(int c=0;c<3;++c)CHECK(std::abs(got.audio.at(f,c)-in.at(f,c))<1e-4);
  std::remove("rc-order.wav");
}
void test_wav_multiple_data_chunks(){
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,16,0x3,nullptr)});
  chunks.push_back({"data",frame_bytes({0.1f,0.2f})});
  chunks.push_back({"junk",{'x','y','z'}});
  chunks.push_back({"data",frame_bytes({0.3f,0.4f,0.5f,0.6f})});
  auto path=write_raw_wav(chunks);
  auto got=read_wav(path);CHECK(got.audio.channels==2);CHECK(got.audio.frames==3);
  CHECK(std::abs(got.audio.at(0,0)-0.1f)<1e-4);CHECK(std::abs(got.audio.at(2,1)-0.6f)<1e-4);
  std::remove(path.c_str());
}
void test_wav_data_split_midframe(){
  // Two data chunks whose boundary falls mid-frame: the payloads are slices of
  // one continuous interleaved stream and must be joined before decoding.
  auto all=frame_bytes({0.1f,0.2f,0.3f,0.4f}); // two stereo frames, 8 bytes
  std::vector<char> first(all.begin(),all.begin()+3);   // frame split after 3 bytes
  std::vector<char> second(all.begin()+3,all.end());
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,16,0x3,nullptr)});
  chunks.push_back({"data",first});
  chunks.push_back({"data",second});
  auto path=write_raw_wav(chunks);
  auto got=read_wav(path);CHECK(got.audio.frames==2);
  CHECK(std::abs(got.audio.at(0,1)-0.2f)<1e-4);CHECK(std::abs(got.audio.at(1,0)-0.3f)<1e-4);
  CHECK(std::abs(got.audio.at(1,1)-0.4f)<1e-4);std::remove(path.c_str());
}
void test_wav_unknown_chunk_before_data(){
  std::vector<char> junk(7,'Q'); // odd size exercises pad-byte skip
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(1,1,48000,2,16,16,0,nullptr)});
  chunks.push_back({"data",frame_bytes({0.5f,-1.0f,0.0f})});
  auto path=write_raw_wav(chunks,&junk);
  auto got=read_wav(path);CHECK(got.audio.frames==3);CHECK(std::abs(got.audio.at(0,0)-0.5f)<1e-4);
  CHECK(got.audio.at(1,0)==-1.0f);std::remove(path.c_str());
}
void test_wav_truncated_fails_cleanly(){
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,16,0x3,nullptr)});
  chunks.push_back({"data",frame_bytes({0.1f,0.2f})}); // one full stereo frame
  auto path=write_raw_wav(chunks);
  std::ifstream f(path,std::ios::binary);std::vector<char> raw((std::istreambuf_iterator<char>(f)),std::istreambuf_iterator<char>());f.close();
  // Locate the data chunk size field and claim 4 more bytes than are stored.
  std::size_t at=0;for(std::size_t i=12;i+4<=raw.size();++i){if(std::memcmp(raw.data()+i,"data",4)==0){at=i;break;}}
  CHECK(at!=0);
  std::uint32_t sz=0;std::memcpy(&sz,raw.data()+at+4,4);
  std::uint32_t bad=sz+4;std::memcpy(raw.data()+at+4,&bad,4);
  std::ofstream o(path,std::ios::binary|std::ios::trunc);o.write(raw.data(),static_cast<std::streamsize>(raw.size()));o.close();
  bool threw=false;try{(void)read_wav(path);}catch(const Error&){threw=true;}CHECK(threw);std::remove(path.c_str());
}
void test_wav_non_pcm_subformat_rejected(){
  unsigned char bad_guid[16]={0x03,0x00,0x00,0x00,0x00,0x00,0x10,0x00,0x80,0x00,0x00,0xAA,0x00,0x38,0x9B,0x71}; // IEEE float
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,16,0x3,bad_guid)});
  chunks.push_back({"data",frame_bytes({0.1f,0.2f})});
  auto path=write_raw_wav(chunks);
  bool threw=false;try{(void)read_wav(path);}catch(const Error&){threw=true;}CHECK(threw);std::remove(path.c_str());
}
void test_wav_valid_container_mismatch_rejected(){
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,8,0x3,nullptr)}); // 16-bit container, 8 valid bits
  chunks.push_back({"data",frame_bytes({0.1f,0.2f})});
  auto path=write_raw_wav(chunks);
  bool threw=false;try{(void)read_wav(path);}catch(const Error&){threw=true;}CHECK(threw);std::remove(path.c_str());
}
void test_wav_channel_mask_mismatch_rejected(){
  std::vector<std::pair<std::string,std::vector<char>>> chunks;
  chunks.push_back({"fmt ",make_fmt_payload(0xFFFE,2,44100,4,16,16,0x7,nullptr)}); // 3 bits but 2 channels
  chunks.push_back({"data",frame_bytes({0.1f,0.2f})});
  auto path=write_raw_wav(chunks);
  bool threw=false;try{(void)read_wav(path);}catch(const Error&){threw=true;}CHECK(threw);std::remove(path.c_str());
}
void test_wav_writer_rejects_mask_mismatch(){
  auto in=AudioBlock::interleaved(4,{1,2,3,4});
  bool threw=false;try{write_wav_extensible("rc-badmask.wav",44100,0x7,in);}catch(const Error&){threw=true;}CHECK(threw);
  std::remove("rc-badmask.wav");
}

void test_spectrum_and_alias(){auto tone=make_sine(1,4800,48000,{3000},.5);auto s=spectrum(tone.samples,48000,{3000,10000});CHECK(s[0].magnitude>.49&&s[0].magnitude<.51);CHECK(s[1].magnitude<1e-4);PolyphaseKernel down({},Rate{48000,16000});CHECK(down.response(.45)<.01);CHECK(down.response(.02)>.95);}

void test_errors(){bool threw=false;try{Resampler r(2,{48000,44100});r.push(AudioBlock::interleaved(1,{0}));}catch(const Error&){threw=true;}CHECK(threw);threw=false;try{quantize_pcm16(NAN);}catch(const Error&){threw=true;}CHECK(threw);}
}

int main(){
  std::vector<std::pair<std::string,std::function<void()>>> tests={{"chunk_reference",test_chunk_reference},{"layout_equivalence",test_layout_equivalence},{"snapshot_resume",test_snapshot_resume},{"flush_idempotent",test_flush_idempotent},{"rate_switch_continuity",test_rate_switch_continuity},{"v1_migration",test_v1_migration},{"wav_roundtrip",test_wav_roundtrip},{"wav_ext_multichannel",test_wav_extensible_multichannel},{"wav_ext_roundtrip",test_wav_extensible_roundtrip},{"wav_channel_order",test_wav_channel_order_preserved},{"wav_multi_data",test_wav_multiple_data_chunks},{"wav_data_split",test_wav_data_split_midframe},{"wav_unknown_chunk",test_wav_unknown_chunk_before_data},{"wav_truncated",test_wav_truncated_fails_cleanly},{"wav_non_pcm",test_wav_non_pcm_subformat_rejected},{"wav_valid_bits",test_wav_valid_container_mismatch_rejected},{"wav_mask_mismatch",test_wav_channel_mask_mismatch_rejected},{"wav_writer_mask",test_wav_writer_rejects_mask_mismatch},{"spectrum_alias",test_spectrum_and_alias},{"errors",test_errors}};
  for(auto& t:tests){try{t.second();std::cout<<"ok "<<t.first<<"\n";}catch(const std::exception&e){std::cerr<<"EXCEPTION "<<t.first<<": "<<e.what()<<"\n";++failures;}}
  if(failures){std::cerr<<failures<<" checks failed\n";return 1;}std::cout<<tests.size()<<" tests passed\n";return 0;
}

