#include "rationalclock/reference.hpp"
#include "rationalclock/resampler.hpp"
#include "rationalclock/state_codec.hpp"
#include "rationalclock/wav.hpp"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>

using namespace rationalclock;

namespace {
AudioBlock drain(Resampler& r, std::size_t pull_size) {
  std::vector<float> samples; std::uint32_t channels=0;
  while(!r.finished()){auto b=r.pull(pull_size);channels=b.channels;samples.insert(samples.end(),b.samples.begin(),b.samples.end());if(b.frames==0&&!r.finished())throw Error("resampler made no progress");}
  return AudioBlock::interleaved(channels,std::move(samples));
}
}

int main(int argc,char** argv){
  try{
    std::string out=argc>1?argv[1]:"rationalclock-demo.wav";
    auto input=make_sine(2,4800,48000.0,{997.0,3103.0},0.7);
    Resampler r(2,{48000,44100});
    std::vector<float> converted;
    for(std::uint64_t at=0;at<input.frames;){auto n=std::min<std::uint64_t>(137,input.frames-at);std::vector<float> chunk;for(std::uint64_t f=0;f<n;++f)for(std::uint32_t c=0;c<2;++c)chunk.push_back(input.at(at+f,c));r.push(AudioBlock::interleaved(2,std::move(chunk)));auto block=r.pull(97);converted.insert(converted.end(),block.samples.begin(),block.samples.end());at+=n;}
    r.begin_flush(); auto tail=drain(r,113); converted.insert(converted.end(),tail.samples.begin(),tail.samples.end()); auto output=AudioBlock::interleaved(2,std::move(converted)); write_wav_pcm16(out,44100,output);
    auto reference=slow_reference(input,{48000,44100},{},true);
    std::cout<<"input_frames="<<input.frames<<" output_frames="<<output.frames
             <<" max_reference_error="<<max_abs_error(output,reference)
             <<" kernel="<<r.kernel().identity()<<" wav="<<out<<"\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"rationalclock: "<<e.what()<<"\n";return 1;}
}

