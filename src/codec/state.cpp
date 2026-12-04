#include "rationalclock/state_codec.hpp"
#include "rationalclock/output_ledger.hpp"
#include <fstream>
#include <iomanip>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace rationalclock {
namespace {
std::string phase_name(StreamPhase p) {
  if (p == StreamPhase::Accepting) return "accepting";
  if (p == StreamPhase::Flushing) return "flushing";
  return "finished";
}
StreamPhase parse_phase(const std::string& s) {
  if (s == "accepting") return StreamPhase::Accepting;
  if (s == "flushing") return StreamPhase::Flushing;
  if (s == "finished") return StreamPhase::Finished;
  throw Error("unknown stream phase: " + s);
}
std::map<std::string, std::string> parse_lines(const std::string& text) {
  std::map<std::string, std::string> values; std::istringstream in(text); std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    const auto split = line.find('=');
    if (split == std::string::npos) throw Error("state line lacks '=': " + line);
    if (!values.emplace(line.substr(0, split), line.substr(split + 1)).second)
      throw Error("duplicate state key: " + line.substr(0, split));
  }
  return values;
}
template<class T> T number(const std::map<std::string,std::string>& v, const std::string& key) {
  auto it = v.find(key); if (it == v.end()) throw Error("state missing key: " + key);
  std::istringstream in(it->second); T out{}; in >> out;
  if (!in || in.peek() != EOF) throw Error("invalid state number: " + key);
  return out;
}
std::vector<float> floats(const std::string& text) {
  std::vector<float> out; std::istringstream in(text); std::string part;
  while (std::getline(in, part, ',')) { if (part.empty()) continue; std::istringstream p(part); float v; p >> v; if (!p || p.peek()!=EOF) throw Error("invalid state sample"); out.push_back(v); }
  return out;
}
std::string join(const std::vector<float>& values) {
  std::ostringstream out; out << std::setprecision(9);
  for (std::size_t i=0;i<values.size();++i) { if(i) out << ','; out << values[i]; }
  return out.str();
}
// Reconstructs the span of already-published frames for snapshots written
// before the ledger existed.  The current position is the exact rational input
// coordinate of the next output frame, so walking it back by output_count at
// the snapshot's rate pair yields the coordinate of output frame zero.
OutputLedger legacy_ledger(const TimelineState& timeline, const KernelSpec& kernel,
                           std::uint64_t rate_generation,
                           std::uint64_t emitted_frames) {
  OutputLedger ledger;
  if (emitted_frames == 0) return ledger;
  using Wide = __int128;
  Wide start_num = static_cast<Wide>(timeline.position_num) * timeline.rate.output_hz -
                   static_cast<Wide>(emitted_frames) * timeline.rate.input_hz *
                       timeline.position_den;
  Wide start_den = static_cast<Wide>(timeline.position_den) * timeline.rate.output_hz;
  if (start_num < 0 || start_den <= 0) throw Error("legacy state position precedes zero");
  std::uint64_t num = static_cast<std::uint64_t>(start_num);
  std::uint64_t den = static_cast<std::uint64_t>(start_den);
  const auto g = std::gcd(num, den);
  if (g > 1) { num /= g; den /= g; }
  OutputSegment segment;
  segment.output_begin = 0;
  segment.output_end = emitted_frames;
  segment.input_frame = static_cast<std::int64_t>(num / den);
  segment.input_fraction_num = num % den;
  segment.input_fraction_den = den;
  segment.rate_generation = rate_generation;
  segment.kernel_identity = kernel.identity() + "@" + timeline.rate.text();
  segment.real_input = true;
  ledger.book(segment);
  return ledger;
}
}

std::string encode_state_v2(const StreamState& s) {
  if (s.version != 2) throw Error("only v2 state can be encoded");
  s.timeline.rate.validate(); s.kernel.validate();
  if (s.buffer.channels == 0 || s.buffer.planes.size() != s.buffer.channels) throw Error("invalid state buffer");
  s.ledger.validate();
  if (s.ledger.total_frames() != s.emitted_frames) throw Error("state ledger disagrees with emitted frames");
  if (s.emitted_frames != s.timeline.output_count) throw Error("state output counters disagree");
  std::ostringstream out;
  out << "RATIONALCLOCK_STATE\nversion=2\n";
  out << "input_hz=" << s.timeline.rate.input_hz << "\noutput_hz=" << s.timeline.rate.output_hz << '\n';
  out << "position_num=" << s.timeline.position_num << "\nposition_den=" << s.timeline.position_den << '\n';
  out << "output_count=" << s.timeline.output_count << "\nchannels=" << s.buffer.channels << '\n';
  out << "base_frame=" << s.buffer.base_frame << "\ncommitted_frames=" << s.buffer.committed_frames << '\n';
  out << "taps=" << s.kernel.taps << "\nphases=" << s.kernel.phases << '\n';
  out << std::setprecision(17) << "cutoff=" << s.kernel.cutoff << '\n';
  out << "window=" << (s.kernel.window == WindowKind::Hann ? "hann" : "blackman") << '\n';
  out << "phase=" << phase_name(s.phase) << "\nemitted_frames=" << s.emitted_frames << '\n';
  out << "rate_generation=" << s.rate_generation << '\n';
  out << "ledger_segments=" << s.ledger.size() << '\n';
  for (std::size_t i = 0; i < s.ledger.size(); ++i) {
    const auto& seg = s.ledger.segments()[i];
    const auto prefix = "ledger" + std::to_string(i) + "_";
    out << prefix << "begin=" << seg.output_begin << '\n';
    out << prefix << "end=" << seg.output_end << '\n';
    out << prefix << "input_frame=" << seg.input_frame << '\n';
    out << prefix << "input_num=" << seg.input_fraction_num << '\n';
    out << prefix << "input_den=" << seg.input_fraction_den << '\n';
    out << prefix << "rate_generation=" << seg.rate_generation << '\n';
    out << prefix << "real=" << (seg.real_input ? 1 : 0) << '\n';
    out << prefix << "kernel=" << seg.kernel_identity << '\n';
  }
  for (std::uint32_t c=0;c<s.buffer.channels;++c) out << "plane" << c << '=' << join(s.buffer.planes[c]) << '\n';
  return out.str();
}

StreamState decode_state(const std::string& text, const KernelSpec& v1_kernel) {
  std::istringstream first(text); std::string magic; std::getline(first, magic);
  if (magic != "RATIONALCLOCK_STATE") throw Error("state magic mismatch");
  const auto v = parse_lines(text.substr(magic.size()+1));
  const auto version = number<std::uint32_t>(v, "version");
  StreamState s; s.version=2;
  s.timeline.rate={number<std::uint32_t>(v,"input_hz"),number<std::uint32_t>(v,"output_hz")};
  s.timeline.position_num=number<std::uint64_t>(v,"position_num"); s.timeline.position_den=number<std::uint64_t>(v,"position_den");
  s.timeline.output_count=number<std::uint64_t>(v,"output_count");
  s.buffer.channels=number<std::uint32_t>(v,"channels"); s.buffer.base_frame=number<std::int64_t>(v,"base_frame");
  s.buffer.committed_frames=number<std::uint64_t>(v,"committed_frames"); s.buffer.planes.resize(s.buffer.channels);
  if (version == 2) {
    s.kernel.taps=number<std::uint32_t>(v,"taps"); s.kernel.phases=number<std::uint32_t>(v,"phases");
    s.kernel.cutoff=number<double>(v,"cutoff");
    auto w=v.find("window"); if(w==v.end()) throw Error("state missing window");
    s.kernel.window=w->second=="hann"?WindowKind::Hann:WindowKind::Blackman;
    auto p=v.find("phase"); if(p==v.end()) throw Error("state missing phase"); s.phase=parse_phase(p->second);
    s.emitted_frames=number<std::uint64_t>(v,"emitted_frames"); s.rate_generation=number<std::uint64_t>(v,"rate_generation");
    for(std::uint32_t c=0;c<s.buffer.channels;++c){auto it=v.find("plane"+std::to_string(c));if(it==v.end())throw Error("state missing channel plane");s.buffer.planes[c]=floats(it->second);}
    auto segments=v.find("ledger_segments");
    if(segments==v.end()){
      s.ledger=legacy_ledger(s.timeline,s.kernel,s.rate_generation,s.emitted_frames);
    }else{
      const auto count=number<std::uint64_t>(v,"ledger_segments");
      for(std::uint64_t i=0;i<count;++i){
        const auto prefix="ledger"+std::to_string(i)+"_";
        OutputSegment seg;
        seg.output_begin=number<std::uint64_t>(v,prefix+"begin");
        seg.output_end=number<std::uint64_t>(v,prefix+"end");
        seg.input_frame=number<std::int64_t>(v,prefix+"input_frame");
        seg.input_fraction_num=number<std::uint64_t>(v,prefix+"input_num");
        seg.input_fraction_den=number<std::uint64_t>(v,prefix+"input_den");
        seg.rate_generation=number<std::uint64_t>(v,prefix+"rate_generation");
        seg.real_input=number<std::uint32_t>(v,prefix+"real")!=0;
        auto k=v.find(prefix+"kernel"); if(k==v.end()) throw Error("state ledger segment missing kernel identity");
        seg.kernel_identity=k->second;
        s.ledger.book(seg);
      }
    }
  } else if (version == 1) {
    v1_kernel.validate(); s.kernel=v1_kernel; s.phase=StreamPhase::Accepting;
    s.emitted_frames=s.timeline.output_count; s.rate_generation=0;
    auto it=v.find("interleaved"); if(it==v.end()) throw Error("v1 state missing interleaved history");
    auto data=floats(it->second); if(data.size()%s.buffer.channels) throw Error("v1 history has partial frame");
    const auto frames=data.size()/s.buffer.channels;
    for(std::size_t f=0;f<frames;++f)for(std::uint32_t c=0;c<s.buffer.channels;++c)s.buffer.planes[c].push_back(data[f*s.buffer.channels+c]);
    s.ledger=legacy_ledger(s.timeline,s.kernel,s.rate_generation,s.emitted_frames);
  } else throw Error("unsupported state version");
  const auto resident=s.buffer.planes.empty()?0:s.buffer.planes[0].size();
  for(const auto& p:s.buffer.planes) if(p.size()!=resident) throw Error("state planes differ in size");
  if(s.buffer.base_frame<0 || static_cast<std::uint64_t>(s.buffer.base_frame)+resident!=s.buffer.committed_frames) throw Error("state buffer range mismatch");
  if(s.emitted_frames!=s.timeline.output_count) throw Error("state emitted count mismatch");
  s.ledger.validate();
  if(s.ledger.total_frames()!=s.emitted_frames) throw Error("state ledger disagrees with emitted frames");
  return s;
}

void save_state(const std::string& path, const StreamState& state) {
  std::ofstream out(path, std::ios::binary|std::ios::trunc); if(!out) throw Error("cannot create state file");
  out << encode_state_v2(state); if(!out) throw Error("state write failed");
}
StreamState load_state(const std::string& path, const KernelSpec& v1_kernel) {
  std::ifstream in(path, std::ios::binary); if(!in) throw Error("cannot open state file");
  std::ostringstream text; text << in.rdbuf(); return decode_state(text.str(), v1_kernel);
}

} // namespace rationalclock

