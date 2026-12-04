#include "rationalclock/state_codec.hpp"
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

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
template<class T> T optional_number(const std::map<std::string,std::string>& v,
                                    const std::string& key, T fallback) {
  auto it = v.find(key);
  if (it == v.end()) return fallback;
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
}

std::string encode_state_v2(const StreamState& s) {
  if (s.version != 2) throw Error("only v2 state can be encoded");
  s.timeline.rate.validate(); s.kernel.validate();
  if (s.buffer.channels == 0 || s.buffer.planes.size() != s.buffer.channels) throw Error("invalid state buffer");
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
  out << "release_watermark=" << s.release_watermark << '\n';
  out << "pending_rates=" << s.pending_rates.size() << '\n';
  for (std::size_t i = 0; i < s.pending_rates.size(); ++i)
    out << "pending" << i << '=' << s.pending_rates[i].target_emitted << ','
        << s.pending_rates[i].output_hz << ','
        << s.pending_rates[i].support_half << '\n';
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
    // Older v2 snapshots predate the release watermark: recover conservatively.
    s.release_watermark=optional_number<std::int64_t>(v,"release_watermark",s.buffer.base_frame);
    const auto pending_count=optional_number<std::uint64_t>(v,"pending_rates",0);
    for(std::uint64_t i=0;i<pending_count;++i){
      auto it=v.find("pending"+std::to_string(i));
      if(it==v.end()) throw Error("state missing queued rate entry");
      auto parts=floats(it->second);
      if(parts.size()==2){
        // Pre-boundary snapshots stored only output_hz and support_half; place
        // the legacy entries on consecutive upcoming output boundaries.
        s.pending_rates.push_back(PendingRate{s.emitted_frames+i+1,
                                              static_cast<std::uint32_t>(parts[0]),
                                              static_cast<std::uint32_t>(parts[1])});
      } else if(parts.size()==3){
        s.pending_rates.push_back(PendingRate{static_cast<std::uint64_t>(parts[0]),
                                              static_cast<std::uint32_t>(parts[1]),
                                              static_cast<std::uint32_t>(parts[2])});
      } else throw Error("queued rate entry must hold target, output_hz and support_half");
    }
    for(std::uint32_t c=0;c<s.buffer.channels;++c){auto it=v.find("plane"+std::to_string(c));if(it==v.end())throw Error("state missing channel plane");s.buffer.planes[c]=floats(it->second);}
  } else if (version == 1) {
    v1_kernel.validate(); s.kernel=v1_kernel; s.phase=StreamPhase::Accepting;
    s.emitted_frames=s.timeline.output_count; s.rate_generation=0;
    // No queued switches and no watermark existed in v1: nothing is reclaimable
    // beyond what the resident history already dropped.
    s.release_watermark=s.buffer.base_frame; s.pending_rates.clear();
    auto it=v.find("interleaved"); if(it==v.end()) throw Error("v1 state missing interleaved history");
    auto data=floats(it->second); if(data.size()%s.buffer.channels) throw Error("v1 history has partial frame");
    const auto frames=data.size()/s.buffer.channels;
    for(std::size_t f=0;f<frames;++f)for(std::uint32_t c=0;c<s.buffer.channels;++c)s.buffer.planes[c].push_back(data[f*s.buffer.channels+c]);
  } else throw Error("unsupported state version");
  const auto resident=s.buffer.planes.empty()?0:s.buffer.planes[0].size();
  for(const auto& p:s.buffer.planes) if(p.size()!=resident) throw Error("state planes differ in size");
  if(s.buffer.base_frame<0 || static_cast<std::uint64_t>(s.buffer.base_frame)+resident!=s.buffer.committed_frames) throw Error("state buffer range mismatch");
  if(s.emitted_frames!=s.timeline.output_count) throw Error("state emitted count mismatch");
  if(s.release_watermark<s.buffer.base_frame ||
     static_cast<std::uint64_t>(s.release_watermark)>s.buffer.committed_frames)
    throw Error("state release watermark outside committed range");
  for(const auto& pending:s.pending_rates){
    if(pending.output_hz==0 || pending.support_half==0 || pending.target_emitted==0)
      throw Error("invalid queued rate entry");
  }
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

