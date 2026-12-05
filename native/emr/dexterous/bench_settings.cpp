#include "bench_options.hpp"
#include "bench_source_fingerprint.hpp"
#include <openssl/evp.h>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace htmr::emr::dexterous {
namespace fs=std::filesystem;
using V=umr::Value;
namespace {
#include "bench_defaults.inc"
V& required(V& v,const std::string& k){auto* x=v.find(k);if(!x)throw std::invalid_argument("missing task field "+k);return *x;}
const V& required(const V& v,const std::string& k){auto* x=v.find(k);if(!x)throw std::invalid_argument("missing task field "+k);return *x;}
void overlay(V& dst,const V& src){for(const auto& [k,v]:src.entries){if(!dst.find(k))throw std::invalid_argument("unknown task setting: "+k);dst.set(k,v);}}
std::string path_digest(const fs::path& p){return bench_sha1(fs::weakly_canonical(p).string()).substr(0,12);}
fs::path mano_file(const fs::path& p){
  if(fs::is_regular_file(p))return p;
  for(auto sub:{"","mano","models/mano"})for(auto ext:{".pkl",".npz"}){auto f=p/sub/(std::string("MANO_RIGHT")+ext);if(fs::exists(f))return f;}
  if(fs::is_directory(p))for(const auto& f:fs::recursive_directory_iterator(p))if(f.is_regular_file()&&(f.path().filename()=="MANO_RIGHT.pkl"||f.path().filename()=="MANO_RIGHT.npz"))return f.path();
  throw std::invalid_argument("MANO_RIGHT model not found");
}
std::string ascii_json(const std::string& s){
  std::string out;
  auto hex=[&](unsigned u){const char* h="0123456789abcdef";out+="\\u";for(int j=12;j>=0;j-=4)out+=h[(u>>j)&15];};
  for(size_t i=0;i<s.size();){unsigned c=static_cast<unsigned char>(s[i++]);if(c<128){out+=char(c);continue;}
    int n=c<224?1:c<240?2:3;unsigned cp=c&((1u<<(6-n))-1);while(n--&&i<s.size())cp=(cp<<6)|(static_cast<unsigned char>(s[i++])&63);
    if(cp<=0xffff)hex(cp);else{cp-=0x10000;hex(0xd800+(cp>>10));hex(0xdc00+(cp&1023));}}
  return out;
}
std::string python_float(double x){
  if(!std::isfinite(x))return V::floating(x).json();
  char b[128];auto r=std::to_chars(b,b+128,x,std::chars_format::general);std::string s(b,r.ptr);
  // Python uses fixed notation for exponents in [-4,16).
  const double a=std::abs(x);bool fixed=a==0||(a>=1e-4&&a<1e16);
  auto ep=s.find('e');
  if(fixed&&ep!=std::string::npos){int exp=std::stoi(s.substr(ep+1));std::string m=s.substr(0,ep);bool neg=m.front()=='-';if(neg)m.erase(0,1);auto dot=m.find('.');int pos=dot==std::string::npos?int(m.size()):int(dot);if(dot!=std::string::npos)m.erase(dot,1);pos+=exp;
    if(pos<=0)m="0."+std::string(-pos,'0')+m;else if(pos>=int(m.size()))m+=std::string(pos-m.size(),'0')+".0";else m.insert(pos,".");s=(neg?"-":"")+m;
  }else if(!fixed&&ep==std::string::npos&&a>0){auto rr=std::to_chars(b,b+128,x,std::chars_format::scientific);s.assign(b,rr.ptr);}
  if(s.find_first_of(".e")==std::string::npos)s+=".0";return s;
}
}
std::string bench_sha1(const std::string& s){
  unsigned char hash[EVP_MAX_MD_SIZE];unsigned len=0;
  if(EVP_Digest(s.data(),s.size(),hash,&len,EVP_sha1(),nullptr)!=1)throw std::runtime_error("SHA-1 failed");
  std::ostringstream out;for(unsigned i=0;i<len;++i)out<<std::hex<<std::setfill('0')<<std::setw(2)<<unsigned(hash[i]);return out.str();
}
std::string bench_json(const V& v,bool sort){
  if(v.kind==V::Kind::Float)return python_float(v.real);
  if(v.kind==V::Kind::Array){std::string s="[";for(size_t i=0;i<v.items.size();++i){if(i)s+=", ";s+=bench_json(v.items[i],sort);}return s+"]";}
  if(v.kind==V::Kind::Object){auto entries=v.entries;if(sort)std::sort(entries.begin(),entries.end(),[](auto& a,auto& b){return a.first<b.first;});
    std::string s="{";for(size_t i=0;i<entries.size();++i){if(i)s+=", ";s+=ascii_json(V::string(entries[i].first).json())+": "+bench_json(entries[i].second,sort);}return s+"}";}
  return ascii_json(v.json());
}
V load_bench_task(const BenchOptions& a,const BenchPaths& p){
  auto task=read_bench_json(p.task);auto objective=umr::parse_json(objective_defaults);
  if(auto* v=task.find("objective"))overlay(objective,*v);
  fs::path thumb;
  if(auto* v=task.find("initializer"))if(auto* t=v->find("thumb_map"))if(t->kind!=V::Kind::Null)thumb=p.roots.config/t->text;
  if(a.has("--thumb-map"))thumb=a.get("--thumb-map")=="synthetic"?fs::path{}:p.resolve(a.get("--thumb-map"));
  objective.set("init_thumb_map",thumb.empty()?V{}:V::string(p.show(thumb)));
  task.set("objective",objective);
  auto& fx=required(task,"frax");auto& variants=required(fx,"variants");
  for(auto& [name,st]:variants.entries){auto defaults=umr::parse_json(frax_defaults);overlay(defaults,st);st=std::move(defaults);
    for(const auto& pair:a.frax_set){auto eq=pair.find('=');if(eq==std::string::npos)throw std::invalid_argument("--frax-set needs KEY=VALUE");
      auto k=pair.substr(0,eq),s=pair.substr(eq+1);auto* cur=st.find(k);if(!cur)throw std::invalid_argument("unknown FraxSettings field: "+k);
      V value;
      if(cur->kind==V::Kind::String)value=V::string(s);
      else if(cur->kind==V::Kind::Bool){std::transform(s.begin(),s.end(),s.begin(),[](unsigned char c){return std::tolower(c);});value=V::logical(s=="1"||s=="true"||s=="yes");}
      else{size_t n=0;if(cur->kind==V::Kind::Integer){long long i=std::stoll(s,&n);value=V::integer(std::to_string(i));}else value=V::floating(std::stod(s,&n));if(n!=s.size())throw std::invalid_argument("invalid FraxSettings value for "+k);}
      st.set(k,value);
    }
  }
  // The runtime path stays separate from the relative serialized objective.
  task.set("_thumb_path",V::string(thumb.empty()?"synthetic":thumb.string()));
  return task;
}
V bench_settings(const BenchOptions& a,const BenchPaths& p,const V& task){
  V s=V::object();auto integer=[&](const char* k,int n){s.set(k,V::integer(std::to_string(n)));};
  integer("version",3);s.set("fps",V::floating(a.number("--fps",30)));s.set("crop",V::string(a.get("--crop")));
  s.set("contact_pad_s",V::floating(a.number("--contact-pad-s",.5)));s.set("max_frames",a.has("--max-frames")?V::integer(a.get("--max-frames")):V{});
  s.set("hand_template",V::string(a.get("--hand-template")));s.set("proximity_threshold",V::floating(a.number("--proximity-threshold",.0045)));
  s.set("onset_sync_mode",V::string(a.get("--onset-sync-mode")));s.set("pen_fill",V::string(a.get("--pen-fill")));
  s.set("task_config",V::string(p.show(p.task)));s.set("solver_config",required(task,"objective"));V frax=V::object();bool prior=false;
  auto& variants=required(required(task,"frax"),"variants");
  for(const auto& m:a.methods)if(m!="interaction_mesh"){auto variant=m=="contact_frax"?"fast":m=="contact_surface"?"surface":"surface_strict";auto st=required(variants,variant);frax.set(m,st);prior|=required(st,"init_source").text=="keypoints";}
  s.set("frax",frax);integer("grab_cache_version",1);integer("cavity_fill_version",1);
  s.set("code",V::string(HTMR_DEXTEROUS_CODE_FINGERPRINT));s.set(a.get("--dataset")+"_root",V::string(path_digest(p.root)));
  s.set("mano_model",V::string(path_digest(mano_file(p.mano))));
  if(a.get("--robot")!="sharpa_wave")s.set("robot",V::string(a.get("--robot")));
  if(a.get("--dataset")!="grab")s.set("dataset",V::string(a.get("--dataset")));
  if(a.get("--anchor-source")!="mesh")s.set("anchor_source",V::string(a.get("--anchor-source")));
  if(a.has("--fix-penetration")){
    // Defaults of human.penetration_fix.PenetrationFixSettings.
    s.set("penetration_fix",umr::parse_json(R"({"tolerance_m":0.001,"keep_m":0.002,"w_pen":10.0,"w_keep":0.3,"w_rot":100.0,"w_transl":0.01,"w_smooth":10.0,"iters":300,"lr":0.01,"grid_m":0.002,"grid_margin_m":0.03,"surface_samples":400000})"));
  }
  if(a.sides!=std::vector<std::string>{"right"}){s.set("sides",bench_strings(a.sides));s.set("contact_hands",std::set<std::string>(a.sides.begin(),a.sides.end()).size()>1?V::string("both"):V{});}
  if(a.integer("--pair-rounds",0)>0){integer("pair_rounds",a.integer("--pair-rounds",0));s.set("pair_margin_mm",V::floating(a.number("--pair-margin-mm",2)));s.set("pair_weight",V::floating(a.number("--pair-weight",100)));
    s.set("pair_window",V::logical(true));integer("pair_window_pad",2);s.set("pair_window_slack_mm",V::floating(1));s.set("pair_window_tol",umr::parse_json("[0.0001, 0.001, 0.01]"));integer("pair_window_tail",32);integer("pair_window_blend",8);s.set("pair_shared_program",V::logical(true));}
  if(!p.parts.empty()){s.set("object_parts",V::string(p.show(p.parts)));integer("object_max_planes",a.integer("--object-max-planes",32));}
  if(prior&&p.parts.empty())throw std::invalid_argument("init_source 'keypoints' needs --object-parts");
  if(prior||std::find(a.methods.begin(),a.methods.end(),"interaction_mesh")!=a.methods.end())s.set("interaction_mesh",umr::parse_json(interaction_defaults));
  return s;
}
} // namespace htmr::emr::dexterous
