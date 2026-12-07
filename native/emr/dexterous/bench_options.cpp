#include "bench_options.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "emr/human/numeric.hpp"
#include "umr/pickle.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iostream>
#include <regex>
#include <tuple>
#include <fcntl.h>
#include <unistd.h>

namespace htmr::emr::dexterous {
namespace fs=std::filesystem;
using V=umr::Value;
std::string BenchOptions::get(const std::string& k,const std::string& fallback) const {
  auto it=values.find(k);return it==values.end()?fallback:it->second;
}
bool BenchOptions::has(const std::string& k) const {return values.contains(k)||flags.contains(k);}
int BenchOptions::integer(const std::string& k,int fallback) const {
  if(!has(k))return fallback;
  const auto& s=values.at(k);int n=0;auto r=std::from_chars(s.data(),s.data()+s.size(),n);
  if(r.ec!=std::errc{}||r.ptr!=s.data()+s.size())throw std::invalid_argument("invalid integer for "+k);
  return n;
}
double BenchOptions::number(const std::string& k,double fallback) const {
  if(!has(k))return fallback;
  size_t n=0;const auto& s=values.at(k);double v=std::stod(s,&n);
  if(n!=s.size()||!std::isfinite(v))throw std::invalid_argument("invalid number for "+k);
  return v;
}
BenchOptions parse_bench_options(int argc,char** argv) {
  BenchOptions out;std::vector<std::string> words;
  for(int i=1;i<argc;++i){std::string s=argv[i];auto p=s.find('=');
    if(s.starts_with("--")&&p!=std::string::npos){words.push_back(s.substr(0,p));words.push_back(s.substr(p+1));}
    else words.push_back(s);
  }
  const std::set<std::string> singles{"--dataset","--robot","--grab-root","--arctic-root","--oakink2-root","--mano-dir",
    "--manifest","--num-clips","--min-contact-s","--fps","--crop","--contact-pad-s","--max-frames","--hand-template",
    "--task-config","--thumb-map","--proximity-threshold","--onset-sync-mode","--pen-fill","--threads","--out-dir",
    "--tag","--object-parts","--object-max-planes","--anchor-source","--pair-rounds","--pair-margin-mm","--pair-weight","--queue","--order"};
  const std::set<std::string> flags{"--rebuild-manifest","--no-anchor-cache","--fix-penetration","--no-resume","--no-score","--fast-prep"};
  for(size_t i=0;i<words.size();++i){auto key=words[i];
    if(key=="--help"||key=="-h"){out.help=true;return out;}
    if(flags.contains(key)){out.flags.insert(key);continue;}
    std::vector<std::string>* list=nullptr;
    if(key=="--clips")list=&out.clips;else if(key=="--methods")list=&out.methods;
    else if(key=="--sides")list=&out.sides;else if(key=="--subjects")list=&out.subjects;else if(key=="--frax-set")list=&out.frax_set;
    if(list){list->clear();while(i+1<words.size()&&!words[i+1].starts_with("--"))list->push_back(words[++i]);
      if(list->empty())throw std::invalid_argument(key+" requires one or more values");continue;}
    if(!singles.contains(key))throw std::invalid_argument("unknown option: "+key);
    if(i+1==words.size()||words[i+1].starts_with("--"))throw std::invalid_argument("missing value for "+key);
    out.values[key]=words[++i];
  }
  auto choice=[&](const char* key,const char* def,std::initializer_list<const char*> choices){
    auto value=out.get(key,def);if(std::none_of(choices.begin(),choices.end(),[&](auto x){return value==x;}))
      throw std::invalid_argument("invalid "+std::string(key)+": "+value);
    out.values[key]=value;
  };
  choice("--dataset","grab",{"grab","arctic","oakink2"});choice("--robot","sharpa_wave",{"sharpa_wave","unitree_dex5"});
  choice("--crop","contact",{"contact","none"});choice("--hand-template","auto",{"auto","subject","mean"});
  choice("--pen-fill","cavity",{"cavity","none"});choice("--anchor-source","mesh",{"mesh","keypoints"});
  choice("--onset-sync-mode","last",{"first","last"});choice("--order","manifest",{"manifest","object"});
  if(out.methods.empty())out.methods={out.has("--object-parts")?"contact_surface":"contact_frax"};
  std::set<std::string> seen;std::vector<std::string> unique;
  for(const auto& m:out.methods){if(m!="contact_frax"&&m!="contact_surface"&&m!="contact_surface_strict"&&m!="interaction_mesh")
      throw std::invalid_argument("invalid method: "+m);if(seen.insert(m).second)unique.push_back(m);}
  out.methods=unique;
  if(seen.contains("interaction_mesh")&&!out.has("--object-parts"))throw std::invalid_argument("--methods interaction_mesh needs --object-parts");
  if(out.sides.empty())out.sides=out.get("--dataset")=="oakink2"?std::vector<std::string>{"right","left"}:std::vector<std::string>{"right"};
  for(const auto& s:out.sides)if(s!="right"&&s!="left")throw std::invalid_argument("--sides expects right or left");
  if(out.get("--dataset")!="grab"&&(out.has("--rebuild-manifest")||out.has("--fix-penetration")||out.get("--anchor-source")!="mesh"))
    throw std::invalid_argument("this dataset does not support --rebuild-manifest, --fix-penetration or keypoint anchors");
  const bool both=std::set<std::string>(out.sides.begin(),out.sides.end()).size()>1;
  int rounds=out.integer("--pair-rounds",both&&seen.contains("contact_surface")&&!out.has("--fix-penetration")&&out.get("--anchor-source")=="mesh"?2:0);
  if(rounds<0)throw std::invalid_argument("--pair-rounds must be nonnegative");
  out.values["--pair-rounds"]=std::to_string(rounds);
  if(rounds&&(out.has("--fix-penetration")||out.get("--anchor-source")!="mesh"))throw std::invalid_argument("--pair-rounds does not support penetration fix or keypoint anchors");
  if(out.has("--max-frames")&&out.integer("--max-frames",0)<=0)throw std::invalid_argument("--max-frames must be positive");
  for(const auto& [k,d]:std::vector<std::pair<std::string,int>>{{"--num-clips",100},{"--threads",1},{"--object-max-planes",32}})out.integer(k,d);
  for(const auto& [k,d]:std::vector<std::pair<std::string,double>>{{"--fps",30},{"--min-contact-s",1},{"--contact-pad-s",.5},{"--proximity-threshold",.0045},{"--pair-margin-mm",2},{"--pair-weight",100}})
    if(out.number(k,d)<0||(k=="--fps"&&out.number(k,d)==0))throw std::invalid_argument("invalid "+k);
  return out;
}
fs::path BenchPaths::resolve(const fs::path& p) const {return p.is_absolute()?p:repository/p;}
std::string BenchPaths::show(const fs::path& p) const {
  // Installed native configs retain the original logical package provenance.
  // Explicit external config roots still follow show_path's basename rule.
  if(roots.config.lexically_normal()==(repository/"configs/emr").lexically_normal()){
    auto config_rel=fs::absolute(p).lexically_normal().lexically_relative(fs::absolute(roots.config).lexically_normal());
    if(!config_rel.empty()&&*config_rel.begin()!="..")return (fs::path("extreme_motion_retargeting/configs")/config_rel).generic_string();
  }
  auto r=fs::absolute(p).lexically_normal().lexically_relative(fs::absolute(repository).lexically_normal());
  if(!r.empty()&&*r.begin()!="..")return r.generic_string();
  r=fs::weakly_canonical(p).lexically_relative(fs::weakly_canonical(repository));
  return !r.empty()&&*r.begin()!=".."?r.generic_string():p.filename().string();
}
BenchPaths::BenchPaths(const BenchOptions& a) {
  executable=fs::canonical("/proc/self/exe");
  repository=environment_root("HTMR_EMR_ROOT",cli_repository_root(executable,HTMR_EMR_SOURCE_ROOT),fs::current_path());roots=emr_roots(repository);
  auto dataset=a.get("--dataset");auto env="EMR_"+(dataset=="grab"?std::string("GRAB"):dataset=="arctic"?"ARCTIC":"OAKINK2")+"_DIR";
  root=a.has("--"+dataset+"-root")?resolve(a.get("--"+dataset+"-root")):environment_root(env.c_str(),roots.data/"raw_datasets/dexterous"/dataset,repository);
  mano=a.has("--mano-dir")?resolve(a.get("--mano-dir")):environment_root("EMR_MANO_DIR",roots.data/"body_models",repository);
  task=a.has("--task-config")?resolve(a.get("--task-config")):roots.config/"dexterous"/("mano_to_"+a.get("--robot")+".json");
  manifest=a.has("--manifest")?resolve(a.get("--manifest")):roots.config/"datasets"/(dataset=="grab"?"grab_manifest.json":dataset=="arctic"?"arctic_s01_use.json":"oakink2_sub48.json");
  out=a.has("--out-dir")?resolve(a.get("--out-dir")):roots.outputs/"grab_to_robot_hand";
  run=out/(dataset+"_runs"+a.get("--tag")+(a.has("--no-score")?"_timing":""));
  if(a.has("--object-parts"))parts=resolve(a.get("--object-parts"));
  if(a.has("--queue"))queue=resolve(a.get("--queue"));
}
V read_bench_json(const fs::path& p) {
  std::ifstream f(p);if(!f)throw std::invalid_argument("cannot read "+p.filename().string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
}
void write_bench_json(const fs::path& p,const V& v) {
  if(!p.parent_path().empty())fs::create_directories(p.parent_path());
  std::ofstream f(p);f<<v.json()<<'\n';if(!f)throw std::runtime_error("cannot write "+p.filename().string());
}
V bench_strings(const std::vector<std::string>& words){auto v=V::array();for(auto& w:words)v.items.push_back(V::string(w));return v;}
std::string bench_label(std::string s){if(s.ends_with(".npz"))s.resize(s.size()-4);std::replace(s.begin(),s.end(),'/','_');return s;}
bool claim_bench_clip(const fs::path& p,const std::string& label) {
  auto name=p/(label+".claim");int fd=::open(name.c_str(),O_CREAT|O_EXCL|O_WRONLY,0666);
  if(fd<0){if(errno==EEXIST)return false;throw std::runtime_error("cannot claim "+label);}
  auto pid=std::to_string(getpid());auto n=::write(fd,pid.data(),pid.size());::close(fd);
  if(n!=ssize_t(pid.size()))throw std::runtime_error("cannot write claim "+label);return true;
}
namespace {
const umr::Array& array_field(const umr::Cache& c,const std::string& key){for(const auto& [k,v]:c)if(k==key)return v;throw std::invalid_argument("missing GRAB "+key);}
std::string text_field(const umr::Cache& c,const std::string& key,const std::string& fallback){for(const auto&[k,v]:c)if(k==key)return umr::unicode_scalar_text(v);return fallback;}
std::string relative_sequence(std::string name,const fs::path& root){
  fs::path p=name;if(p.extension()!=".npz")p+= ".npz";
  if(p.is_absolute())p=fs::weakly_canonical(p).lexically_relative(fs::weakly_canonical(root));
  for(const auto& part:p)if(part=="..")throw std::invalid_argument("sequence leaves the GRAB root");return p.generic_string();
}
V sequence_stats(const fs::path& root,const std::string& name){
  auto c=umr::load_cache(root/name);const auto& a=array_field(c,"contact");auto dict=umr::decode_pickle({a.data,a.data+a.nbytes});
  if(dict->items.size()==1)dict=dict->items[0];auto object=dict->find("object");
  if(!object||!object->array)throw std::invalid_argument("GRAB contact.object missing");
  auto labels=umr::contiguous_array(*object->array);const auto T=labels.shape.at(0),N=labels.nbytes/labels.itemsize/T;size_t count=0,first=T,last=0;
  for(size_t t=0;t<T;++t){bool contact=false;for(size_t i=0;i<N;++i){auto v=detail::numeric_value(labels,t*N+i);contact|=v==22||(v>=41&&v<=55);}if(contact){++count;first=std::min(first,t);last=t;}}
  double fps=120.;for(const auto&[k,v]:c)if(k=="framerate")fps=detail::numeric_value(umr::contiguous_array(v),0);
  V s=V::object();s.set("sequence",V::string(name));s.set("subject",V::string(text_field(c,"sbj_id",fs::path(name).parent_path().filename().string())));
  s.set("object",V::string(text_field(c,"obj_name","")));s.set("intent",V::string(text_field(c,"motion_intent","")));
  s.set("source_fps",V::floating(fps));s.set("num_frames",V::integer(std::to_string(T)));s.set("rh_contact_frames",V::integer(std::to_string(count)));
  s.set("rh_contact_s",V::floating(count/fps));s.set("rh_window_s",V::floating(count?(last+1-first)/fps:0));return s;
}
}
std::vector<std::string> bench_sequences(const BenchOptions& a,const BenchPaths& p,V& entries){
  auto seqs=a.clips;auto dataset=a.get("--dataset");
  if(dataset=="grab"&&!seqs.empty())for(auto& s:seqs)s=relative_sequence(s,p.root);
  if(dataset=="grab"&&seqs.empty()&&(a.has("--rebuild-manifest")||!fs::exists(p.manifest))){
    std::cout<<"selecting clips -> "<<p.show(p.manifest)<<std::endl;
    std::vector<std::string> names;std::regex subject("s[0-9]+");
    for(const auto& sub:fs::directory_iterator(p.root))if(sub.is_directory()&&std::regex_match(sub.path().filename().string(),subject)){
      auto sn=sub.path().filename().string();if(!a.subjects.empty()&&std::find(a.subjects.begin(),a.subjects.end(),sn)==a.subjects.end())continue;
      for(const auto& f:fs::directory_iterator(sub.path()))if(f.is_regular_file()&&f.path().extension()==".npz")names.push_back(sn+"/"+f.path().filename().string());
    }
    std::sort(names.begin(),names.end());std::vector<V> stats;std::map<std::string,std::vector<std::string>> objects;std::set<std::string> subjects;
    for(const auto& n:names){auto s=sequence_stats(p.root,n);subjects.insert(s.find("subject")->text);
      if(s.find("rh_contact_s")->real>=a.number("--min-contact-s",1))objects[s.find("object")->text].push_back(n);stats.push_back(std::move(s));}
    std::vector<std::tuple<size_t,std::string,std::string>> ranked;
    for(auto& [object,group]:objects){std::sort(group.begin(),group.end(),[](auto&x,auto&y){return bench_sha1(x)<bench_sha1(y);});
      for(size_t i=0;i<group.size();++i)ranked.emplace_back(i,bench_sha1(group[i]),group[i]);}
    std::sort(ranked.begin(),ranked.end());size_t limit=std::max(0,a.integer("--num-clips",100));
    for(size_t i=0;i<std::min(limit,ranked.size());++i)seqs.push_back(std::get<2>(ranked[i]));
    V selected=V::object();std::set<std::string> chosen_objects;
    for(auto s:stats)if(std::find(seqs.begin(),seqs.end(),s.find("sequence")->text)!=seqs.end()){
      auto n=s.find("sequence")->text;chosen_objects.insert(s.find("object")->text);s.entries.erase(s.entries.begin());selected.set(n,s);}
    V rule=V::object();rule.set("rule",V::string("rh_contact_s >= min_contact_s; round-robin over objects, sha1(path) order"));
    rule.set("num_clips",V::integer(std::to_string(limit)));rule.set("min_contact_s",V::floating(a.number("--min-contact-s",1)));
    rule.set("subjects",a.subjects.empty()?V{}:bench_strings(a.subjects));
    V m=V::object();m.set("dataset",V::string("grab"));m.set("root_env",V::string("EMR_GRAB_DIR"));m.set("selection",rule);
    m.set("num_candidates",V::integer(std::to_string(stats.size())));m.set("num_eligible",V::integer(std::to_string(ranked.size())));
    m.set("subjects",bench_strings({subjects.begin(),subjects.end()}));m.set("num_objects",V::integer(std::to_string(chosen_objects.size())));
    m.set("stats",selected);m.set("num_clips",V::integer(std::to_string(seqs.size())));m.set("sequences",bench_strings(seqs));write_bench_json(p.manifest,m);
  }else if(dataset=="oakink2"||seqs.empty()){
    auto manifest=read_bench_json(p.manifest);
    if(dataset=="oakink2"){
      const V* clips=manifest.kind==V::Kind::Array?&manifest:manifest.find("clips");if(!clips)throw std::invalid_argument("manifest needs clips");
      for(const auto& c:clips->items){if(!c.find("id"))throw std::invalid_argument("OakInk2 clip needs id");auto id=c.find("id")->text;entries.set(id,c);if(a.clips.empty())seqs.push_back(id);}
      for(const auto& id:seqs)if(!entries.find(id))throw std::invalid_argument("unknown OakInk2 clip "+id);
    }else{
      auto* ss=manifest.find("sequences");if(!ss)throw std::invalid_argument("manifest needs sequences");for(const auto& s:ss->items)seqs.push_back(s.text);
    }
  }
  int limit=a.integer("--num-clips",100);size_t n=limit<0?size_t(std::max(0,int(seqs.size())+limit)):size_t(limit);
  if(seqs.size()>n)seqs.resize(n);return seqs;
}
} // namespace htmr::emr::dexterous
