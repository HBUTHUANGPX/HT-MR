#include "style_soma.hpp"
#include "soma_conversion.hpp"
#include "soma_bvh.hpp"
#include "smplx_fit.hpp"
#include "bvh_io.hpp"
#include "roots.hpp"
#include "emr/config/registry.hpp"
#include "umr/unicode.hpp"
#include <ATen/Parallel.h>
#include <ATen/core/grad_mode.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
namespace fs = std::filesystem;
namespace htmr::emr::data {
namespace {
namespace fs=std::filesystem;
using Json=nlohmann::ordered_json;
using Key=std::pair<std::string,std::string>;
using Span=std::pair<int,int>;
const std::vector<std::string> types={"BR","BW","FR","FW","ID","SR","SW","TR1","TR2","TR3"};
struct Options {
  fs::path raw,out,model;
  bool no_bvh=false,check_bvh=false;
  std::string foot="flat";
  std::optional<std::vector<std::string>> styles;
  std::vector<std::string> selected_types=types;
  std::string ground="constant",root_fit="all",windows,summary;
  std::optional<double> offset;
  int shard_index=0,shard_count=1;
  bool help=false;
};
int integer(const std::string &s) {
  size_t n=0; int v=std::stoi(s,&n);
  if(n!=s.size()) throw std::invalid_argument("invalid integer: "+s); return v;
}
Options parse(int argc,char **argv,const Roots &r) {
  Options o; o.raw=r.raw/"100style/100STYLE";o.out=r.datasets/"100style_soma";o.model.clear();
  for(int i=1;i<argc;++i) {
    std::string key=argv[i],value; auto eq=key.find('='); bool assigned=eq!=std::string::npos;
    if(assigned){value=key.substr(eq+1);key.resize(eq);}
    if(key=="--help" || key=="-h"){if(assigned)throw std::invalid_argument("--help takes no value");o.help=true;return o;}
    if(key=="--no-bvh"){if(assigned)throw std::invalid_argument("--no-bvh takes no value");o.no_bvh=true;continue;}
    if(key=="--check-bvh"){if(assigned)throw std::invalid_argument("--check-bvh takes no value");o.check_bvh=true;continue;}
    if(key=="--styles" || key=="--types") {
      std::vector<std::string> v;
      if(assigned) v.push_back(value);
      else while(i+1<argc && !std::string(argv[i+1]).starts_with("-")) v.emplace_back(argv[++i]);
      if(key=="--styles")o.styles=std::move(v); else o.selected_types=std::move(v);
      continue;
    }
    const std::set<std::string> valid={"--raw-dir","--out-dir","--soma-assets","--assets","--foot-offset","--ground-align","--ground-offset","--windows","--root-fit","--shard","--summary"};
    if(!valid.contains(key))throw std::invalid_argument("unrecognized argument: "+key);
    if(!assigned) {
      if(i+1>=argc || std::string(argv[i+1]).starts_with("--"))throw std::invalid_argument("expected value for "+key);
      value=argv[++i];
    }
    if(key=="--raw-dir")o.raw=value;
    else if(key=="--out-dir")o.out=value;
    else if(key=="--soma-assets" || key=="--assets")o.model=value;
    else if(key=="--foot-offset")o.foot=value;
    else if(key=="--ground-align")o.ground=value;
    else if(key=="--root-fit")o.root_fit=value;
    else if(key=="--windows")o.windows=value;
    else if(key=="--summary")o.summary=value;
    else if(key=="--ground-offset") {
      size_t n;double v=std::stod(value,&n);
      if(n!=value.size() || !std::isfinite(v))throw std::invalid_argument("invalid ground offset");o.offset=v;
    } else {
      auto slash=value.find('/');
      if(slash==std::string::npos)throw std::invalid_argument("--shard must be i/n");
      o.shard_index=integer(value.substr(0,slash));o.shard_count=integer(value.substr(slash+1));
      if(o.shard_count<=0 || o.shard_index<0 || o.shard_index>=o.shard_count)
        throw std::invalid_argument("--shard requires 0 <= i < n");
    }
  }
  if(o.ground!="constant" && o.ground!="none")
    throw std::invalid_argument("invalid --ground-align: "+o.ground);
  if(o.ground=="constant" && !o.offset)throw std::invalid_argument("--ground-align constant needs --ground-offset");
  if(o.root_fit!="legs" && o.root_fit!="all")throw std::invalid_argument("invalid --root-fit: "+o.root_fit);
  if(o.foot!="flat" && o.foot!="bone")throw std::invalid_argument("invalid --foot-offset: "+o.foot);
  return o;
}
// RFC4180 fields, including escaped quotes, CRLF and embedded newlines.
std::vector<std::vector<std::string>> csv(const fs::path &p) {
  std::ifstream in(p,std::ios::binary);if(!in)throw std::runtime_error("cannot open "+p.string());
  std::vector<std::vector<std::string>> rows;std::vector<std::string> row;std::string field;bool quoted=false,started=false;
  for(char c;in.get(c);) {
    started=true;
    if(quoted) {if(c=='"'){if(in.peek()=='"'){in.get();field+='"';}else quoted=false;}else field+=c;continue;}
    if(c=='"' && field.empty()){quoted=true;continue;}
    if(c==','){row.push_back(field);field.clear();continue;}
    if(c=='\r' || c=='\n') {
      if(c=='\r' && in.peek()=='\n')in.get();row.push_back(field);field.clear();
      if(row.size()!=1 || !row[0].empty())rows.push_back(std::move(row));row.clear();started=false;
    } else field+=c;
  }
  if(quoted)throw std::invalid_argument("unterminated quoted CSV field");
  if(started){row.push_back(field);rows.push_back(std::move(row));}
  return rows;
}
std::map<Key,Span> cuts(const fs::path &p) {
  auto rows=csv(p);if(rows.empty())throw std::invalid_argument("empty Frame_Cuts.csv");
  std::map<std::string,size_t> columns;for(size_t i=0;i<rows[0].size();++i)columns[rows[0][i]]=i;
  std::map<Key,Span> out;
  for(size_t i=1;i<rows.size();++i) {
    auto get=[&](const std::string &k)->const std::string& {return rows[i].at(columns.at(k));};
    for(auto &t:types) if(get(t+"_START")!="N/A")
      out[{get("STYLE_NAME"),t}]={integer(get(t+"_START")),integer(get(t+"_STOP"))};
  }return out;
}
std::map<Key,Span> windows(const std::string &name,const Roots &r) {
  fs::path path=name;
  if(!path.has_extension()) {
    EmrRoots registered; registered.config=r.config;
    path=benchmark_config(registered,name);
  }
  std::ifstream in(path);if(!in)throw std::runtime_error("cannot open "+path.string());
  Json doc=Json::parse(in);auto it=doc.find("windows_60fps");
  if(it==doc.end())it=doc.find("spans_60fps");
  if(it==doc.end() || it->is_null())throw std::invalid_argument(path.filename().string()+": no windows_60fps");
  std::map<Key,Span> out;
  auto add=[&](const std::string &clip,const Json &span){
    auto split=clip.rfind('_');if(split==std::string::npos || span.size()!=2)throw std::invalid_argument("invalid window: "+clip);
    out[{clip.substr(0,split),clip.substr(split+1)}]={span.at(0).get<int>(),span.at(1).get<int>()};
  };
  if(it->is_array()) for(auto &v:*it)add(v.at(0).get<std::string>(),v.at(1));
  else for(auto item=it->begin();item!=it->end();++item)add(item.key(),item.value());
  return out;
}
const std::vector<std::pair<std::string,std::string>> pairs={
 {"LeftLeg","LeftHip"},{"RightLeg","RightHip"},{"LeftShin","LeftKnee"},{"RightShin","RightKnee"},
 {"LeftFoot","LeftAnkle"},{"RightFoot","RightAnkle"},{"LeftToeBase","LeftToe"},{"RightToeBase","RightToe"},
 {"Neck1","Neck"},{"Head","Head"},{"LeftArm","LeftShoulder"},{"RightArm","RightShoulder"},
 {"LeftForeArm","LeftElbow"},{"RightForeArm","RightElbow"},{"LeftHand","LeftWrist"},{"RightHand","RightWrist"}};
// NumPy pairwise reduction for contiguous statistics.
double pair_sum(const double* a,size_t n){
 if(n<8){double s=-0.;for(size_t i=0;i<n;++i)s+=a[i];return s;}
 if(n<=128){double r[8];std::copy(a,a+8,r);size_t i=8;for(;i<n-n%8;i+=8)for(int k=0;k<8;++k)r[k]+=a[i+k];double s=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));for(;i<n;++i)s+=a[i];return s;}
 auto h=n/2;h-=h%8;return pair_sum(a,h)+pair_sum(a+h,n-h);
}
Json convert(const Key& key,Span span,const Options& o,const Roots& r,const SomaConversionBody& body,const Json& converter){
 auto start=std::chrono::steady_clock::now();auto [style,type]=key;std::string clip=style+"_"+type;auto source=o.raw/style/(clip+".bvh");
 if(span.first<0||span.second<=span.first)throw std::invalid_argument("invalid source span: "+clip);
 auto m=load_bvh(source,Eigen::Matrix3d::Identity(),CM_TO_M,span.first,span.second);if(!std::isfinite(m.fps)||std::abs(m.fps-60)>1e-6)throw std::invalid_argument("100STYLE source FPS must be 60");
 std::vector<int64_t> keep;for(size_t f=0;f<m.num_frames();f+=2)keep.push_back(f);int64_t n=keep.size();if(!n)throw std::invalid_argument("empty source span: "+clip);
 auto local=transfer(m,keep,body),trans=at::zeros({n,3},at::kDouble),joints=at::zeros({n,77,3},at::kDouble);std::vector<double> low(n);
 std::vector<int64_t> si,bi;for(auto& [a,b]:pairs){si.push_back(body.idx(a));bi.push_back(m.index(b));}size_t fits=o.root_fit=="legs"?6:pairs.size();
 constexpr int64_t batch=1024;
 for(int64_t s=0;s<n;s+=batch){auto e=std::min(s+batch,n);auto z=body.pose(local.slice(0,s,e),at::zeros({e-s,3},at::kDouble));auto js=z.joints.contiguous();auto lows=std::get<0>(z.vertices.select(2,1).min(1)).contiguous();
   for(int64_t f=s;f<e;++f){double tr[3]={0,0,0};for(size_t j=0;j<fits;++j)for(int k=0;k<3;++k)tr[k]+=m.pos[keep[f]*m.names.size()+bi[j]][k]-js.data_ptr<double>()[((f-s)*77+si[j])*3+k];for(double& v:tr)v/=fits;
     for(int k=0;k<3;++k)trans.data_ptr<double>()[f*3+k]=tr[k];for(int j=0;j<77;++j)for(int k=0;k<3;++k)joints.data_ptr<double>()[(f*77+j)*3+k]=js.data_ptr<double>()[((f-s)*77+j)*3+k]+tr[k];low[f]=lows.data_ptr<double>()[f-s]+tr[1];}
 }
 double dz=o.ground=="constant"?*o.offset:0;trans.select(1,1).add_(dz);joints.select(2,1).add_(dz);for(double& v:low)v+=dz;
 // Advanced indexed NumPy arrays are joint-major here.
 std::vector<double> errors;Json by=Json::object();
 for(size_t j=0;j<pairs.size();++j){std::vector<double> err;for(int64_t f=0;f<n;++f){double d[3];for(int k=0;k<3;++k)d[k]=joints.data_ptr<double>()[(f*77+si[j])*3+k]-m.pos[keep[f]*m.names.size()+bi[j]][k];err.push_back(std::sqrt((d[0]*d[0]+d[1]*d[1])+d[2]*d[2]));}by[pairs[j].first]=decimal_round(1000*pair_sum(err.data(),err.size())/n,1);errors.insert(errors.end(),err.begin(),err.end());}
 Json ps=Json::array();for(double p:{1.,5.,50.})ps.push_back(decimal_round(1000*percentile(low,p),1));
 Json rec={{"clip",clip},{"style",style},{"type",type},{"frames",n},{"fps",30},{"source_span_60fps",{span.first,span.second}},{"ground_offset_m",dz},{"joint_err_mean_mm",1000*pair_sum(errors.data(),errors.size())/errors.size()},{"joint_err_p99_mm",1000*percentile(errors,99)},{"joint_err_by_joint_mm",by},{"lowest_vertex_p1_p5_p50_mm",ps}};
 std::string text;if(!o.no_bvh||o.check_bvh)text=soma_bvh_text(body.rest_joints,local,trans,30);
 if(o.check_bvh){auto [names,bpos]=bvh_fk(text);if(bpos.size()!=size_t(n)*names.size())throw std::runtime_error("SOMA BVH readback frame mismatch");double maximum=0;
   for(int j=0;j<77;++j){auto it=std::find(names.begin(),names.end(),body.names[j]);if(it==names.end())throw std::runtime_error("SOMA BVH readback joint missing");auto bj=it-names.begin();for(int64_t f=0;f<n;++f)for(int k=0;k<3;++k)maximum=std::max(maximum,std::abs(bpos[f*names.size()+bj][k]/100-joints.data_ptr<double>()[(f*77+j)*3+k]));}rec["bvh_readback_max_mm"]=1000*maximum;
 }
 auto scalar=[](double v){return umr::tensor_array(at::scalar_tensor(v,at::kDouble));};
 umr::Cache meta={{"fps",scalar(30)},{"up",umr::unicode_scalar("y")},{"frame_start",umr::tensor_array(at::scalar_tensor(span.first,at::kLong))},{"source_file",umr::unicode_scalar(rel(source,r))},{"ground_offset_m",scalar(dz)},{"rest_joints",umr::tensor_array(body.rest_joints.to(at::kFloat))},{"rest_ground_y",scalar(body.rest_ground_y)},{"joint_parents",umr::tensor_array(at::tensor(body.parents,at::kLong))},{"converter",umr::unicode_scalar(python_json(nlohmann::json(converter)))}};
 auto dest=o.out/(clip+".npz");save_soma_npz(dest,body,soma_rotvec(local),trans,meta);
 if(!o.no_bvh){std::ofstream out(o.out/(clip+".bvh"));out<<text;out.close();if(!out)throw std::runtime_error("cannot write BVH: "+clip);}
 rec["wall_s"]=decimal_round(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),2);rec["output"]=rel(dest,r);
 Json printed;for(auto k:{"clip","frames","joint_err_mean_mm","joint_err_p99_mm","lowest_vertex_p1_p5_p50_mm","bvh_readback_max_mm","wall_s"})printed[k]=rec.contains(k)?rec[k]:Json(nullptr);std::cout<<printed.dump()<<std::endl;return rec;
}
}
int style_soma_main(int argc,char** argv){
 Roots r;Options o;try{r=roots();}catch(const std::exception& e){std::cerr<<"100style-to-soma: "<<e.what()<<'\n';return 1;}
 try{o=parse(argc,argv,r);}catch(const std::exception& e){std::cerr<<"100style-to-soma: "<<e.what()<<'\n';return 2;}
 if(o.help){std::cout<<"100style-to-soma [--styles [STYLE ...]] [--types [TYPE ...]]\n"
 "  [--raw-dir DIR] [--out-dir DIR] [--soma-assets DIR]\n"
 "  [--ground-align {constant,none}] [--ground-offset METRES]\n"
 "  [--windows SPLIT_OR_JSON] [--shard i/n] [--no-bvh] [--check-bvh]\n"
 "  [--root-fit {legs,all}] [--foot-offset {bone,flat}] [--summary NAME]\n";return 0;}
 try{at::set_num_threads(1);at::NoGradGuard guard;auto spans=cuts(o.raw/"Frame_Cuts.csv");std::vector<Key> todo;std::vector<std::string> styles;
  if(o.styles&&!o.styles->empty())styles=*o.styles;else{std::set<std::string>s;for(auto& [k,v]:spans)s.insert(k.first);styles.assign(s.begin(),s.end());}
  for(auto&s:styles)for(auto&t:o.selected_types)if(spans.contains({s,t}))todo.emplace_back(s,t);
  if(!o.windows.empty()){spans=windows(o.windows,r);todo.clear();for(auto&[k,v]:spans)if((!o.styles||std::find(o.styles->begin(),o.styles->end(),k.first)!=o.styles->end())&&std::find(o.selected_types.begin(),o.selected_types.end(),k.second)!=o.selected_types.end())todo.push_back(k);}
  std::vector<Key> selected;for(size_t i=o.shard_index;i<todo.size();i+=o.shard_count)selected.push_back(todo[i]);todo=std::move(selected);if(todo.empty())throw std::invalid_argument("no clips selected for this shard");
  auto first=todo.front();SomaConversionBody body(rest_positions(o.raw/first.first/(first.first+"_"+first.second+".bvh")),o.foot,style_soma_rig(),o.model);
  Json converter={{"tool","convert_100style_to_soma"},{"body_model","SOMA-X soma identity (PCA 0) + bone-length scales"},{"rig","SOMA 78-joint (enable_procedural_transforms=False), no correctives"},{"ground_align",o.ground},{"ground_offset_m",o.offset?Json(*o.offset):Json(nullptr)},{"fps",30},{"foot_offset",o.foot},{"root_fit",o.root_fit},{"frames","Frame_Cuts.csv [START, STOP), every 2nd frame"},{"up","y"},{"unit","meters"}};
  fs::create_directories(o.out);Json records=Json::array();for(auto&key:todo)records.push_back(convert(key,spans.at(key),o,r,body,converter));
  auto name=o.summary.empty()?(o.shard_count==1?"conversion_summary.json":"conversion_summary_"+std::to_string(o.shard_index)+".json"):o.summary;std::ofstream out(o.out/name);out<<Json{{"converter",converter},{"bone_scales",body.scale_report},{"clips",records}}.dump(1);out.close();if(!out)throw std::runtime_error("cannot write summary "+name);return 0;
 }catch(const std::exception&e){std::cerr<<"100style-to-soma: "<<e.what()<<'\n';return 1;}
}
} // namespace htmr::emr::data
