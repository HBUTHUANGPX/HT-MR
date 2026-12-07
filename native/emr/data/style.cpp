#include "style.hpp"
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
const std::array<std::string,22> names={"pelvis","left_hip","right_hip","spine1","left_knee","right_knee","spine2","left_ankle","right_ankle","spine3","left_foot","right_foot","neck","left_collar","right_collar","head","left_shoulder","right_shoulder","left_elbow","right_elbow","left_wrist","right_wrist"};
const std::array<std::string,22> sources={"Hips","LeftHip","RightHip","Chest","LeftKnee","RightKnee","Chest2","LeftAnkle","RightAnkle","Chest4","LeftToe","RightToe","Neck","LeftCollar","RightCollar","Head","LeftShoulder","RightShoulder","LeftElbow","RightElbow","LeftWrist","RightWrist"};
const int parents[]={-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19};
const std::vector<std::pair<int,int>> limbs={{1,4},{2,5},{4,7},{5,8},{16,18},{17,19},{18,20},{19,21},{0,12}};
const std::vector<std::pair<int,int>> children={{1,4},{2,5},{4,7},{5,8},{7,10},{8,11},{3,6},{6,9},{9,12},{12,15},{13,16},{14,17},{16,18},{17,19},{18,20},{19,21}};
const std::vector<int> position_indices={0,1,2,4,5,7,8,10,11,12,15,16,17,18,19,20,21};
const std::vector<int> leg_indices={1,2,4,5,7,8};
struct Options {
  fs::path raw,out,model;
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
  Options o; o.raw=r.raw/"100style/100STYLE";o.out=r.datasets/"100style_smplx";o.model=r.body_models;
  for(int i=1;i<argc;++i) {
    std::string key=argv[i],value; auto eq=key.find('='); bool assigned=eq!=std::string::npos;
    if(assigned){value=key.substr(eq+1);key.resize(eq);}
    if(key=="--help" || key=="-h"){o.help=true;return o;}
    if(key=="--styles" || key=="--types") {
      std::vector<std::string> v;
      if(assigned) v.push_back(value);
      else while(i+1<argc && !std::string(argv[i+1]).starts_with("-")) v.emplace_back(argv[++i]);
      if(key=="--styles")o.styles=std::move(v); else o.selected_types=std::move(v);
      continue;
    }
    const std::set<std::string> valid={"--raw-dir","--out-dir","--body-models","--ground-align","--ground-offset","--windows","--root-fit","--shard","--summary"};
    if(!valid.contains(key))throw std::invalid_argument("unrecognized argument: "+key);
    if(!assigned) {
      if(i+1>=argc || std::string(argv[i+1]).starts_with("--"))throw std::invalid_argument("expected value for "+key);
      value=argv[++i];
    }
    if(key=="--raw-dir")o.raw=value;
    else if(key=="--out-dir")o.out=value;
    else if(key=="--body-models")o.model=value;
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
  if(o.ground!="constant" && o.ground!="none" && o.ground!="first_frame_mesh_min")
    throw std::invalid_argument("invalid --ground-align: "+o.ground);
  if(o.ground=="constant" && !o.offset)throw std::invalid_argument("--ground-align constant needs --ground-offset");
  if(o.root_fit!="legs" && o.root_fit!="all")throw std::invalid_argument("invalid --root-fit: "+o.root_fit);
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
// NumPy's contiguous pairwise sum; used by mean of the position-error array.
double pair_sum(const double *a,size_t n) {
  if(n<8){double s=-0.;for(size_t i=0;i<n;++i)s+=a[i];return s;}
  if(n<=128){double r[8];std::copy(a,a+8,r);size_t i=8;
    for(;i<n-(n%8);i+=8)for(int k=0;k<8;++k)r[k]+=a[i+k];
    double s=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));
    for(;i<n;++i)s+=a[i];return s;
  }size_t half=n/2;half-=half%8;return pair_sum(a,half)+pair_sum(a+half,n-half);
}
Json convert(const Key &key,Span span,const Options &o,const Roots &r,
             const ConversionSmplxModel &model,const at::Tensor &betas,
             const std::array<Eigen::Matrix3d,22> &offsets,const Json &converter) {
  auto t0=std::chrono::steady_clock::now();auto &[style,type]=key;
  std::string clip=style+"_"+type;auto source=o.raw/style/(clip+".bvh");
  auto m=load_bvh(source,Eigen::Matrix3d::Identity(),CM_TO_M,span.first,span.second);
  if(std::abs(m.fps-60)>1e-6)throw std::invalid_argument("100STYLE source FPS must be 60");
  const int64_t frames=(m.num_frames()+1)/2;
  if(!frames)throw std::invalid_argument("empty 100STYLE source window: "+clip);
  std::array<size_t,22> source_indices;for(int j=0;j<22;++j)source_indices[j]=m.index(sources[j]);
  auto poses=at::zeros({frames,55,3},at::kFloat),trans=at::zeros({frames,3},at::kFloat);
  auto joints=at::zeros({frames,22,3},at::kFloat),low=at::zeros({frames},at::kFloat);
  std::vector<Eigen::Vector3d> target(frames*22);
  for(int64_t f=0;f<frames;++f) {
    std::array<Eigen::Matrix3d,22> global;
    for(int j=0;j<22;++j) {
      auto ix=2*f*m.names.size()+source_indices[j];global[j]=m.rot[ix]*offsets[j];
      target[f*22+j]=Y_UP_TO_Z_UP*m.pos[ix];
    }
    for(int j=0;j<22;++j) {
      Eigen::Matrix3d local=j==0 ? Eigen::Matrix3d(Y_UP_TO_Z_UP*global[0]) : Eigen::Matrix3d(global[parents[j]].transpose()*global[j]);
      auto aa=matrix_rotvec(local);for(int k=0;k<3;++k)poses.data_ptr<float>()[(f*55+j)*3+k]=float(aa[k]);
    }
  }
  const auto &fit=o.root_fit=="legs"?leg_indices:position_indices;
  // Preserve the reference padded batch shape, including the final short batch.
  constexpr int64_t batch=1024;
  for(int64_t start=0;start<frames;start+=batch) {
    int64_t n=std::min(batch,frames-start);auto input=at::zeros({batch,55,3},at::kFloat);
    input.slice(0,0,n).copy_(poses.slice(0,start,start+n));
    auto out=model.forward(betas,input);auto js=out.joints.slice(0,0,n).slice(1,0,22).contiguous();
    auto minimum=std::get<0>(out.vertices.slice(0,0,n).select(2,2).min(1)).contiguous();
    for(int64_t f=0;f<n;++f) {
      double tr[3]={0,0,0};
      for(int j:fit)for(int k=0;k<3;++k)tr[k]+=target[(start+f)*22+j][k]-double(js.data_ptr<float>()[(f*22+j)*3+k]);
      for(auto &v:tr)v/=fit.size();
      for(int k=0;k<3;++k)trans.data_ptr<float>()[(start+f)*3+k]=float(tr[k]);
      for(int j=0;j<22;++j)for(int k=0;k<3;++k)
        joints.data_ptr<float>()[((start+f)*22+j)*3+k]=float(double(js.data_ptr<float>()[(f*22+j)*3+k])+tr[k]);
      low.data_ptr<float>()[start+f]=float(double(minimum.data_ptr<float>()[f])+tr[2]);
    }
  }
  double dz=o.ground=="first_frame_mesh_min" ? -double(low.data_ptr<float>()[0]) : o.ground=="constant" ? o.offset.value_or(0) : 0.;
  // NumPy weak Python scalar promotion: in-place addition is float32.
  trans.select(1,2).add_(float(dz));joints.select(2,2).add_(float(dz));low.add_(float(dz));
  // Advanced indexing in the reference stores these errors joint-major.
  std::vector<double> errors;errors.reserve(frames*position_indices.size());Json by_joint=Json::object();
  for(int j:position_indices) {
    std::vector<double> e; e.reserve(frames);
    for(int64_t f=0;f<frames;++f) {
      double d[3];for(int k=0;k<3;++k)d[k]=double(joints.data_ptr<float>()[(f*22+j)*3+k])-target[f*22+j][k];
      e.push_back(std::sqrt((d[0]*d[0]+d[1]*d[1])+d[2]*d[2]));
    }
    by_joint[names[j]]=decimal_round(1000*pair_sum(e.data(),e.size())/frames,1);
    errors.insert(errors.end(),e.begin(),e.end());
  }
  std::vector<double> lows(low.data_ptr<float>(),low.data_ptr<float>()+frames);Json ps=Json::array();
  for(double p:{1.,5.,50.})ps.push_back(decimal_round(1000*percentile(lows,p),1));
  Json rec={{"clip",clip},{"style",style},{"type",type},{"frames",frames},{"fps",30},
    {"source_span_60fps",{span.first,span.second}},{"ground_offset_z",dz},
    {"joint_err_mean_mm",1000*pair_sum(errors.data(),errors.size())/errors.size()},
    {"joint_err_p99_mm",1000*percentile(errors,99)},{"joint_err_by_joint_mm",by_joint},
    {"lowest_vertex_p1_p5_p50_mm",ps}};
  auto scalar=[](double x){return umr::tensor_array(at::scalar_tensor(x,at::kDouble));};
  auto integer_array=[](int64_t x){return umr::tensor_array(at::scalar_tensor(x,at::kLong));};
  umr::Cache data={{"trans",umr::tensor_array(trans)},{"gender",umr::unicode_scalar("neutral")},
    {"mocap_frame_rate",integer_array(30)},{"betas",umr::tensor_array(betas.reshape({-1}))},
    {"poses",umr::tensor_array(poses)},{"ground_offset_z",scalar(dz)},
    {"root_orient",umr::tensor_array(poses.select(1,0).clone())},
    {"pose_body",umr::tensor_array(poses.slice(1,1,22).reshape({frames,63}).clone())},
    {"fps",scalar(30)},{"output_up",umr::unicode_scalar("z")},{"frame_start",integer_array(0)},
    {"source_frame_start_60fps",integer_array(span.first)},{"source_file",umr::unicode_scalar(rel(source,r))}};
  rec["wall_s"]=decimal_round(std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count(),2);
  nlohmann::json meta=converter;meta["wall_s"]=rec["wall_s"];
  data.emplace_back("converter",umr::unicode_scalar(python_json(meta)));
  auto dest=o.out/(clip+".npz");umr::save_result_npz(dest,data,false);rec["output"]=rel(dest,r);
  Json printed;for(auto k:{"clip","frames","joint_err_mean_mm","joint_err_p99_mm","lowest_vertex_p1_p5_p50_mm","wall_s"})printed[k]=rec[k];
  std::cout<<printed.dump()<<std::endl;return rec;
}
}
int style_main(int argc,char **argv) {
  auto r=roots();Options o;
  try{o=parse(argc,argv,r);}catch(const std::exception &e){std::cerr<<"100style-to-smplx: "<<e.what()<<'\n';return 2;}
  if(o.help){std::cout<<"100style-to-smplx [--styles [STYLE ...]] [--types [TYPE ...]]\n"
    "  [--raw-dir DIR] [--out-dir DIR] [--body-models DIR]\n"
    "  [--ground-align {constant,first_frame_mesh_min,none}] [--ground-offset METRES]\n"
    "  [--windows SPLIT_OR_JSON] [--root-fit {legs,all}] [--shard i/n] [--summary NAME]\n";return 0;}
  try {
    at::set_num_threads(1);auto spans=cuts(o.raw/"Frame_Cuts.csv");std::vector<Key> todo;
    std::vector<std::string> styles;
    if(o.styles && !o.styles->empty())styles=*o.styles;
    else {std::set<std::string> s;for(auto &[key,span]:spans)s.insert(key.first);styles.assign(s.begin(),s.end());}
    for(auto &s:styles)for(auto &t:o.selected_types)if(spans.contains({s,t}))todo.emplace_back(s,t);
    if(!o.windows.empty()) {
      spans=windows(o.windows,r);todo.clear();
      for(auto &[key,span]:spans)if((!o.styles || std::find(o.styles->begin(),o.styles->end(),key.first)!=o.styles->end()) &&
          std::find(o.selected_types.begin(),o.selected_types.end(),key.second)!=o.selected_types.end())todo.push_back(key);
    }
    std::vector<Key> selected;for(size_t i=o.shard_index;i<todo.size();i+=o.shard_count)selected.push_back(todo[i]);todo=std::move(selected);
    if(todo.empty())throw std::invalid_argument("no clips selected for this shard");
    auto first=todo.front();auto rest=rest_positions(o.raw/first.first/(first.first+"_"+first.second+".bvh"));
    ConversionSmplxModel model(o.model,16);auto target=at::zeros({int64_t(limbs.size())},at::kFloat);
    for(size_t i=0;i<limbs.size();++i){auto [a,b]=limbs[i];target.data_ptr<float>()[i]=float((rest.at(sources[a])-rest.at(sources[b])).norm());}
    auto betas=model.fit_betas(target,limbs);at::NoGradGuard guard;
    auto before=model.limb_lengths(at::zeros_like(betas),limbs),after=model.limb_lengths(betas,limbs);
    Json report=Json::object();for(size_t i=0;i<limbs.size();++i){auto [a,b]=limbs[i];report[sources[a]+"-"+sources[b]]={
      {"bvh_m",decimal_round(target[i].item<float>(),4)},{"smplx_m",decimal_round(after[i].item<float>(),4)},
      {"beta0_m",decimal_round(before[i].item<float>(),4)}};}
    auto j=model.forward(betas,at::zeros({1,55,3},at::kFloat)).joints[0].slice(0,0,22).contiguous();
    std::array<Eigen::Matrix3d,22> offsets;for(auto &v:offsets)v=Eigen::Matrix3d::Identity();
    for(auto [a,b]:children){Eigen::Vector3f direction;
      for(int k=0;k<3;++k)direction[k]=j.data_ptr<float>()[3*b+k]-j.data_ptr<float>()[3*a+k];
      offsets[a]=min_rotation_float32(direction,rest.at(sources[b])-rest.at(sources[a]));
    }
    Json converter={{"tool","convert_100style_to_smplx"},{"body_model","SMPL-X neutral (smplx/SMPLX_NEUTRAL.npz)"},
      {"num_betas",16},{"ground_align",o.ground},{"ground_offset_m",o.offset?Json(*o.offset):Json(nullptr)},
      {"root_fit",o.root_fit},{"fps",30},{"frames","Frame_Cuts.csv [START, STOP), every 2nd frame"}};
    fs::create_directories(o.out);Json records=Json::array();for(auto &key:todo)records.push_back(convert(key,spans.at(key),o,r,model,betas,offsets,converter));
    Json beta_values=Json::array();for(int i=0;i<betas.numel();++i)beta_values.push_back(double(betas.data_ptr<float>()[i]));
    auto name=o.summary.empty()?(o.shard_count==1?"conversion_summary.json":"conversion_summary_"+std::to_string(o.shard_index)+".json"):o.summary;
    std::ofstream summary(o.out/name);if(!summary)throw std::runtime_error("cannot write summary "+name);
    summary<<Json{{"converter",converter},{"betas",beta_values},{"limb_fit",report},{"clips",records}}.dump(1);
    if(!summary)throw std::runtime_error("failed to write summary "+name);return 0;
  } catch(const std::exception &e){std::cerr<<"100style-to-smplx: "<<e.what()<<'\n';return 1;}
}
} // namespace htmr::emr::data
