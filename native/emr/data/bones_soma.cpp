#include "bones_soma.hpp"
#include "bvh_io.hpp"
#include "roots.hpp"
#include "smplx_fit.hpp"
#include "soma_bvh.hpp"
#include "umr/array.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace htmr::emr::data {
namespace {
namespace fs = std::filesystem;
using Json=nlohmann::json;
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
using RowM3=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
constexpr double ankle_above_sole=.0665, lift=.10, still_mps=.20;
constexpr size_t min_run=10;

// CSV records may contain commas, escaped quotes, and embedded newlines.
std::vector<std::vector<std::string>> csv(std::istream &in) {
  std::vector<std::vector<std::string>> rows;
  std::vector<std::string> row;
  std::string value;
  bool quoted=false;
  for(char c;in.get(c);) {
    if(c=='"') {
      if(quoted && in.peek()=='"') { in.get(); value+='"'; }
      else quoted=!quoted;
    } else if(c==',' && !quoted) {
      row.push_back(value); value.clear();
    } else if((c=='\n' || c=='\r') && !quoted) {
      if(c=='\r' && in.peek()=='\n') in.get();
      // csv.DictReader skips genuinely empty records.
      if(!row.empty() || !value.empty()) { row.push_back(value); rows.push_back(row); }
      row.clear(); value.clear();
    } else value+=c;
  }
  if(quoted) throw std::invalid_argument("unterminated quoted CSV field");
  if(!row.empty() || !value.empty()) {row.push_back(value); rows.push_back(row);}
  if(in.bad()) throw std::runtime_error("metadata read failed");
  return rows;
}
const umr::Array &field(const umr::Cache &cache,const std::string &name) {
  for(const auto &[key,value]:cache) if(key==name) return value;
  throw std::invalid_argument("identity archive missing field: "+name);
}
void put(at::Tensor &tensor,int64_t index,const V3 &v) {
  auto *p=tensor.data_ptr<double>()+index*3;
  for(int k=0;k<3;++k) p[k]=v[k];
}
struct Converted { at::Tensor poses,transl,rest; Json record; };
Converted convert_move(const fs::path &path,const KimodoSkeleton &sk,int step) {
  if(!fs::exists(path))
    throw std::runtime_error("FileNotFoundError(2, 'No such file or directory')");
  auto m=load_bvh(path,M3::Identity(),CM_TO_M,0,{},step);
  const size_t frames=m.num_frames(), count=m.names.size();
  if(!frames) throw std::invalid_argument("BVH has no selected frames");
  if(!std::isfinite(m.fps) || m.fps<=0)
    throw std::invalid_argument("BVH frame rate must be finite and positive");
  std::array<size_t,77> idx;
  std::array<M3,77> orient;
  for(int j=0;j<77;++j) {
    idx[j]=m.index(sk.names[j]);
    orient[j]=Eigen::Map<const RowM3>(sk.orient.data_ptr<double>()+j*9);
  }
  Converted out{at::empty({int64_t(frames),77,3},at::kDouble),
    at::empty({int64_t(frames),3},at::kDouble),at::zeros({77,3},at::kDouble),Json::object()};
  std::array<V3,77> rest;
  rest[0]=V3::Zero();
  for(int j=1;j<77;++j) {
    int p=sk.parents[j];
    rest[j]=rest[p]+orient[p]*(m.offsets[idx[j]]*CM_TO_M);
    put(out.rest,j,rest[j]);
  }
  const std::array<size_t,4> feet={m.index("LeftToeBase"),m.index("RightToeBase"),
                                 m.index("LeftFoot"),m.index("RightFoot")};
  Json segments=Json::array();
  size_t begin=0, elevated_frames=0;
  bool in_run=false;
  std::vector<double> low(frames);
  for(size_t t=0;t<frames;++t) {
    std::array<M3,77> global;
    low[t]=std::numeric_limits<double>::infinity();
    for(int j=0;j<77;++j) {
      const auto &pos=m.pos[t*count+idx[j]];
      if(!pos.allFinite()) throw std::invalid_argument("BVH contains nonfinite positions");
      low[t]=std::min(low[t],pos.y());
      global[j]=m.rot[t*count+idx[j]]*orient[j].transpose();
      if(!global[j].allFinite()) throw std::invalid_argument("BVH contains nonfinite rotations");
      M3 local=j==0 ? global[j] : M3(global[sk.parents[j]].transpose()*global[j]);
      put(out.poses,t*77+j,matrix_rotvec(local));
    }
    put(out.transl,t,m.pos[t*count+idx[0]]);
    std::array<double,4> speed{};
    if(frames>1) {
      size_t before=t==0 ? 0 : t-1, after=t+1==frames ? t : t+1;
      for(size_t k=0;k<feet.size();++k)
        speed[k]=((m.pos[after*count+feet[k]]-m.pos[before*count+feet[k]])/
                  double(after-before)).norm()*m.fps;
    }
    bool still=std::max(speed[0],speed[2])<still_mps || std::max(speed[1],speed[3])<still_mps;
    bool raised=low[t]>lift && still;
    if(raised && !in_run) { begin=t; in_run=true; }
    if(in_run && (!raised || t+1==frames)) {
      size_t end=raised ? t+1 : t;
      if(end-begin>=min_run) {segments.push_back({begin,end}); elevated_frames+=end-begin;}
      in_run=false;
    }
  }
  out.record={{"frames",frames},{"fps",m.fps},{"elevated_frames",elevated_frames},
    {"elevated_segments",segments},{"lowest_joint_p1_p50_mm",
    {decimal_round(1000*percentile(low,1),1),decimal_round(1000*percentile(low,50),1)}}};
  out.poses=out.poses.to(at::kFloat); out.transl=out.transl.to(at::kFloat);
  return out;
}
int integer(const std::string &s,const std::string &key) {
  size_t used=0; int n=std::stoi(s,&used);
  if(used!=s.size()) throw std::invalid_argument("invalid integer for "+key+": "+s);
  return n;
}
void validate(const BonesSomaOptions &o) {
  if(o.step<=0) throw std::invalid_argument("--step must be positive");
  if(o.shard_count<=0 || o.shard_index<0 || o.shard_index>=o.shard_count)
    throw std::invalid_argument("--shard requires 0 <= I < N and N > 0");
}
} // namespace

nlohmann::json convert_bones_seed_to_soma(const BonesSomaOptions &options) {
  validate(options);
  auto o=options;
  const auto r=roots();
  if(o.raw_dir.empty()) o.raw_dir=r.raw/"bones_seed";
  if(o.out_dir.empty()) o.out_dir=r.datasets/"bones_seed_soma";
  if(o.metadata.empty()) o.metadata=o.raw_dir/"metadata/seed_metadata_v004.csv";
  std::ifstream metadata(o.metadata);
  if(!metadata) throw std::invalid_argument("cannot read metadata: "+o.metadata.string());
  auto table=csv(metadata);
  if(table.empty()) throw std::invalid_argument("metadata CSV is empty");
  auto column=[&](const std::string &name) {
    auto it=std::find(table[0].begin(),table[0].end(),name);
    if(it==table[0].end()) throw std::invalid_argument("metadata missing column: "+name);
    return size_t(it-table[0].begin());
  };
  auto name_col=column("move_name"), path_col=column("move_soma_uniform_path");
  std::map<std::string,std::string> rows;
  for(size_t k=1;k<table.size();++k) {
    if(table[k].size()<=std::max(name_col,path_col))
      throw std::invalid_argument("metadata has a short record at row "+std::to_string(k+1));
    rows[table[k][name_col]]=table[k][path_col];
  }
  std::set<std::string> wanted(o.moves.begin(),o.moves.end());
  if(!o.moves_file.empty()) {
    std::ifstream in(o.moves_file);
    if(!in) throw std::invalid_argument("cannot read moves file: "+o.moves_file.string());
    for(std::string move;in>>move;) wanted.insert(move);
    if(in.bad()) throw std::runtime_error("moves file read failed");
  }
  bool filter=!o.moves.empty() || !o.moves_file.empty();
  std::vector<std::string> missing;
  for(const auto &move:wanted) if(!rows.count(move) && missing.size()<5) missing.push_back(move);
  if(!missing.empty()) throw std::invalid_argument("unknown moves: "+Json(missing).dump());
  std::vector<std::string> moves;
  size_t selected=0;
  for(const auto &[move,path]:rows) {
    if(filter && !wanted.count(move)) continue;
    if(selected++ % size_t(o.shard_count)==size_t(o.shard_index)) moves.push_back(move);
  }
  auto sk=kimodo_skeleton();
  auto shape=umr::load_cache(o.raw_dir/"soma_shapes/soma_base_fit_mhr_params.npz");
  // Keep original dtype, rank and storage semantics for MHR identity metadata.
  auto identity=field(shape,"identity_params"), scales=field(shape,"scale_params");
  fs::create_directories(o.out_dir);
  Json converter={{"tool","convert_bones_seed_to_soma"},{"source","BONES-SEED soma_uniform BVH"},
    {"step",o.step},{"rest","BVH skeleton"},{"ankle_above_sole_m",ankle_above_sole},
    {"unit","meters"},{"up","y"}};
  Json records=Json::object();
  at::Tensor rest_ref;
  auto started=std::chrono::steady_clock::now();
  size_t errors=0;
  auto seconds=[&] {return std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();};
  for(size_t k=0;k<moves.size();++k) {
    const auto &move=moves[k];
    Converted converted;
    try { converted=convert_move(o.raw_dir/rows.at(move),sk,o.step); }
    catch(const std::exception &e) {
      std::string error=e.what();
      records[move]={{"error",error.substr(0,300)}}; ++errors;
      std::cout<<move<<" ERROR "<<error.substr(0,200)<<std::endl;
      continue;
    }
    if(!rest_ref.defined()) rest_ref=converted.rest.clone();
    converted.record["rest_dev_mm"]=decimal_round(1000*(converted.rest-rest_ref).abs().max().item<double>(),3);
    records[move]=converted.record;
    fs::path output=o.out_dir/(move+".npz");
    if(fs::exists(output) && !o.overwrite) continue;
    umr::Cache fields;
    auto add=[&](const char *key,const at::Tensor &t) {fields.emplace_back(key,umr::tensor_array(t));};
    auto string=[&](const char *key,const std::string &v) {fields.emplace_back(key,umr::unicode_scalar(v));};
    add("poses",converted.poses); add("transl",converted.transl);
    fields.emplace_back("joint_names",umr::unicode_strings(sk.names));
    string("unit","meters"); string("rotation_repr","rotvec");
    add("absolute_pose",at::scalar_tensor(false,at::kBool));
    add("keep_root",at::scalar_tensor(false,at::kBool));
    string("identity_model_type","mhr");
    fields.emplace_back("identity_coeffs",identity); fields.emplace_back("scale_params",scales);
    add("fps",at::scalar_tensor(converted.record.at("fps").get<double>(),at::kDouble));
    string("up","y"); add("frame_start",at::scalar_tensor(int64_t(0),at::kLong));
    string("source_file",(fs::path("raw_datasets/locomotion/bones_seed")/rows.at(move)).generic_string());
    add("ground_offset_m",at::scalar_tensor(0.,at::kDouble));
    add("rest_joints",converted.rest.to(at::kFloat));
    auto foot=std::find(sk.names.begin(),sk.names.end(),"LeftFoot")-sk.names.begin();
    add("rest_ground_y",at::scalar_tensor(converted.rest[foot][1].item<double>()-ankle_above_sole,at::kDouble));
    add("joint_parents",at::tensor(sk.parents,at::kLong));
    string("converter",python_json(converter));
    umr::save_cache(output,fields,false);
    if((k+1)%200==0) std::cout<<k+1<<'/'<<moves.size()<<" moves, "<<std::llround(seconds())<<" s"<<std::endl;
  }
  Json summary={{"converter",converter},{"moves",records}};
  std::string name=o.shard_count==1 ? "conversion_summary.json" : "conversion_summary_"+std::to_string(o.shard_index)+".json";
  std::ofstream out(o.out_dir/name);
  if(!out) throw std::runtime_error("cannot write summary: "+(o.out_dir/name).string());
  out<<summary.dump(1); out.close();
  if(!out) throw std::runtime_error("summary write failed");
  std::cout<<moves.size()<<" moves in "<<std::llround(seconds())<<" s; errors: "<<errors<<std::endl;
  return summary;
}

int bones_soma_main(int argc,char **argv) {
  BonesSomaOptions options;
  try {
    for(int i=1;i<argc;++i) {
      std::string key=argv[i],value;
      auto eq=key.find('='); bool inline_value=eq!=std::string::npos;
      if(inline_value) {value=key.substr(eq+1); key.resize(eq);}
      if(key=="--help" || key=="-h") {
        if(inline_value) throw std::invalid_argument(key+" takes no value");
        std::cout<<"Convert BONES-SEED SOMA Uniform BVH moves to SOMA-X NPZ animations.\n"
          "Usage: bones-seed-to-soma [OPTIONS]\n"
          "  --raw-dir PATH      BONES-SEED root (default data/raw_datasets/locomotion/bones_seed)\n"
          "  --metadata PATH     Default <raw-dir>/metadata/seed_metadata_v004.csv\n"
          "  --out-dir PATH      Default data/datasets/locomotion/bones_seed_soma\n"
          "  --moves [MOVE ...]  Select moves (default all)\n"
          "  --moves-file PATH   Whitespace-separated move names, combined with --moves\n"
          "  --step N            Keep every N-th frame, from frame zero (4)\n"
          "  --shard I/N         Sorted unique moves, every N-th from I (0/1)\n"
          "  --overwrite         Replace existing NPZ files\n";
        return 0;
      }
      if(key=="--overwrite") {
        if(inline_value) throw std::invalid_argument(key+" takes no value");
        options.overwrite=true; continue;
      }
      if(key=="--moves") {
        options.moves.clear();
        if(inline_value) {
          if(value.empty()) throw std::invalid_argument("empty move name");
          options.moves.push_back(value);
        }
        while(i+1<argc && !std::string(argv[i+1]).starts_with('-')) options.moves.emplace_back(argv[++i]);
        continue;
      }
      if(key!="--raw-dir" && key!="--metadata" && key!="--out-dir" && key!="--moves-file" && key!="--step" && key!="--shard")
        throw std::invalid_argument("unrecognized argument: "+key);
      if(!inline_value) {
        if(i+1>=argc || std::string(argv[i+1]).starts_with("--") || std::string(argv[i+1])=="-h")
          throw std::invalid_argument("missing value for "+key);
        value=argv[++i];
      }
      if(value.empty()) throw std::invalid_argument("empty value for "+key);
      if(key=="--raw-dir") options.raw_dir=value;
      else if(key=="--metadata") options.metadata=value;
      else if(key=="--out-dir") options.out_dir=value;
      else if(key=="--moves-file") options.moves_file=value;
      else if(key=="--step") options.step=integer(value,key);
      else {
        auto slash=value.find('/');
        if(slash==std::string::npos || value.find('/',slash+1)!=std::string::npos)
          throw std::invalid_argument("--shard must be I/N");
        options.shard_index=integer(value.substr(0,slash),key);
        options.shard_count=integer(value.substr(slash+1),key);
      }
    }
    validate(options);
  } catch(const std::exception &e) {
    std::cerr<<"bones-seed-to-soma: "<<e.what()<<'\n'; return 2;
  }
  try {convert_bones_seed_to_soma(options); return 0;}
  catch(const std::exception &e) {
    std::cerr<<"bones-seed-to-soma: "<<e.what()<<'\n'; return 1;
  }
}
} // namespace htmr::emr::data
