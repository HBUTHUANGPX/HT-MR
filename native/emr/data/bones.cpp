#include "bones.hpp"
#include "smplx_fit.hpp"
#include "roots.hpp"
#include "umr/array.hpp"
#include "umr/numerics.hpp"
#include "umr/python_string.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <ATen/Parallel.h>
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <torch/cuda.h>
#include <torch/csrc/autograd/autograd.h>
#include <torch/optim/lbfgs.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>

namespace htmr::emr::data {
namespace {
using at::indexing::Slice;
using Json = nlohmann::json;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
constexpr int parent[22] = {-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19};
const std::array<std::string,22> joint_names = {
  "pelvis","left_hip","right_hip","spine1","left_knee","right_knee","spine2",
  "left_ankle","right_ankle","spine3","left_foot","right_foot","neck","left_collar",
  "right_collar","head","left_shoulder","right_shoulder","left_elbow","right_elbow",
  "left_wrist","right_wrist"};
const std::array<std::string,22> source_names = {
  "Hips","LeftLeg","RightLeg","Spine1","LeftShin","RightShin","Spine2","LeftFoot",
  "RightFoot","Chest","LeftToeBase","RightToeBase","Neck1","LeftShoulder","RightShoulder",
  "Head","LeftArm","RightArm","LeftForeArm","RightForeArm","LeftHand","RightHand"};
const std::vector<int64_t> position_indices = {0,1,2,4,5,7,8,10,11,12,15,16,17,18,19,20,21};
const std::vector<std::pair<int,int>> limbs = {
  {1,4},{2,5},{4,7},{5,8},{16,18},{17,19},{18,20},{19,21},{0,12}};
const std::vector<std::pair<int,int>> bone_children = {
  {1,4},{2,5},{4,7},{5,8},{7,10},{8,11},{3,6},{6,9},{9,12},{12,15},
  {13,16},{14,17},{16,18},{17,19},{18,20},{19,21}};
M3 coordinate_rotation() {
  M3 c; c << 1,0,0, 0,0,-1, 0,1,0; return c;
}
const umr::Array &field(const umr::Cache &c, const std::string &name) {
  for (const auto &[k,v] : c) if (k == name) return v;
  throw std::invalid_argument("BONES SOMA missing NPZ field: " + name);
}
at::Tensor tensor(const umr::Cache &c, const std::string &name, at::ScalarType dtype) {
  return umr::array_tensor(field(c,name)).to(dtype).contiguous();
}
// SciPy Rotation.from_rotvec uses the quaternion half-angle series, including
// near zero, rather than the pose fitter's clamped Rodrigues expression.
M3 rotation_matrix(const V3 &v) {
  double angle = std::sqrt((v[0]*v[0]+v[1]*v[1])+v[2]*v[2]);
  double s = angle <= 1e-3 ? .5-angle*angle/48+std::pow(angle,4)/3840
                          : std::sin(angle/2)/angle;
  double x=s*v[0],y=s*v[1],z=s*v[2],w=std::cos(angle/2);
  double xx=x*x,yy=y*y,zz=z*z,ww=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
  M3 out; out << xx-yy-zz+ww,2*(xy-zw),2*(xz+yw),
    2*(xy+zw),-xx+yy-zz+ww,2*(yz-xw),2*(xz-yw),2*(yz+xw),-xx-yy+zz+ww;
  return out;
}
V3 vector_at(const at::Tensor &t, int64_t index) {
  const auto *p=t.data_ptr<double>()+3*index; return {p[0],p[1],p[2]};
}
void put_vector(at::Tensor &t, int64_t index, const V3 &v) {
  auto *p=t.data_ptr<double>()+3*index;
  for(int k=0;k<3;++k) p[k]=v[k];
}
// Preserve NumPy's BLAS dispatch, including the transposed left operand used
// for local rotations. Eigen's reductions differ by ulps that LBFGS amplifies.
M3 numpy_matmul(const M3 &a,const M3 &b,bool transpose_a=false) {
  Eigen::Matrix<double,3,3,Eigen::RowMajor> ar=a,br=b;
  umr::MatrixView av{ar.data(),3,3,3,1},bv{br.data(),3,3,3,1};
  auto result=umr::matmul(transpose_a?av.transpose():av,bv);
  return Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(result.data());
}
V3 numpy_matvec(const M3 &a,const V3 &b) {
  Eigen::Matrix<double,3,3,Eigen::RowMajor> ar=a;
  auto result=umr::matmul({ar.data(),3,3,3,1},{b.data(),3,1,1,1});
  return {result[0],result[1],result[2]};
}
// np.einsum("tpab,pb->tpa") has a different reduction order from matmul.
V3 numpy_einsum_matvec(const M3 &a,const V3 &b) {
  V3 out;
  for(int i=0;i<3;++i)
    out[i]=(a(i,0)*b[0]+a(i,2)*b[2])+a(i,1)*b[1];
  return out;
}
struct Soma {
  int64_t frames=0, count=0;
  double fps=0;
  std::string source_file;
  std::vector<std::string> names;
  std::array<int,22> source{};
  at::Tensor rest;
  std::vector<M3> rotations;
  std::vector<V3> positions;
};
Soma soma_globals(const std::filesystem::path &path) {
  auto cache=umr::load_cache(path);
  for(auto &[k,v]:cache) v=umr::contiguous_array(v);
  Soma s;
  s.names=umr::array_item_strings(field(cache,"joint_names"));
  auto poses=tensor(cache,"poses",at::kDouble), trans=tensor(cache,"transl",at::kDouble);
  auto parents=tensor(cache,"joint_parents",at::kLong);
  s.rest=tensor(cache,"rest_joints",at::kDouble);
  s.fps=tensor(cache,"fps",at::kDouble).item<double>();
  s.source_file=umr::array_metadata_string(field(cache,"source_file"));
  if(poses.dim()!=3 || poses.size(2)!=3 || poses.size(0)<=0 || poses.size(1)<=0)
    throw std::invalid_argument("BONES SOMA poses must have shape [T,J,3] with T,J > 0");
  s.frames=poses.size(0); s.count=poses.size(1);
  if(int64_t(s.names.size())!=s.count || s.rest.sizes()!=at::IntArrayRef({s.count,3}) ||
     parents.dim()!=1 || parents.numel()!=s.count || trans.sizes()!=at::IntArrayRef({s.frames,3}) ||
     !std::isfinite(s.fps) || s.fps<=0 || !at::isfinite(poses).all().item<bool>() ||
     !at::isfinite(trans).all().item<bool>() || !at::isfinite(s.rest).all().item<bool>())
    throw std::invalid_argument("invalid BONES SOMA names/rest/parents/translation/fps");
  for(int j=0;j<22;++j) {
    auto it=std::find(s.names.begin(),s.names.end(),source_names[j]);
    if(it==s.names.end()) throw std::invalid_argument("BONES SOMA joint missing: "+source_names[j]);
    s.source[j]=int(it-s.names.begin());
  }
  for(int64_t j=1;j<s.count;++j)
    if(parents[j].item<int64_t>()<0 || parents[j].item<int64_t>()>=j)
      throw std::invalid_argument("BONES SOMA parents must precede their children");
  s.rotations.resize(s.frames*s.count); s.positions.resize(s.frames*s.count);
  const auto *ps=parents.data_ptr<int64_t>();
  for(int64_t t=0;t<s.frames;++t) {
    const int64_t base=t*s.count;
    s.rotations[base]=rotation_matrix(vector_at(poses,base));
    // SOMA prepared transl is already the Hips position: do not add rest[0].
    s.positions[base]=vector_at(trans,t);
    for(int64_t j=1;j<s.count;++j) {
      s.rotations[base+j]=numpy_matmul(s.rotations[base+ps[j]],rotation_matrix(vector_at(poses,base+j)));
      s.positions[base+j]=s.positions[base+ps[j]]+
        numpy_matvec(s.rotations[base+ps[j]],vector_at(s.rest,j)-vector_at(s.rest,ps[j]));
    }
  }
  return s;
}
// Differentiable Rodrigues with exactly the reference's clamp and operation order.
at::Tensor rotvec_to_matrix(const at::Tensor &v) {
  auto angle=at::linalg_vector_norm(v,2,{-1},true).clamp_min(1e-12);
  auto k=v/angle;
  // Preserve Python's shared UnbindBackward node. Three separate selects give
  // different gradient accumulation ordering, amplified by 200 LBFGS steps.
  auto components=k.unbind(-1);
  auto x=components[0], y=components[1], z=components[2], zero=at::zeros_like(x);
  auto shape=v.sizes().vec(); shape.pop_back(); shape.push_back(3); shape.push_back(3);
  auto km=at::stack({zero,-z,y,z,zero,-x,-y,x,zero},-1).reshape(shape);
  auto sn=at::sin(angle).unsqueeze(-1), cs=at::cos(angle).unsqueeze(-1);
  // Explicit sequencing also preserves autograd node creation order; C++
  // operand evaluation order alone does not reproduce Python's left-to-right.
  auto first=at::eye(3,v.options())+sn*km;
  auto factor=(1-cs)*km;
  auto second=at::matmul(factor,km);
  return first+second;
}
at::Tensor body_joints(const at::Tensor &aa,const at::Tensor &trans,const at::Tensor &rest) {
  auto rot=rotvec_to_matrix(aa);
  // rot[:, j] includes a full SliceBackward before SelectBackward in Python.
  std::vector<at::Tensor> g{rot.slice(0,0,rot.size(0)).select(1,0)}, p{rest[0]+trans};
  for(int j=1;j<22;++j) {
    int q=parent[j];
    g.push_back(at::matmul(g[q],rot.slice(0,0,rot.size(0)).select(1,j)));
    p.push_back(p[q]+at::matmul(g[q],(rest[j]-rest[q]).unsqueeze(-1)).select(-1,0));
  }
  return at::stack(p,1);
}
std::vector<double> values(at::Tensor t) {
  t=t.detach().to(at::kCPU).to(at::kDouble).contiguous();
  return {t.data_ptr<double>(),t.data_ptr<double>()+t.numel()};
}
Json percentiles(const std::vector<double> &v,std::initializer_list<double> ps,
                 double scale=1.,int decimals=1) {
  Json a=Json::array();
  for(auto p:ps) a.push_back(decimal_round(scale*percentile(v,p),decimals));
  return a;
}
struct Skeleton {
  at::Tensor betas,rest_j;
  std::array<M3,22> offsets;
  std::array<V3,17> marker;
  Json limb_report;
};
Skeleton fit_skeleton(const Soma &s,const ConversionSmplxModel &model) {
  Skeleton out;
  std::vector<double> lengths;
  for(auto [a,b]:limbs)
    lengths.push_back((vector_at(s.rest,s.source[a])-vector_at(s.rest,s.source[b])).norm());
  auto target=at::tensor(lengths,at::kFloat);
  out.betas=model.fit_betas(target,limbs);
  at::NoGradGuard guard;
  auto after=model.limb_lengths(out.betas,limbs).reshape({-1});
  out.limb_report=Json::object();
  for(size_t k=0;k<limbs.size();++k) {
    auto [a,b]=limbs[k];
    out.limb_report[source_names[a]+"-"+source_names[b]]={
      {"soma_m",decimal_round(target[k].item<double>(),4)},
      {"smplx_m",decimal_round(after[k].item<double>(),4)}};
  }
  auto rest_float=model.forward(out.betas,at::zeros({1,55,3},at::kFloat)).joints
                    .index({0,Slice(0,22)}).contiguous();
  out.rest_j=rest_float.to(at::kDouble);
  for(auto &o:out.offsets) o=M3::Identity();
  for(auto [a,b]:bone_children) {
    // NumPy subtracts the shaped SMPL-X rest positions before promoting the
    // float32 bone direction to the SOMA rest positions' float64 dtype.
    auto bone=(rest_float[b]-rest_float[a]).contiguous();
    const auto *v=bone.data_ptr<float>();
    out.offsets[a]=min_rotation_float32(Eigen::Vector3f(v[0],v[1],v[2]),
       vector_at(s.rest,s.source[b])-vector_at(s.rest,s.source[a]));
  }
  auto aa=at::zeros({1,55,3},at::kDouble);
  put_vector(aa,0,matrix_rotvec(out.offsets[0]));
  for(int j=1;j<22;++j)
    put_vector(aa,j,matrix_rotvec(numpy_matmul(out.offsets[parent[j]],out.offsets[j],true)));
  auto jt=model.forward(out.betas,aa.to(at::kFloat)).joints
                  .index({0,Slice(0,22)}).to(at::kDouble).contiguous();
  V3 delta=V3::Zero();
  for(auto j:position_indices) delta+=vector_at(s.rest,s.source[j])-vector_at(jt,j);
  delta/=double(position_indices.size());
  for(size_t k=0;k<position_indices.size();++k) {
    auto j=position_indices[k];
    out.marker[k]=vector_at(jt,j)+delta-vector_at(s.rest,s.source[j]);
  }
  return out;
}
Json converter_metadata(const BonesOptions &o,const Skeleton &s) {
  Json marker=Json::object();
  for(size_t k=0;k<position_indices.size();++k) {
    Json v=Json::array(); for(int d=0;d<3;++d) v.push_back(decimal_round(1e3*s.marker[k][d],1));
    marker[joint_names[position_indices[k]]]=v;
  }
  return {{"tool","convert_bones_seed_to_smplx"},
    {"body_model","SMPL-X neutral (smplx/SMPLX_NEUTRAL.npz)"},{"num_betas",16},
    {"source","bones_seed_soma npz"},{"ground_offset_m",o.ground_offset},
    {"pose_fit",{{"iters",o.fit_iters},{"prior",o.prior},{"smooth",o.smooth}}},
    {"rest_marker_offset_mm",marker}};
}
Json convert_move(const Soma &s,const Skeleton &sk,const ConversionSmplxModel &model,
                  const BonesOptions &o,const at::Device &device,const Json &metadata,
                  const std::filesystem::path &output) {
  const int64_t T=s.frames, P=position_indices.size();
  const auto C=coordinate_rotation();
  auto aa0=at::empty({T,22,3},at::kDouble), target=at::empty({T,P,3},at::kDouble),
       p_soma=at::empty({T,P,3},at::kDouble);
  std::vector<double> soma_low; soma_low.reserve(T);
  for(int64_t t=0;t<T;++t) {
    std::array<M3,22> gx;
    for(int j=0;j<22;++j) gx[j]=numpy_matmul(s.rotations[t*s.count+s.source[j]],sk.offsets[j]);
    put_vector(aa0,t*22,matrix_rotvec(numpy_matmul(C,gx[0])));
    for(int j=1;j<22;++j)
      put_vector(aa0,t*22+j,matrix_rotvec(numpy_matmul(gx[parent[j]],gx[j],true)));
    for(int64_t k=0;k<P;++k) {
      auto sj=s.source[position_indices[k]];
      put_vector(p_soma,t*P+k,C*s.positions[t*s.count+sj]);
      put_vector(target,t*P+k,C*(s.positions[t*s.count+sj]+numpy_einsum_matvec(s.rotations[t*s.count+sj],sk.marker[k])));
    }
    double low=std::numeric_limits<double>::infinity();
    for(int64_t j=0;j<s.count;++j) low=std::min(low,s.positions[t*s.count+j][1]);
    soma_low.push_back(low);
  }
  auto opts=at::TensorOptions().dtype(at::kDouble).device(device);
  auto rj=sk.rest_j.to(device), tgt=target.to(device), aa0_t=aa0.to(device);
  auto xi=at::tensor(position_indices,at::TensorOptions().dtype(at::kLong).device(device));
  at::Tensor tr0;
  {
    at::NoGradGuard guard;
    auto j0=body_joints(aa0_t,at::zeros({T,3},opts),rj);
    tr0=(tgt-j0.index_select(1,xi)).mean(1);
  }
  at::AutoGradMode enable_grad(true);
  auto aa=aa0_t.clone(), tr=tr0.clone();
  aa.set_requires_grad(true); tr.set_requires_grad(true);
  const auto start=std::chrono::steady_clock::now();
  if(o.fit_iters>0) {
    torch::optim::LBFGS opt({aa,tr},torch::optim::LBFGSOptions(1.)
      .max_iter(o.fit_iters).history_size(20).line_search_fn("strong_wolfe")
      .tolerance_grad(1e-9).tolerance_change(1e-12));
    opt.step([&]() {
      opt.zero_grad();
      auto j=body_joints(aa,tr,rj);
      auto selected=j.slice(0,0,T).index({Slice(),xi});
      auto position_loss=(selected-tgt).pow(2).sum(-1).mean();
      auto prior_loss=o.prior*(aa-aa0_t).pow(2).sum(-1).mean();
      auto loss=position_loss+prior_loss;
      if(T>2 && o.smooth>0) {
        auto next=j.slice(0,2);
        auto middle=2*j.slice(0,1,T-1);
        auto difference=next-middle;
        auto previous=j.slice(0,0,T-2);
        auto acc=difference+previous;
        loss=loss+o.smooth*acc.pow(2).sum(-1).mean();
      }
      torch::autograd::backward({loss}); return loss;
    });
  }
  double fit_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  auto aa_out=aa.detach().to(at::kCPU).to(at::kFloat),
       trans=tr.detach().to(at::kCPU).to(at::kFloat);
  auto joints=at::zeros({T,22,3},at::kFloat), low=at::zeros({T},at::kFloat);
  {
    at::NoGradGuard guard;
    for(int64_t first=0;first<T;first+=o.batch) {
      auto n=std::min<int64_t>(o.batch,T-first);
      auto pose=at::zeros({o.batch,55,3},at::kFloat);
      pose.index({Slice(0,n),Slice(0,22)}).copy_(aa_out.slice(0,first,first+n));
      auto out=model.forward(sk.betas,pose);
      auto tr_batch=trans.slice(0,first,first+n);
      joints.slice(0,first,first+n).copy_(out.joints.index({Slice(0,n),Slice(0,22)})+tr_batch.unsqueeze(1));
      low.slice(0,first,first+n).copy_(std::get<0>(out.vertices.slice(0,0,n).select(2,2).min(1))+tr_batch.select(1,2));
    }
  }
  trans.select(1,2).add_(o.ground_offset);
  joints.select(2,2).add_(o.ground_offset); low.add_(o.ground_offset);
  auto cpu_xi=xi.to(at::kCPU);
  auto shift=at::tensor({0.,0.,o.ground_offset},at::kDouble);
  auto em=at::linalg_vector_norm(joints.index_select(1,cpu_xi).to(at::kDouble)-target-shift,2,{-1});
  auto ej=at::linalg_vector_norm(joints.index_select(1,cpu_xi).to(at::kDouble)-p_soma-shift,2,{-1});
  auto dev=at::linalg_vector_norm(aa_out.to(at::kDouble)-aa0,2,{-1})*(180/std::acos(-1.));
  Json by_joint=Json::object();
  for(int64_t k=0;k<P;++k)
    by_joint[joint_names[position_indices[k]]]=decimal_round(1e3*em.select(1,k).mean().item<double>(),1);
  Json rec={{"frames",T},{"fps",s.fps},{"fit_s",decimal_round(fit_s,2)},
    {"motion_err_mean_mm",decimal_round(1e3*em.mean().item<double>(),2)},
    {"motion_err_p99_mm",decimal_round(1e3*percentile(values(em),99),2)},
    {"joint_err_mean_mm",decimal_round(1e3*ej.mean().item<double>(),2)},
    {"joint_err_p99_mm",decimal_round(1e3*percentile(values(ej),99),2)},
    {"motion_err_by_joint_mm",by_joint},
    {"rotation_change_from_transfer_deg_p50_p99",percentiles(values(dev),{50,99})},
    {"lowest_vertex_p1_p5_p50_mm",percentiles(values(low),{1,5,50},1e3)},
    {"lowest_soma_joint_p1_p50_mm",percentiles(soma_low,{1,50},1e3)}};
  auto poses=at::zeros({T,55,3},at::kFloat);
  poses.index({Slice(),Slice(0,22)}).copy_(aa_out);
  umr::Cache fields;
  auto add=[&](const std::string &k,const at::Tensor &v) { fields.emplace_back(k,umr::tensor_array(v)); };
  add("trans",trans); fields.emplace_back("gender",umr::unicode_scalar("neutral"));
  add("mocap_frame_rate",at::scalar_tensor(int64_t(std::nearbyint(s.fps)),at::kLong));
  add("betas",sk.betas.reshape({-1}).to(at::kFloat)); add("poses",poses);
  add("ground_offset_z",at::scalar_tensor(o.ground_offset,at::kDouble));
  add("root_orient",poses.select(1,0).contiguous());
  add("pose_body",poses.slice(1,1,22).reshape({T,63}).contiguous());
  add("fps",at::scalar_tensor(s.fps,at::kDouble));
  fields.emplace_back("output_up",umr::unicode_scalar("z"));
  add("frame_start",at::scalar_tensor(int64_t(0),at::kLong));
  fields.emplace_back("source_file",umr::unicode_scalar(s.source_file));
  fields.emplace_back("converter",umr::unicode_scalar(python_json(metadata)));
  std::filesystem::create_directories(output.parent_path());
  umr::publish_result_npz(output,fields,false);
  return rec;
}
} // namespace

Json convert_bones_seed_to_smplx(const BonesOptions &options) {
  BonesOptions o=options;
  if(!std::isfinite(o.ground_offset) || o.batch<=0 || o.fit_iters<0 ||
     !std::isfinite(o.prior) || !std::isfinite(o.smooth) ||
     o.shard_count<=0 || o.shard_index<0 || o.shard_index>=o.shard_count)
    throw std::invalid_argument("invalid BONES ground offset, batch, fit or shard options");
  auto r=roots();
  if(o.soma_dir.empty()) o.soma_dir=r.datasets/"bones_seed_soma";
  if(o.out_dir.empty()) o.out_dir=r.datasets/"bones_seed_smplx";
  if(o.body_models.empty()) o.body_models=r.body_models;
  std::sort(o.moves.begin(),o.moves.end());
  o.moves.erase(std::unique(o.moves.begin(),o.moves.end()),o.moves.end());
  std::vector<std::string> moves;
  for(size_t k=o.shard_index;k<o.moves.size();k+=o.shard_count) moves.push_back(o.moves[k]);
  if(moves.empty()) throw std::invalid_argument("BONES conversion requires at least one move in this shard");
  at::set_num_threads(1);
  const std::string requested=o.device.empty() ? (torch::cuda::is_available()?"cuda":"cpu") : o.device;
  at::Device device(requested);
  if(!device.is_cpu() && !device.is_cuda())
    throw std::invalid_argument("BONES pose fit device must be cpu or cuda[:index]");
  ConversionSmplxModel model(o.body_models,16);
  auto first=soma_globals(o.soma_dir/(moves.front()+".npz"));
  auto skeleton=fit_skeleton(first,model);
  auto converter=converter_metadata(o,skeleton);
  std::filesystem::create_directories(o.out_dir);
  Json recs=Json::object();
  auto start=std::chrono::steady_clock::now();
  for(size_t k=0;k<moves.size();++k) {
    auto soma=k==0 ? std::move(first) : soma_globals(o.soma_dir/(moves[k]+".npz"));
    recs[moves[k]]=convert_move(soma,skeleton,model,o,device,converter,o.out_dir/(moves[k]+".npz"));
    if((k+1)%100==0 || k+1==moves.size())
      std::cout << k+1 << "/" << moves.size() << " moves, "
                << std::nearbyint(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count())
                << " s" << std::endl;
  }
  Json summary={{"converter",converter},{"betas",values(skeleton.betas)},
                {"limb_fit",skeleton.limb_report},{"moves",recs}};
  auto name=o.shard_count==1 ? "conversion_summary.json" :
            "conversion_summary_"+std::to_string(o.shard_index)+".json";
  std::ofstream file(o.out_dir/name);
  if(!file) throw std::runtime_error("cannot write BONES conversion summary");
  file << summary.dump(1);
  file.close(); if(!file) throw std::runtime_error("failed writing BONES conversion summary");
  std::vector<double> em,ej;
  for(const auto &rec:recs) {
    em.push_back(rec["motion_err_mean_mm"].get<double>());
    ej.push_back(rec["joint_err_mean_mm"].get<double>());
  }
  std::cout << "motion error median " << decimal_round(percentile(em,50),1)
            << " mm (worst move " << *std::max_element(em.begin(),em.end())
            << "); joint error median " << decimal_round(percentile(ej,50),1)
            << " mm (worst " << *std::max_element(ej.begin(),ej.end()) << ")" << std::endl;
  return summary;
}

int bones_main(int argc, char **argv) {
  BonesOptions options;
  std::filesystem::path split;
  try {
    auto integer=[](const std::string &s, const std::string &key) {
      size_t used=0;
      int value=std::stoi(s,&used);
      if(used!=s.size()) throw std::invalid_argument("invalid integer for "+key+": "+s);
      return value;
    };
    auto number=[](const std::string &s, const std::string &key) {
      size_t used=0;
      double value=std::stod(s,&used);
      if(used!=s.size() || !std::isfinite(value))
        throw std::invalid_argument("invalid finite number for "+key+": "+s);
      return value;
    };
    bool ground_given=false;
    for(int i=1;i<argc;++i) {
      std::string key=argv[i], value;
      const auto eq=key.find('=');
      const bool inline_value=eq!=std::string::npos;
      if(inline_value) { value=key.substr(eq+1); key.resize(eq); }
      if(key=="--help" || key=="-h") {
        if(inline_value) throw std::invalid_argument(key+" takes no value");
        std::cout << "Convert BONES-SEED SOMA moves to SMPL-X AMASS NPZ.\n"
          "Usage: bones-seed-to-smplx --ground-offset METRES "
          "[--moves [MOVE ...]] [--split NAME_OR_JSON]\n"
          "  --soma-dir PATH     Prepared bones_seed_soma NPZ directory\n"
          "  --out-dir PATH      Output bones_seed_smplx directory\n"
          "  --body-models PATH  Model root containing smplx/SMPLX_NEUTRAL.npz\n"
          "  --ground-offset M   Required dataset-wide translation offset\n"
          "  --moves [MOVE ...]  Moves, combined with the split's clips\n"
          "  --split NAME_OR_JSON  Bare name in EMR_CONFIG_DIR[/benchmarks]\n"
          "  --shard I/N         Sorted unique moves, every N-th from I (0/1)\n"
          "  --batch N           Mesh evaluation batch size (512)\n"
          "  --fit-iters N       Pose LBFGS iterations; 0 disables fit (200)\n"
          "  --prior WEIGHT      Rotation prior weight (0.0001)\n"
          "  --smooth WEIGHT     Joint acceleration weight (1.0)\n"
          "  --device DEVICE     cpu or cuda[:index]; defaults to CUDA if available\n";
        return 0;
      }
      if(key=="--moves") {
        // argparse's store action replaces a previous --moves occurrence.
        options.moves.clear();
        if(inline_value) {
          if(value.empty()) throw std::invalid_argument("empty move name");
          options.moves.push_back(value);
        }
        while(i+1<argc && !std::string(argv[i+1]).starts_with('-')) {
          std::string move=argv[++i];
          if(move.empty()) throw std::invalid_argument("empty move name");
          options.moves.push_back(move);
        }
        continue;
      }
      if(key!="--soma-dir" && key!="--out-dir" && key!="--body-models" &&
         key!="--split" && key!="--ground-offset" && key!="--shard" &&
         key!="--batch" && key!="--fit-iters" && key!="--prior" &&
         key!="--smooth" && key!="--device")
        throw std::invalid_argument("unrecognized argument: "+key);
      if(!inline_value) {
        if(i+1>=argc || std::string(argv[i+1]).starts_with("--") ||
           std::string(argv[i+1])=="-h")
          throw std::invalid_argument("missing value for "+key);
        value=argv[++i];
      }
      if(value.empty()) throw std::invalid_argument("empty value for "+key);
      if(key=="--soma-dir") options.soma_dir=value;
      else if(key=="--out-dir") options.out_dir=value;
      else if(key=="--body-models") options.body_models=value;
      else if(key=="--split") split=value;
      else if(key=="--ground-offset") {
        options.ground_offset=number(value,key); ground_given=true;
      } else if(key=="--batch") options.batch=integer(value,key);
      else if(key=="--fit-iters") options.fit_iters=integer(value,key);
      else if(key=="--prior") options.prior=number(value,key);
      else if(key=="--smooth") options.smooth=number(value,key);
      else if(key=="--device") {
        at::Device device(value);
        if(!device.is_cpu() && !device.is_cuda())
          throw std::invalid_argument("--device must be cpu or cuda[:index]");
        options.device=value;
      } else if(key=="--shard") {
        auto slash=value.find('/');
        if(slash==std::string::npos || value.find('/',slash+1)!=std::string::npos)
          throw std::invalid_argument("--shard must be I/N");
        options.shard_index=integer(value.substr(0,slash),key);
        options.shard_count=integer(value.substr(slash+1),key);
      }
    }
    if(!ground_given) throw std::invalid_argument("--ground-offset is required");
    if(options.batch<=0) throw std::invalid_argument("--batch must be positive");
    if(options.fit_iters<0) throw std::invalid_argument("--fit-iters must be nonnegative");
    if(options.shard_count<=0 || options.shard_index<0 || options.shard_index>=options.shard_count)
      throw std::invalid_argument("--shard requires 0 <= I < N and N > 0");
    if(!split.empty()) {
      if(!split.has_extension()) {
        auto r=roots();
        auto config=r.repository/"configs/emr";
        if(const char *env=std::getenv("EMR_CONFIG_DIR");env && *env) {
          config=env;
          if(config.is_relative()) config=r.repository/config;
        }
        auto basename=split.string()+".json";
        auto direct=config/basename;
        auto nested=config/"benchmarks"/basename;
        split=std::filesystem::is_regular_file(nested) ? nested : direct;
      }
      std::ifstream input(split);
      if(!input) throw std::invalid_argument("cannot read split: "+split.string());
      auto document=Json::parse(input);
      const auto &clips=document.at("clips");
      if(!clips.is_array()) throw std::invalid_argument("split clips must be an array");
      for(const auto &clip:clips) {
        auto name=clip.get<std::string>();
        if(name.empty()) throw std::invalid_argument("split has an empty move name");
        options.moves.push_back(name);
      }
    }
    if(options.moves.empty()) throw std::invalid_argument("give --split or --moves");
    // Detect an empty shard before constructing the model or creating outputs.
    auto unique=options.moves;
    std::sort(unique.begin(),unique.end());
    unique.erase(std::unique(unique.begin(),unique.end()),unique.end());
    if(size_t(options.shard_index)>=unique.size())
      throw std::invalid_argument("no moves selected by --shard");
  } catch(const std::exception &e) {
    std::cerr << "bones-seed-to-smplx: " << e.what() << '\n';
    return 2;
  }
  try {
    convert_bones_seed_to_smplx(options);
    return 0;
  } catch(const std::exception &e) {
    std::cerr << "bones-seed-to-smplx: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
