#include "soma_model.hpp"
#include "roots.hpp"
#include "umr/smplx.hpp"
#include "umr/soma_rig.hpp"
#include "umr/soma_skeleton.hpp"
#include "umr/soma_skinning.hpp"
#include "common/runtime_library.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
namespace fs = std::filesystem;
namespace htmr::emr::data {
using at::indexing::Slice;
using at::indexing::Ellipsis;
namespace fs=std::filesystem;
namespace {
std::vector<int64_t> integers(at::Tensor t) {
 t=t.to(at::kCPU,at::kLong).contiguous();
 return {t.data_ptr<int64_t>(),t.data_ptr<int64_t>()+t.numel()};
}
at::Tensor ids(const std::vector<int64_t> &v) {
 return at::from_blob(const_cast<int64_t*>(v.data()),{int64_t(v.size())},at::kLong).clone();
}
at::Tensor dense_weights(const std::map<std::string,umr::Array> &a) {
 auto shape=integers(umr::array_tensor(a.at("skinning_weights_shape")));
 auto ptr=integers(umr::array_tensor(a.at("skinning_weights_indptr")));
 auto row=integers(umr::array_tensor(a.at("skinning_weights_indices")));
 auto data=umr::array_tensor(a.at("skinning_weights_data")).to(at::kFloat).contiguous();
 TORCH_CHECK(shape.size()==2 && ptr.size()==size_t(shape[1]+1) && ptr.front()==0 && ptr.back()==data.numel() && row.size()==size_t(data.numel()),"Invalid SOMA skin weights");
 auto out=at::zeros({shape[1],shape[0]},at::kFloat).t();
 for(int64_t j=0;j<shape[1];++j) {
  TORCH_CHECK(ptr[j]<=ptr[j+1] && ptr[j]>=0 && ptr[j+1]<=data.numel(),"Invalid SOMA CSC pointers");
  for(auto k=ptr[j];k<ptr[j+1];++k) {
   TORCH_CHECK(row[k]>=0 && row[k]<shape[0],"Invalid SOMA CSC index");
   out.data_ptr<float>()[j*shape[0]+row[k]]+=data.data_ptr<float>()[k];
  }
 }
 return out;
}
fs::path warp_cache() {
 if(auto p=std::getenv("UMR_WARP_CACHE");p&&*p)return p;
 if(auto p=std::getenv("EMR_CACHE_DIR");p&&*p)return fs::path(p)/"soma/warp";
 if(auto p=std::getenv("HOME");p&&*p)return fs::path(p)/".cache/emr/soma/warp";
 return fs::temp_directory_path()/"emr-soma-warp";
}
}
fs::path conversion_soma_assets(const fs::path &explicit_path) {
 if(!explicit_path.empty())return explicit_path;
 if(auto p=std::getenv("UMR_SOMA_ASSETS_PATH");p&&*p)return p;
 return roots().third_party/"SOMA-X/assets";
}
struct ConversionSomaModel::Impl {
 std::vector<std::string> names, scale_names;
 std::vector<int64_t> parents, full_parents, scale_ids;
 at::Tensor mean, basis, eigenvalues, bind_local, orient, rest, cached, scales;
 at::Tensor sparse_weights, sparse_indices;
 // Match SOMA-X Warp LBS: normalized top-eight influences, transform each
 // point first, then accumulate in descending-weight order without FMA.
 // Dense LBS changes float32 finite differences used by identity fitting.
 at::Tensor skin_vertices(at::Tensor world, at::Tensor shape) const {
  auto bone=at::matmul(world,skin->inverse()).contiguous();
  if(shape.dim()==2)shape=shape.unsqueeze(0);
  shape=shape.expand({bone.size(0),-1,-1}).contiguous();
  auto out=at::zeros_like(shape);
  const auto *b=bone.data_ptr<float>(), *v=shape.data_ptr<float>(), *w=sparse_weights.data_ptr<float>();
  const auto *ix=sparse_indices.data_ptr<int64_t>();auto *o=out.data_ptr<float>();
  for(int64_t t=0;t<bone.size(0);++t)for(int64_t n=0;n<shape.size(1);++n) {
   const auto *x=v+(t*shape.size(1)+n)*3;auto *y=o+(t*shape.size(1)+n)*3;
   for(int k=0;k<8;++k) {
    const auto *m=b+(t*78+ix[n*8+k])*16;
    for(int c=0;c<3;++c){float z=m[c*4]*x[0];z+=m[c*4+1]*x[1];z+=m[c*4+2]*x[2];z+=m[c*4+3];y[c]+=w[n*8+k]*z;}
   }
  }
  return out;
 }
 std::unique_ptr<umr::WarpAlignment> warp;
 std::unique_ptr<umr::SomaSkeletonTransfer> skeleton;
 std::unique_ptr<umr::SomaSkinning> skin;
 Impl(const fs::path &assets,bool low) {
  std::ifstream f(assets/"SOMA_procedural_transforms.json");
  if(!f)throw std::runtime_error("Missing SOMA public rig definition: "+assets.string());
  auto definition=nlohmann::json::parse(f);
  auto all=definition.at("public_rig_derivation").at("main_joint_names").get<std::vector<std::string>>();
  auto rig=umr::soma_public_rig(umr::read_soma_template_rig(assets/"SOMA_template_rig.usda","c_skin_mid"),all);
  std::map<std::string,umr::Array> a(rig.begin(),rig.end());
  auto arrays=umr::load_cache_fields(assets/"SOMA_neutral.npz",{"mean","shapedirs","eigenvalues","lod_mid_to_low","segment_eye_bags","segment_mouth_bag"});
  std::map<std::string,umr::Array> c(arrays.begin(),arrays.end());
  auto get=[&](const char *k){return umr::array_tensor(a.at(k));};
  auto bind=umr::soma_usd_matrix(a.at("bind_pose_world"));
  auto tpose=get("t_pose_world");
  bind_local=get("bind_pose_local");
  auto shape=get("bind_shape"), weights=dense_weights(a);
  auto exclude=at::cat({umr::array_tensor(c.at("segment_eye_bags")),umr::array_tensor(c.at("segment_mouth_bag"))}).to(at::kLong);
  mean=umr::array_tensor(c.at("mean")).to(at::kFloat);
  basis=umr::array_tensor(c.at("shapedirs")).to(at::kFloat);
  basis=basis.reshape({basis.size(0),-1,3});
  eigenvalues=umr::array_tensor(c.at("eigenvalues")).to(at::kFloat);
  if(low) {
   auto lod=umr::array_tensor(c.at("lod_mid_to_low")).to(at::kLong);
   auto inverse=at::full({shape.size(0)},-1,lod.options());
   inverse.index_put_({lod},at::arange(lod.numel(),lod.options()));
   auto mapped=inverse.index({exclude});exclude=mapped.index({mapped>=0});
   shape=shape.index({lod});weights=weights.index({lod});
   mean=mean.index({lod});basis=basis.index({Slice(),lod,Slice()});
  }
  mean=mean.contiguous().flatten();basis=basis.reshape({basis.size(0),-1}).contiguous();
  full_parents=integers(get("joint_parent_ids"));
  TORCH_CHECK(all.size()==78 && full_parents.size()==78,"Expected SOMA78 public rig");
  names.assign(all.begin()+1,all.end());
  for(size_t j=1;j<all.size();++j)parents.push_back(full_parents[j]-1);
  const std::set<std::string> body{"LeftArm","LeftForeArm","LeftHand","RightArm","RightForeArm","RightHand","LeftShin","RightShin"};
  for(size_t j=0;j<all.size();++j) {
   bool finger=false;
   for(const auto *side:{"Left","Right"})for(const auto *digit:{"Thumb","Index","Middle","Ring","Pinky"})
    finger|=all[j].starts_with(std::string(side)+"Hand"+digit);
   if(body.contains(all[j])||finger){scale_ids.push_back(j);scale_names.push_back(all[j]);}
  }
  for(const auto *name:{"LeftFoot","RightFoot","LeftToeBase","RightToeBase"}){
   auto it=std::find(all.begin(),all.end(),name);TORCH_CHECK(it!=all.end(),"Missing SOMA foot joint");
   scale_ids.push_back(it-all.begin());scale_names.emplace_back(name);
  }
  TORCH_CHECK(scale_names.size()==60,"Invalid SOMA scale layout");
  orient=tpose.index({Ellipsis,Slice(0,3),Slice(0,3)}).to(at::kFloat);
  fs::path bundle,sources;
  if(auto p=std::getenv("UMR_WARP_ROOT");p&&*p)bundle=p;
  if(auto p=std::getenv("UMR_WARP_SOURCES");p&&*p)sources=p;
  else sources=htmr::runtime::library("warp-kernel/alignment.cpp").parent_path();
  warp=std::make_unique<umr::WarpAlignment>(bundle,sources,warp_cache(),at::kCPU);
  skeleton=std::make_unique<umr::SomaSkeletonTransfer>(get("joint_parent_ids"),bind,shape,weights,exclude,*warp);
  skin=std::make_unique<umr::SomaSkinning>(full_parents,weights,bind,shape,tpose);
  auto top=at::topk(at::where(weights>1e-12,weights,at::zeros_like(weights)),8,1,true,true);
  auto w=std::get<0>(top);auto sum=w.sum(1,true);
  sparse_weights=at::where(sum>0,w/sum.clamp_min(1e-20),at::zeros_like(w)).contiguous();
  sparse_indices=std::get<1>(top).contiguous();
 }
};
ConversionSomaModel::ConversionSomaModel(const fs::path &assets,bool low):p_(std::make_unique<Impl>(conversion_soma_assets(assets),low)){}
ConversionSomaModel::~ConversionSomaModel()=default;
const std::vector<std::string>&ConversionSomaModel::names()const{return p_->names;}
const std::vector<int64_t>&ConversionSomaModel::parents()const{return p_->parents;}
const std::vector<std::string>&ConversionSomaModel::scale_names()const{return p_->scale_names;}
int ConversionSomaModel::num_identity_coeffs()const{return p_->eigenvalues.numel();}
at::Tensor ConversionSomaModel::joint_orient()const{return p_->orient;}
void ConversionSomaModel::prepare(at::Tensor identity,at::Tensor scales) {
 at::NoGradGuard no_grad;
 identity=identity.to(at::kCPU,at::kFloat);scales=scales.to(at::kCPU,at::kFloat);
 TORCH_CHECK(identity.dim()==2 && identity.size(1)==num_identity_coeffs(),"Invalid SOMA identity coefficients");
 TORCH_CHECK(scales.dim()==2 && scales.size(1)==60 && scales.size(0)==identity.size(0),"Invalid SOMA scales");
 auto &p=*p_;
 auto weighted=identity*at::sqrt(p.eigenvalues);
 p.rest=(p.mean.unsqueeze(0)+at::matmul(weighted,p.basis)).reshape({identity.size(0),-1,3})*.01;
 p.cached=p.skeleton->fit(p.rest);
 p.skin->rebind(p.cached,p.rest);
 auto world=p.skin->fk(p.bind_local.index({Ellipsis,Slice(0,3),Slice(0,3)}),
   p.bind_local.index({1,Slice(0,3),3}),at::zeros({3},p.rest.options()),true);
 p.rest=p.skin_vertices(world,p.rest);
 auto eye=at::eye(4,world.options()).view({1,1,4,4});
 auto mask=at::zeros({1,world.size(1),1,1},world.options());mask.index_put_({Slice(),0},1.);
 p.cached=world*(1-mask)+eye*mask;
 p.skin->rebind(p.cached,p.rest);p.scales=scales.clone();
}
SomaPoseOutput ConversionSomaModel::pose(at::Tensor local,at::Tensor translation,bool vertices)const {
 at::NoGradGuard no_grad;auto &p=*p_;
 TORCH_CHECK(p.cached.defined(),"prepare SOMA identity before pose");
 local=local.to(at::kCPU,at::kFloat);translation=translation.to(at::kCPU,at::kFloat);
 TORCH_CHECK(local.dim()==4 && local.size(1)==77 && local.size(2)==3 && local.size(3)==3,"Expected SOMA rotations [T,77,3,3]");
 auto batch=local.size(0);auto bind=p.cached,shape=p.rest;
 if(bind.size(0)==1 && batch>1){bind=bind.expand({batch,-1,-1,-1});shape=shape.expand({batch,-1,-1});}
 p.skin->rebind(bind,shape);
 auto full=at::cat({at::eye(3,local.options()).view({1,1,3,3}).repeat({batch,1,1,1}),local},1);
 auto scales=p.scales;
 if(scales.size(0)==1 && batch>1)scales=scales.expand({batch,-1});
 auto all=at::ones({scales.size(0),78},scales.options());all.index_put_({Slice(),ids(p.scale_ids)},scales);
 auto translations=p.skin->local_translations()*all.unsqueeze(-1);
 auto world=p.skin->fk(full,translation,{},false,translations);
 return {world.index({Ellipsis,Slice(0,3),3}).slice(1,1),vertices?p.skin_vertices(world,shape):at::Tensor{}};
}
} // namespace htmr::emr::data
