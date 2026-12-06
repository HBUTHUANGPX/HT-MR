#include "soma_conversion.hpp"
#include "soma_bvh.hpp"
#include "smplx_fit.hpp"
#include "umr/numerics.hpp"
#include "umr/unicode.hpp"
#include <ATen/core/grad_mode.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
extern "C" void scipy_dgelsd_64_(const int64_t*,const int64_t*,const int64_t*,double*,const int64_t*,double*,const int64_t*,double*,const double*,int64_t*,double*,const int64_t*,int64_t*,int64_t*);
namespace htmr::emr::data {
namespace {
using M = Eigen::Matrix<double,3,3,Eigen::RowMajor>;
int64_t find_name(const std::vector<std::string>& names,const std::string& name) {
  auto i=std::find(names.begin(),names.end(),name);
  if(i==names.end())throw std::invalid_argument("missing SOMA joint/scale: "+name);
  return i-names.begin();
}
at::Tensor eye_pose(int64_t n=1) {return at::eye(3,at::kFloat).reshape({1,1,3,3}).repeat({n,77,1,1});}
Eigen::Vector3d point(const at::Tensor& t,int64_t j) {
  const auto *p=t.data_ptr<double>()+3*j;return {p[0],p[1],p[2]};
}
M multiply(const M&a,const M&b,bool transpose=false) {
  umr::MatrixView av{a.data(),3,3,3,1},bv{b.data(),3,3,3,1};
  auto v=umr::matmul(transpose?av.transpose():av,bv);return Eigen::Map<M>(v.data());
}
double sum(const double* a,int64_t n) {
  if(n<8){double s=-0.;for(int64_t i=0;i<n;++i)s+=a[i];return s;}
  if(n<=128){double r[8];std::copy(a,a+8,r);int64_t i=8;for(;i<n-n%8;i+=8)for(int k=0;k<8;++k)r[k]+=a[i+k];
    double s=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));for(;i<n;++i)s+=a[i];return s;}
  auto half=n/2;half-=half%8;return sum(a,half)+sum(a+half,n-half);
}
double squared(at::Tensor t) {t=t.square().contiguous();return sum(t.data_ptr<double>(),t.numel());}
at::Tensor least_squares(at::Tensor jac,at::Tensor rhs) {
  int64_t m=jac.size(0),n=jac.size(1),one=1,lda=m,ldb=std::max(m,n),rank=0,info=0,lwork=-1;
  auto a=jac.t().contiguous();auto b=at::zeros({ldb},at::kDouble);b.slice(0,0,m).copy_(rhs);
  std::vector<double> s(std::min(m,n));auto mn=std::min(m,n);
  std::vector<int64_t> iw(std::max<int64_t>(1,mn*(14+3*int(std::ceil(std::log2(std::max<int64_t>(1,mn)))))));
  double rcond=std::numeric_limits<double>::epsilon()*std::max(m,n),query=0;
  scipy_dgelsd_64_(&m,&n,&one,a.data_ptr<double>(),&lda,b.data_ptr<double>(),&ldb,s.data(),&rcond,&rank,&query,&lwork,iw.data(),&info);
  if(info)throw std::runtime_error("SOMA fit least-squares workspace failure");
  lwork=std::max<int64_t>(1,int64_t(query));std::vector<double> work(lwork);
  scipy_dgelsd_64_(&m,&n,&one,a.data_ptr<double>(),&lda,b.data_ptr<double>(),&ldb,s.data(),&rcond,&rank,work.data(),&lwork,iw.data(),&info);
  if(info)throw std::runtime_error("SOMA fit least-squares failure");return b.slice(0,0,n).clone();
}
}
SomaConversionRig style_soma_rig() {
  SomaConversionRig r;
  r.rot_source={{"Hips","Hips"},{"Spine1","Chest"},{"Spine2","Chest2"},{"Chest","Chest4"},{"Neck1","Neck"},{"Head","Head"}};
  r.bone_child={{"Spine1",{"Spine2","Chest2"}},{"Spine2",{"Chest","Chest4"}},{"Chest",{"Neck1","Neck"}},{"Neck1",{"Head","Head"}}};
  for(std::string s:{"Left","Right"}) {
    for(auto [a,b]:std::vector<std::pair<std::string,std::string>>{{"Shoulder","Collar"},{"Arm","Shoulder"},{"ForeArm","Elbow"},{"Hand","Wrist"},{"Leg","Hip"},{"Shin","Knee"},{"Foot","Ankle"},{"ToeBase","Toe"}})r.rot_source[s+a]=s+b;
    for(auto [a,b,c]:std::vector<std::tuple<std::string,std::string,std::string>>{{"Shoulder","Arm","Shoulder"},{"Arm","ForeArm","Elbow"},{"ForeArm","Hand","Wrist"},{"Leg","Shin","Knee"},{"Shin","Foot","Ankle"},{"Foot","ToeBase","Toe"}})r.bone_child[s+a]={s+b,s+c};
    for(auto [child,parent,a,b]:std::vector<std::tuple<std::string,std::string,std::string,std::string>>{{"Shin","Leg","Hip","Knee"},{"Foot","Shin","Knee","Ankle"},{"ForeArm","Arm","Shoulder","Elbow"},{"Hand","ForeArm","Elbow","Wrist"}})r.scaled[s+child]={s+parent,s+a,s+b};
  }return r;
}
SomaConversionBody::SomaConversionBody(const SomaRest& rb,const std::string& foot,const SomaConversionRig& r,const std::filesystem::path& assets)
 :rig(r),assets_(conversion_soma_assets(assets)),model_(assets_,true),rest_bvh_(rb),foot_offset_(foot) {
  if(foot!="flat" && foot!="bone")throw std::invalid_argument("foot offset must be flat or bone");
  names=model_.names();parents=model_.parents();auto sk=kimodo_skeleton();
  if(names!=sk.names || parents!=sk.parents)throw std::runtime_error("SOMA public rig does not match Kimodo SOMA77");
  n_id=model_.num_identity_coeffs();scale_names_=model_.scale_names();identity=at::zeros({1,n_id},at::kFloat);scale=at::ones({1,int64_t(scale_names_.size())},at::kFloat);
  prepare();auto neutral=rest();scale_report=nlohmann::ordered_json::object();
  for(auto &[child,v]:rig.scaled){auto &[parent,a,b]=v; Eigen::Vector3d sd=point(neutral,idx(child))-point(neutral,idx(parent));Eigen::Vector3d bd=rb.at(b)-rb.at(a);
    double sl=umr::norm3(sd.data()),bl=umr::norm3(bd.data());if(!(sl>0))throw std::invalid_argument("zero SOMA bone length: "+child);
    scale[0][find_name(scale_names_,child)]=float(bl/sl);scale_report[parent+"-"+child]={{"bvh_m",decimal_round(bl,4)},{"soma_neutral_m",decimal_round(sl,4)},{"scale",decimal_round(bl/sl,4)}};
  }
  prepare();rest_joints=rest();set_offsets();orient=model_.joint_orient();set_rest_ground();
}
int64_t SomaConversionBody::idx(const std::string& n)const{return find_name(names,n);}
void SomaConversionBody::prepare(){at::NoGradGuard g;model_.prepare(identity.clone(),scale.clone());}
at::Tensor SomaConversionBody::rest()const {return pose(eye_pose(),at::zeros({1,3},at::kFloat),false).joints[0].contiguous();}
SomaPoseOutput SomaConversionBody::pose(at::Tensor local,at::Tensor tr,bool vertices)const {
  at::NoGradGuard g;auto out=model_.pose(local.to(at::kFloat),tr.to(at::kFloat),vertices);
  return {out.joints.to(at::kDouble),vertices?out.vertices.to(at::kDouble):at::Tensor{}};
}
void SomaConversionBody::set_offsets() {
  offsets=at::eye(3,at::kDouble).repeat({77,1,1});
  for(auto &[j,child]:rig.bone_child){if(foot_offset_=="flat"&&(j=="LeftFoot"||j=="RightFoot"))continue;
    Eigen::Vector3d a=point(rest_joints,idx(child.first))-point(rest_joints,idx(j));Eigen::Vector3d b=rest_bvh_.at(child.second)-rest_bvh_.at(rig.rot_source.at(j));
    M m=min_rotation(a,b);std::copy(m.data(),m.data()+9,offsets.data_ptr<double>()+9*idx(j));}
}
void SomaConversionBody::set_rest_ground(){ConversionSomaModel mid(assets_,false);mid.prepare(identity.clone(),scale.clone());auto out=mid.pose(eye_pose(),at::zeros({1,3},at::kFloat));rest_ground_y=out.vertices.select(2,1).min().item<double>();}
at::Tensor transfer(const BvhMotion& m,const std::vector<int64_t>& keep,const SomaConversionBody& b) {
  auto out=at::empty({int64_t(keep.size()),77,3,3},at::kDouble);std::vector<int64_t> src(77,-1);std::vector<M> pre(77,M::Identity());
  for(int j=0;j<77;++j)if(auto it=b.rig.rot_source.find(b.names.at(j));it!=b.rig.rot_source.end()){src[j]=m.index(it->second);if(b.rig.pre.contains(it->second))pre[j]=b.rig.pre.at(it->second);}
  for(size_t f=0;f<keep.size();++f){if(keep[f]<0 || size_t(keep[f])>=m.num_frames())throw std::out_of_range("SOMA transfer frame");std::vector<M> glob(77);
    for(int j=0;j<77;++j){auto p=b.parents.at(j);if(p>=j)throw std::invalid_argument("SOMA parents must precede children");
      if(src[j]>=0){M off=Eigen::Map<const M>(b.offsets.data_ptr<double>()+9*j);glob[j]=multiply(multiply(M(m.rot.at(keep[f]*m.names.size()+src[j])),pre[j]),off);}
      else glob[j]=p<0?M::Identity():glob[p];M loc=p<0?glob[j]:multiply(glob[p],glob[j],true);std::copy(loc.data(),loc.data()+9,out.data_ptr<double>()+(f*77+j)*9);}
  }return out;
}
at::Tensor soma_rotvec(at::Tensor local){local=local.to(at::kDouble).contiguous();if(local.dim()!=4||local.size(1)!=77||local.size(2)!=3||local.size(3)!=3)throw std::invalid_argument("expected SOMA local [T,77,3,3]");
  auto out=at::empty({local.size(0),77,3},at::kFloat);for(int64_t j=0;j<local.size(0)*77;++j){auto v=matrix_rotvec(Eigen::Map<const M>(local.data_ptr<double>()+9*j));for(int k=0;k<3;++k)out.data_ptr<float>()[3*j+k]=float(v[k]);}return out;}
void save_soma_npz(const std::filesystem::path& path,const SomaConversionBody& b,at::Tensor poses,at::Tensor tr,const umr::Cache& extra){
  if(poses.dim()!=3||poses.size(1)!=77||poses.size(2)!=3||tr.dim()!=2||tr.size(0)!=poses.size(0)||tr.size(1)!=3)throw std::invalid_argument("invalid SOMA NPZ pose/translation shapes");
  auto flag=umr::make_array("|b1",{},false,{std::byte{0}});
  // NumPy 1.x treats allow_pickle as an array keyword in savez_compressed.
  // Preserve that source-environment field (scalar bool, false).
  umr::Cache arrays={{"allow_pickle",flag},{"poses",umr::tensor_array(poses.to(at::kFloat))},{"transl",umr::tensor_array(tr.to(at::kFloat))},{"joint_names",umr::unicode_strings(b.names)},{"identity_model_type",umr::unicode_scalar("soma")},{"identity_coeffs",umr::tensor_array(b.identity)},{"keep_root",flag},{"absolute_pose",flag},{"rotation_repr",umr::unicode_scalar("rotvec")},{"unit",umr::unicode_scalar("meters")},{"scale_params",umr::tensor_array(b.scale)},{"joint_orient",umr::tensor_array(b.orient.to(at::kFloat))}};
  for(auto& e:extra){auto i=std::find_if(arrays.begin(),arrays.end(),[&](auto& a){return a.first==e.first;});if(i==arrays.end())arrays.push_back(e);else *i=e;}
  if(!path.parent_path().empty())std::filesystem::create_directories(path.parent_path());umr::save_result_npz(path,arrays,true);
}
nlohmann::ordered_json SomaConversionBody::fit_to_motion(const std::vector<SomaFitSample>& samples,const SomaPairs& pairs,int nc,double reg,int rounds,std::pair<double,double> range) {
  at::NoGradGuard guard;
  if(samples.empty()||pairs.empty()||nc<0||nc>n_id||reg<0||!std::isfinite(reg)||rounds<0||!(range.first>0)||range.first>range.second)throw std::invalid_argument("invalid SOMA fit configuration");
  std::vector<int64_t> si,hs={idx("LeftLeg"),idx("RightLeg")},shoulders;
  std::vector<std::string> hip_b;auto weights=at::empty({1,int64_t(pairs.size()),1},at::kDouble);
  for(size_t k=0;k<pairs.size();++k){auto &[a,b,w]=pairs[k];if(w<0||!std::isfinite(w))throw std::invalid_argument("invalid SOMA fit weight");si.push_back(idx(a));weights.data_ptr<double>()[k]=std::sqrt(w);if(a=="LeftLeg"||a=="RightLeg")hip_b.push_back(b);}
  if(hip_b.empty())throw std::invalid_argument("SOMA fit pairs must include hip joints");
  for(std::string s:{"LeftArm","RightArm"})if(std::find(scale_names_.begin(),scale_names_.end(),s)!=scale_names_.end())shoulders.push_back(find_name(scale_names_,s));
  if(nc+shoulders.size()==0)throw std::invalid_argument("SOMA fit has no parameters");
  std::vector<at::Tensor> targets;int64_t nf=0;
  for(auto& sample:samples){if(!sample.motion||sample.keep.empty())throw std::invalid_argument("empty SOMA fit sample");const auto& m=*sample.motion;auto target=at::empty({int64_t(sample.keep.size()),int64_t(pairs.size()),3},at::kDouble);
    for(size_t f=0;f<sample.keep.size();++f){auto frame=sample.keep[f];if(frame<0||size_t(frame)>=m.num_frames())throw std::out_of_range("SOMA fit sample frame");Eigen::Vector3d hip=Eigen::Vector3d::Zero();
      for(auto& h:hip_b)hip+=m.pos.at(frame*m.names.size()+m.index(h));hip/=double(hip_b.size());
      for(size_t j=0;j<pairs.size();++j){Eigen::Vector3d p=m.pos.at(frame*m.names.size()+m.index(std::get<1>(pairs[j])))-hip;std::copy(p.data(),p.data()+3,target.data_ptr<double>()+(f*pairs.size()+j)*3);}}
    targets.push_back(target);nf+=sample.keep.size();
  }
  auto sit=at::tensor(si,at::kLong),hst=at::tensor(hs,at::kLong),sht=at::tensor(shoulders,at::kLong);double sole=0;
  auto apply=[&](at::Tensor x){identity[0].slice(0,0,nc).copy_(x.slice(0,0,nc).to(at::kFloat));if(!shoulders.empty())scale[0].index_copy_(0,sht,x.slice(0,nc).to(at::kFloat));prepare();rest_joints=rest();set_offsets();
    // Subtraction occurs in the original model's float32 tensors.
    auto z=model_.pose(eye_pose(),at::zeros({1,3},at::kFloat));sole=(z.joints[0][idx("LeftFoot")][1]-z.vertices[0].select(1,1).min()).item<double>();
    std::vector<at::Tensor> out;for(auto& sample:samples){auto j=pose(transfer(*sample.motion,sample.keep,*this),at::zeros({int64_t(sample.keep.size()),3},at::kDouble),false).joints;
      out.push_back(j.index_select(1,sit)-j.index_select(1,hst).mean(1,true));}return out;
  };
  auto errors=[&](at::Tensor x){auto result=apply(x);std::vector<double> totals(pairs.size(),0);for(size_t s=0;s<result.size();++s){auto d=(result[s]-targets[s]).contiguous();for(int64_t f=0;f<d.size(0);++f)for(size_t j=0;j<pairs.size();++j)totals[j]+=umr::row_norm3(d.data_ptr<double>()+(f*pairs.size()+j)*3);}
    nlohmann::ordered_json out=nlohmann::ordered_json::array();for(double e:totals)out.push_back(std::nearbyint(1000*e/nf*10)/10);return out;
  };
  auto x=at::cat({identity[0].slice(0,0,nc),scale[0].index_select(0,sht)}).to(at::kDouble);auto before=errors(x);double sole0=sole;
  auto residual=[&](at::Tensor v){auto pred=apply(v);std::vector<at::Tensor> blocks;for(size_t i=0;i<pred.size();++i)blocks.push_back((weights*(pred[i]-targets[i])).reshape({-1}));blocks.push_back(std::sqrt(reg*nf)*v.slice(0,0,nc));blocks.push_back(at::full({1},std::sqrt(double(nf))*3*(sole-sole0),at::kDouble));return at::cat(blocks);};
  for(int round=0;round<rounds;++round){for(int iteration=0;iteration<10;++iteration){auto r0=residual(x);auto jac=at::empty({r0.numel(),x.numel()},at::kDouble);
      for(int64_t k=0;k<x.numel();++k){double step=k<nc?.05:.01;auto perturbed=x.clone();perturbed[k].add_(step);jac.select(1,k).copy_((residual(perturbed)-r0)/step);}
      auto dx=least_squares(jac,-r0);
      double t=1,baseline=squared(r0);while(t>1e-3 && squared(residual(x+t*dx))>baseline)t*=.5;if(t<=1e-3)break;
      x=x+t*dx;x.slice(0,nc).clamp_(range.first,range.second);auto update=(t*dx).contiguous();if(std::sqrt(umr::dot(update.data_ptr<double>(),1,update.data_ptr<double>(),1,update.numel()))<1e-4)break;
    }
    apply(x);for(auto &[child,v]:rig.scaled){auto &[parent,a,b]=v;Eigen::Vector3d sd=point(rest_joints,idx(child))-point(rest_joints,idx(parent)),bd=rest_bvh_.at(b)-rest_bvh_.at(a);double sl=umr::norm3(sd.data());if(!(sl>0))throw std::runtime_error("degenerate fitted SOMA bone");scale[0][find_name(scale_names_,child)].mul_(float(umr::norm3(bd.data())/sl));}
    x=at::cat({x.slice(0,0,nc),scale[0].index_select(0,sht).to(at::kDouble)});
  }
  auto after=errors(x);rest_joints=rest();set_offsets();set_rest_ground();std::vector<std::string> joint_names;for(auto& p:pairs)joint_names.push_back(std::get<0>(p));
  fit_report={{"joints",joint_names},{"frames",nf},{"err_before_mm",before},{"err_after_mm",after},{"coeffs",nc},{"ankle_above_sole_mm",{decimal_round(1000*sole0,1),decimal_round(1000*sole,1)}}};return fit_report;
}
} // namespace htmr::emr::data
