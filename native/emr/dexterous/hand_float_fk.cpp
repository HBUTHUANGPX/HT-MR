#include "hand_float_fk.hpp"
#include "umr/aten_runtime.hpp"
#include <ATen/ATen.h>
#include <unordered_map>
#include <stdexcept>
namespace htmr::emr {
namespace {
using at::indexing::Slice;
at::Tensor rotation(const at::Tensor& w) {
  auto s=(w*w).sum(-1), small=s<1e-6;
  auto safe=at::where(small,at::ones_like(s),s), theta=safe.sqrt();
  auto a=at::where(small,1.0-s/6.0+s.pow(2)/120.0,theta.sin()/theta);
  auto b=at::where(small,0.5-s/24.0+s.pow(2)/720.0,(1.0-theta.cos())/safe);
  auto x=w.select(-1,0), y=w.select(-1,1), z=w.select(-1,2), zero=at::zeros_like(x);
  auto dims=w.sizes().vec();dims.pop_back();dims.push_back(3);dims.push_back(3);
  auto k=at::stack({zero,-z,y,z,zero,-x,-y,x,zero},-1).reshape(dims);
  return at::eye(3,w.options()).expand_as(k)+a.unsqueeze(-1).unsqueeze(-1)*k+
      b.unsqueeze(-1).unsqueeze(-1)*at::matmul(k,k);
}
}
std::vector<std::vector<DexterousOtherCapsule>> hand_float_capsules(
    const DexterousHandModel& model,const Eigen::MatrixXd& q,bool mirror,
    std::vector<std::vector<Eigen::Matrix4d>>* link_poses) {
  umr::initialize_aten_runtime();
  const auto& robot=model.robot();const auto& geometry=model.geometry();
  if(q.cols()!=robot.nv() || !q.allFinite())throw std::invalid_argument("hand float FK: invalid q");
  const int64_t B=q.rows();
  std::vector<std::vector<DexterousOtherCapsule>> result(B);
  if(link_poses)link_poses->assign(B,{});
  if(!B)return result;
  const auto opts=at::TensorOptions().dtype(at::kFloat);
  auto input=at::empty({B,q.cols()},opts);
  for(int64_t b=0;b<B;++b)for(int64_t c=0;c<q.cols();++c)
    input.data_ptr<float>()[b*q.cols()+c]=static_cast<float>(q(b,c));
  // Reconstruct the original breadth-first layout (including fixed joints).
  std::vector<const RobotJoint*> joints;
  std::vector<std::string> frontier{robot.root_link()}, names=frontier;
  while(!frontier.empty()) {
    std::vector<std::string> next;
    for(const auto& parent:frontier)for(const auto& joint:robot.joints())if(joint.parent==parent){
      joints.push_back(&joint);next.push_back(joint.child);names.push_back(joint.child);
    }
    frontier=std::move(next);
    if(joints.size()>robot.joints().size())throw std::runtime_error("hand float FK: cyclic tree");
  }
  if(joints.size()!=robot.joints().size())throw std::runtime_error("hand float FK: disconnected tree");
  const int64_t J=joints.size();
  std::unordered_map<std::string,int64_t> index;
  for(size_t i=0;i<names.size();++i)index.emplace(names[i],i);
  auto origin=at::empty({J,4,4},opts),axis=at::empty({J,3},opts);
  auto src=at::empty({J},at::kLong),mult=at::empty({J},opts),offset=at::empty({J},opts);
  auto rev=at::zeros({J},opts),pri=at::zeros({J},opts);
  for(int64_t j=0;j<J;++j){const auto& v=*joints[j];
    for(int a=0;a<4;++a)for(int b=0;b<4;++b)origin.data_ptr<float>()[16*j+4*a+b]=static_cast<float>(v.origin(a,b));
    for(int a=0;a<3;++a)axis.data_ptr<float>()[3*j+a]=static_cast<float>(v.axis[a]);
    const bool fixed=v.type==RobotJoint::Fixed;
    src.data_ptr<int64_t>()[j]=fixed?0:v.actuator;
    mult.data_ptr<float>()[j]=fixed?0:static_cast<float>(v.multiplier);
    offset.data_ptr<float>()[j]=fixed?0:static_cast<float>(v.offset);
    rev.data_ptr<float>()[j]=v.type==RobotJoint::Revolute;
    pri.data_ptr<float>()[j]=v.type==RobotJoint::Prismatic;
  }
  auto theta=input.slice(1,6),qj=theta.index_select(1,src)*mult+offset;
  auto motion=at::zeros({B,J,4,4},opts);
  motion.index_put_({Slice(),Slice(),Slice(0,3),Slice(0,3)},rotation(axis*(qj*rev).unsqueeze(-1)));
  motion.index_put_({Slice(),Slice(),Slice(0,3),3},axis*(qj*pri).unsqueeze(-1));
  motion.index_put_({Slice(),Slice(),3,3},1.0);
  auto local=at::matmul(origin,motion);
  std::vector<at::Tensor> poses{at::eye(4,opts).expand({B,4,4})};
  for(int64_t j=0;j<J;++j)poses.push_back(at::matmul(poses.at(index.at(joints[j]->parent)),local.select(1,j)));
  auto wrist=at::zeros({B,4,4},opts);
  wrist.index_put_({Slice(),Slice(0,3),Slice(0,3)},rotation(input.slice(1,3,6)));
  wrist.index_put_({Slice(),Slice(0,3),3},input.slice(1,0,3));wrist.index_put_({Slice(),3,3},1.0);
  auto world=at::matmul(wrist.unsqueeze(1),at::stack(poses,1)).to(at::kDouble).contiguous();
  const auto p=world.accessor<double,4>();
  if(link_poses)for(int64_t b=0;b<B;++b){auto&row=(*link_poses)[b];row.resize(geometry.link_names.size());for(size_t l=0;l<row.size();++l){auto ix=index.at(geometry.link_names[l]);for(int i=0;i<4;++i)for(int j=0;j<4;++j)row[l](i,j)=p[b][ix][i][j];}}
  for(int64_t b=0;b<B;++b)for(const auto& capsule:geometry.capsules){
    auto link=index.at(geometry.link_names.at(capsule.link));DexterousOtherCapsule c;
    for(int d=0;d<3;++d){
      // Original NumPy length-three SIMD einsum: even lane (0+2), then odd
      // lane (1), then translation. Do not reassociate to a left fold.
      c.p0[d]=((p[b][link][d][0]*double(float(capsule.p0[0]))+p[b][link][d][2]*double(float(capsule.p0[2])))+p[b][link][d][1]*double(float(capsule.p0[1])))+p[b][link][d][3];
      c.p1[d]=((p[b][link][d][0]*double(float(capsule.p1[0]))+p[b][link][d][2]*double(float(capsule.p1[2])))+p[b][link][d][1]*double(float(capsule.p1[1])))+p[b][link][d][3];
    }
    if(mirror){c.p0.x()=-c.p0.x();c.p1.x()=-c.p1.x();}
    c.radius=double(float(capsule.radius));result[b].push_back(c);
  }
  return result;
}
}
