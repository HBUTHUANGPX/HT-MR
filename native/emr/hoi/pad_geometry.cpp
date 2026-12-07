#include "pad_geometry.hpp"
#include "emr/dexterous/object_parts.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
HoiPadGeometry prepare_hoi_pad_geometry(const RobotKinematics&robot,const BodyStageBindings&binding,
 const SphereCollisionGeometry&collision,std::span<const BodyStageFrame>frames,const MeshClip&object,
 int width,const std::vector<std::vector<Points>>&pieces){
 if(frames.empty()||width<1||object.parts.empty()||(!pieces.empty()&&pieces.size()!=object.parts.size()))
  throw std::invalid_argument("HOI pad geometry dimensions");
 if(binding.default_q.size()!=robot.nq()||!binding.default_q.allFinite())
  throw std::invalid_argument("HOI pad geometry requires actual robot default configuration");
 for(const auto&p:object.parts)if(p.poses.size()!=frames.size())throw std::invalid_argument("HOI pad part frame count");
 HoiPadGeometry out;
 for(int side=0;side<2;++side){
  for(const auto&s:collision.spheres)if(std::find(binding.hand_links[side].begin(),binding.hand_links[side].end(),s.link)!=binding.hand_links[side].end()){
   if(s.fixed_world)throw std::invalid_argument("HOI hand sphere cannot be fixed in world");
   out.spheres.push_back(s);
  }
  if(side==0)out.right_count=out.spheres.size();
 }
 if(!out.right_count||out.spheres.size()==out.right_count)throw std::invalid_argument("HOI pad geometry requires collision spheres for both hands");
 out.palm_local.resize(frames.size());
 for(size_t t=0;t<frames.size();++t){
  if(frames[t].fingers.size()!=static_cast<int>(binding.finger_joints.size())||!frames[t].fingers.allFinite())throw std::invalid_argument("HOI pad finger dimensions");
  Vector q=binding.default_q;
  for(size_t j=0;j<binding.finger_joints.size();++j){int col=7+binding.finger_joints[j];if(col<7||col>=q.size())throw std::invalid_argument("HOI pad finger index");q[col]=frames[t].fingers[j];}
  const auto fk=robot.forward(q);std::array<Pose,2> inverse;
  for(int side=0;side<2;++side){Pose palm=robot.frame(fk,binding.wrist_links[side],binding.palm_mounts[side]);inverse[side]=palm.inverse();}
  auto&local=out.palm_local[t];local.reserve(out.spheres.size());
  for(size_t i=0;i<out.spheres.size();++i){const auto&s=out.spheres[i];const Vec3 p=robot.point_position(fk,s.link,s.center);const auto&inv=inverse[i<out.right_count?0:1];Vec3 v;
   // np.einsum on its strided inverse view reduces axes in 0,2,1 order.
   for(int k=0;k<3;++k)v[k]=((inv(k,0)*p[0]+inv(k,2)*p[2])+inv(k,1)*p[1])+inv(k,3);
   local.push_back(v);
  }
 }
 for(size_t p=0;p<object.parts.size();++p){
  const auto add=[&](const Points&vertices){auto reduced=reduce_hand_object_part(vertices,width);if(reduced.planes.size()>static_cast<size_t>(width))throw std::invalid_argument("HOI object plane padding overflow");Matrix eq=Matrix::Zero(width,4);eq.col(3).setConstant(-1e3);for(size_t h=0;h<reduced.planes.size();++h){eq.row(h).head<3>()=reduced.planes[h].normal.transpose();eq(h,3)=reduced.planes[h].offset;}out.planes.push_back(std::move(eq));out.owners.push_back(p);};
  if(pieces.empty()||pieces[p].empty())add(object.parts[p].vertices);else for(const auto&v:pieces[p])add(v);
 }
 size_t padded=1;while(padded<out.planes.size())padded*=2;
 while(out.planes.size()<padded){Matrix inert=Matrix::Zero(width,4);inert.col(3).setConstant(1e3);out.planes.push_back(std::move(inert));out.owners.push_back(0);}
 return out;
}
}
