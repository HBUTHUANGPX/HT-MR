#include "sphere_collision.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
namespace {
using Points=std::vector<Eigen::Vector3d>;
// Pinned Linux XLA contiguous [N,1,3] reduction: four interleaved rows
// multiply before shuffling (unfused); scalar lanes contract x*x+y*y then z*z.
// LLVM's remainder-loop profitability threshold is 16 rows. Multiples of four
// need no epilogue. Verified independently at lengths 1..64 and 95..257; see
// docs/design/ubuntu-sphere-numerics.md. Indexed/fused gathers use scalar_norm
// for every lane because coordinate products no longer cross a shuffle.
double scalar_norm(const Eigen::Vector3d&d){
 return std::sqrt(std::fma(d[2],d[2],std::fma(d[0],d[0],d[1]*d[1])));
}
double row_norm(const Eigen::Vector3d&d,int row,int count){
#if defined(__linux__) && defined(__x86_64__)
 if((count%4==0||count>=16)&&row<(count/4)*4)
  return std::sqrt((d[0]*d[0]+d[1]*d[1])+d[2]*d[2]);
 return scalar_norm(d);
#else
 return d.norm();
#endif
}
Eigen::Matrix4d transform(const RobotKinematics&r,const RobotPose&p,const CollisionSphere&s){
 if(s.frame>=6)return r.frame(p,s.link_id>=0?s.link_id:r.link_id(s.link));
 Eigen::Matrix4d t=Eigen::Matrix4d::Identity();t.topRightCorner<3,1>()=p.root_position;
 if(s.frame>=3)t.topLeftCorner<3,3>()=p.root_rotation;
 return t;
}
Points positions(const RobotKinematics&r,const RobotPose&p,const SphereCollisionGeometry&g){
 Points out;out.reserve(g.spheres.size());
 for(const auto&s:g.spheres){
  if(s.fixed_world){out.push_back(s.center);continue;}
  // transform_points uses homogeneous [local,1] dot; the final *1 add
  // equals point_position's three-coordinate dot followed by translation.
  if(s.frame>=3){out.push_back(r.point_position(p,s.frame<6?r.link_id(r.root_link()):(s.link_id>=0?s.link_id:r.link_id(s.link)),s.center));continue;}
  auto t=transform(r,p,s);Eigen::Vector3d pos;
  for(int k=0;k<3;++k){double value=0.;for(int a=0;a<3;++a)value=std::fma(t(k,a),s.center[a],value);pos[k]=value+t(k,3);}
  out.push_back(pos);
 }
 return out;
}
double clearance(const Points&pos,const SphereCollisionGeometry&g,int i){
 const auto&pair=g.pairs.at(i);
 // Preserve frax's successive subtractions, not a combined radius/margin.
 return (((pos.at(pair.b)-pos.at(pair.a)).norm()-g.spheres.at(pair.a).radius)
         -g.spheres.at(pair.b).radius)-pair.tolerance-pair.margin;
}
double sphere_row_clearance(const Points&pos,const SphereCollisionGeometry&g,int i,bool selected){
#if defined(__linux__) && defined(__x86_64__)
 const auto&pair=g.pairs.at(i);const Eigen::Vector3d diff=pos.at(pair.b)-pos.at(pair.a);
 if(g.context==SphereCollisionContext::EagerLinux)return (((scalar_norm(diff)-g.spheres.at(pair.a).radius)-g.spheres.at(pair.b).radius)-pair.tolerance)-pair.margin;
 // In spheres rows all radii/tolerances have static indices. XLA folds their
 // successive negatives before adding them to the norm. Margin remains separate.
 const double offset=(-g.spheres.at(pair.a).radius-g.spheres.at(pair.b).radius)-pair.tolerance;
 const double distance=selected?scalar_norm(diff):row_norm(diff,i,g.pairs.size());
 return (distance+offset)-pair.margin;
#else
 return clearance(pos,g,i);
#endif
}
std::vector<int> closest(const std::vector<double>&h,int count){
 if(count<0||count>static_cast<int>(h.size()))throw std::invalid_argument("sphere collision top_k exceeds dense block");
 std::vector<int> ids(h.size());std::iota(ids.begin(),ids.end(),0);
 std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return h[a]<h[b];});ids.resize(count);return ids;
}
Eigen::MatrixXd jacobian(const RobotKinematics&r,const RobotPose&p,const CollisionSphere&s,const Eigen::Vector3d&world){
 Eigen::MatrixXd j=Eigen::MatrixXd::Zero(3,r.nv());if(s.fixed_world)return j;
 Eigen::MatrixXd origin;
 if(s.frame>=3&&s.frame<6)origin=r.jacobian(p,r.root_link());
 else if(s.frame<3){origin=Eigen::MatrixXd::Zero(6,r.nv());origin.topLeftCorner<3,3>().setIdentity();}
 else origin=r.jacobian(p,s.link_id>=0?s.link_id:r.link_id(s.link));
 j=origin.topRows(3);const auto t=transform(r,p,s);
 // Frax rotates the local center directly; subtracting world-origin loses bits.
 Eigen::Vector3d offset;for(int k=0;k<3;++k)offset[k]=std::fma(t(k,2),s.center[2],std::fma(t(k,1),s.center[1],std::fma(t(k,0),s.center[0],0.)));
 for(int col=0;col<r.nv();++col){Eigen::Vector3d w=origin.block<3,1>(3,col);for(int k=0;k<3;++k){int a=(k+1)%3,b=(k+2)%3;j(k,col)+=std::fma(w[a],offset[b],-w[b]*offset[a]);}}return j;
}
}
RobotPose sphere_collision_eager_pose(const RobotKinematics&r,const Eigen::VectorXd&q){
 // Frax eager quaternion conversion executes each arithmetic operation before
 // concatenation; the compiled conversion contracts the same expressions.
 if(q.size()!=r.nq()||!q.allFinite())throw std::invalid_argument("invalid eager collision configuration");
 const double norm=std::sqrt(std::fma(q[6],q[6],std::fma(q[5],q[5],std::fma(q[3],q[3],q[4]*q[4]))));
 if(norm==0.)throw std::invalid_argument("zero root quaternion");
 const double w=q[3]/norm,x=q[4]/norm,y=q[5]/norm,z=q[6]/norm;
 RobotPose p;r.initialize_pose(p);p.root_position=q.head<3>();
 p.root_rotation<<1.-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w,
  2*x*y+2*z*w,1.-2*x*x-2*z*z,2*y*z-2*x*w,
  2*x*z-2*y*w,2*y*z+2*x*w,1.-2*x*x-2*y*y;
 auto multiply=[](const Eigen::Matrix4d&a,const Eigen::Matrix4d&b){Eigen::Matrix4d out;for(int i=0;i<4;++i)for(int j=0;j<4;++j){double v=0.;for(int k=0;k<4;++k)v=std::fma(a(i,k),b(k,j),v);out(i,j)=v;}return out;};
 Eigen::Matrix4d base=Eigen::Matrix4d::Identity();base.topLeftCorner<3,3>()=p.root_rotation;base.topRightCorner<3,1>()=p.root_position;p.links[r.root_link()]=base;
 for(const auto&j:r.joints()){
  Eigen::Matrix4d motion=Eigen::Matrix4d::Identity();
  if(j.type==RobotJoint::Revolute){const auto axis=j.axis.normalized().eval();double c=std::cos(j.coordinate(q.tail(q.size()-7))),sn=std::sin(j.coordinate(q.tail(q.size()-7))),t=1-c,a=axis[0],b=axis[1],d=axis[2];Eigen::Matrix3d rot;rot<<t*a*a+c,t*a*b-sn*d,t*a*d+sn*b,t*a*b+sn*d,t*b*b+c,t*b*d-sn*a,t*a*d-sn*b,t*b*d+sn*a,t*d*d+c;motion.topLeftCorner<3,3>()=rot;}
  else if(j.type==RobotJoint::Prismatic)motion.topRightCorner<3,1>()=j.axis*j.coordinate(q.tail(q.size()-7));
  const Eigen::Matrix4d world=multiply(p.links.at(j.parent),multiply(j.origin,motion));p.links[j.child]=world;p.joints.push_back(world);
 }
 return p;
}
void prepare_sphere_collision_blocks(SphereCollisionGeometry&g){
 if(g.spheres.empty()||g.pairs.empty())throw std::invalid_argument("sphere collision geometry and pairs required");
 g.width=0;std::map<std::pair<int,int>,SphereCollisionBlock> blocks;
 for(const auto&s:g.spheres){if(s.fixed_world)throw std::invalid_argument("LinkPairSelfCollision: spheres fixed to the root are not supported");if(s.frame<0||s.slot<0)throw std::invalid_argument("invalid sphere frame/slot");g.width=std::max(g.width,s.slot+1);}
 const int k=g.width;
 for(std::size_t i=0;i<g.pairs.size();++i){const auto&p=g.pairs[i];const auto&a=g.spheres.at(p.a);const auto&b=g.spheres.at(p.b);
  if(a.frame==b.frame)throw std::invalid_argument("a self-collision pair inside one frame");bool swap=a.frame>b.frame;
  auto key=std::minmax(a.frame,b.frame);auto[it,inserted]=blocks.try_emplace(key);
  auto&block=it->second;if(inserted)block={key.first,key.second,std::vector<double>(k*k,-std::numeric_limits<double>::infinity()),std::vector<int>(k*k,0)};
  int cell=(swap?b.slot:a.slot)*k+(swap?a.slot:b.slot);
  block.offsets[cell]=((a.radius+b.radius)+p.tolerance)+p.margin;
  block.pair_index[cell]=static_cast<int>(i); // NumPy indexed assignment: last duplicate wins.
 }
 g.blocks.clear();for(auto&[key,block]:blocks)g.blocks.push_back(std::move(block));
}
Eigen::VectorXd sphere_collision_distances(const RobotKinematics&r,const RobotPose&p,const SphereCollisionGeometry&g){
 auto pos=positions(r,p,g);Eigen::VectorXd out(g.pairs.size());for(int i=0;i<out.size();++i)out[i]=clearance(pos,g,i);return out;
}
SphereCollisionRows sphere_collision_rows(const RobotKinematics&r,const RobotPose&p,const SphereCollisionGeometry&g,bool links,int max_rows,double gain,double penalty,int pairs_per_link,int multi_links){
 if(g.pairs.empty())throw std::invalid_argument("self collision needs sphere pairs");if(max_rows==0||max_rows< -1||multi_links< -1)throw std::invalid_argument("invalid self collision row count");
 const auto pos=positions(r,p,g);SphereCollisionRows out;
 if(!links){
  out.selected.resize(g.pairs.size());std::iota(out.selected.begin(),out.selected.end(),0);
  if(max_rows>=0&&max_rows<static_cast<int>(g.pairs.size())){std::vector<double>h;for(std::size_t i=0;i<g.pairs.size();++i)h.push_back(sphere_row_clearance(pos,g,i,true));out.selected=closest(h,max_rows);}
 }else{
  for(const auto&s:g.spheres)if(s.fixed_world)throw std::invalid_argument("LinkPairSelfCollision: spheres fixed to the root are not supported");
  if(g.blocks.empty()||g.width<=0)throw std::invalid_argument("link collision dense blocks are not prepared");
  const int k=g.width,n=g.blocks.size(),ppl=std::max(1,pairs_per_link);
  int keep=max_rows<0? n:std::min(max_rows,n),multi=multi_links<0?keep:std::min(multi_links,keep);
  if(ppl>1&&ppl>k*k)throw std::invalid_argument("pairs_per_link exceeds dense block width squared");
  // Padded entries transform local zero, then subtract frame 0's translation.
  std::map<int,Points> padded;
  for(std::size_t i=0;i<g.spheres.size();++i){const auto&s=g.spheres[i];auto[it,inserted]=padded.try_emplace(s.frame);
   if(inserted){auto t=transform(r,p,s);it->second.assign(k,t.topRightCorner<3,1>()-p.root_position);}it->second.at(s.slot)=pos[i]-p.root_position;
  }
  std::vector<std::vector<double>> hblock;std::vector<double> minima;std::vector<int> best;
  for(const auto&block:g.blocks){const auto&a=padded.at(block.a);const auto&b=padded.at(block.b);std::vector<double> h(k*k);
   for(int i=0;i<k;++i)for(int j=0;j<k;++j){double d2=(a[i].squaredNorm()+b[j].squaredNorm())-2.*a[i].dot(b[j]);h[i*k+j]=std::sqrt(std::max(d2,0.))-block.offsets[i*k+j];}
   int arg=std::min_element(h.begin(),h.end())-h.begin();minima.push_back(h[arg]);best.push_back(block.pair_index[arg]);hblock.push_back(std::move(h));
  }
  // Single-pair/all-links keeps lexicographic frame order. Multi-pair always top_k.
  std::vector<int> chosen(n);std::iota(chosen.begin(),chosen.end(),0);
  if(ppl>1||keep<n)chosen=closest(minima,keep);
  for(int i:chosen)out.selected.push_back(best[i]);
  if(ppl>1)for(int j=0;j<multi;++j){int i=chosen[j];auto extra=closest(hblock[i],ppl);for(int x=1;x<ppl;++x)out.selected.push_back(g.blocks[i].pair_index[extra[x]]);}
 }
 const int n=out.selected.size();out.clearance.resize(n);out.rows={Eigen::MatrixXd(n,r.nv()),Eigen::VectorXd(n),Eigen::VectorXd::Constant(n,penalty)};
 for(int row=0;row<n;++row){const int i=out.selected[row];const auto&pair=g.pairs[i];Eigen::Vector3d diff=pos[pair.b]-pos[pair.a];Eigen::Vector3d normal=diff/(g.context==SphereCollisionContext::EagerLinux?scalar_norm(diff):row_norm(diff,row,n));
  const Eigen::MatrixXd relative=jacobian(r,p,g.spheres[pair.b],pos[pair.b])-jacobian(r,p,g.spheres[pair.a],pos[pair.a]);
  // XLA AVX dot starts vector columns with FMA(...,+0), but starts the
  // scalar column remainder with multiply. Negation occurs after the dot.
  for(int col=0;col<r.nv();++col){double dot=col<(r.nv()/4)*4 ? std::fma(normal[0],relative(0,col),0.) : normal[0]*relative(0,col);for(int k=1;k<3;++k)dot=std::fma(normal[k],relative(k,col),dot);out.rows.G(row,col)=-dot;}
  if(g.context==SphereCollisionContext::EagerLinux){
   out.clearance[row]=(((scalar_norm(diff)-g.spheres[pair.a].radius)-g.spheres[pair.b].radius)-pair.tolerance)-pair.margin;
  }else if(links){
   // Dynamic selected sphere indices prevent radius folding. The original
   // tolerance+margin table is constant, and h is recomputed from direct distance.
   out.clearance[row]=((row_norm(diff,row,n)-g.spheres[pair.a].radius)-g.spheres[pair.b].radius)-(pair.tolerance+pair.margin);
  }else out.clearance[row]=sphere_row_clearance(pos,g,i,max_rows>=0&&max_rows<static_cast<int>(g.pairs.size()));
  out.rows.h[row]=gain*out.clearance[row];
 }return out;
}
}
