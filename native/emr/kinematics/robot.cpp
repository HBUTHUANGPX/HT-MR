#include "emr/profiling.hpp"
#include "robot.hpp"
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <sstream>
#include <set>
#include <stdexcept>
#include <cmath>
#include <functional>
#include <algorithm>
namespace htmr::emr {
namespace {
Eigen::Matrix4d matmul4(const Eigen::Matrix4d&a,const Eigen::Matrix4d&b){
#if defined(__linux__) && defined(__x86_64__)
 // Pinned JAX CPU 4x4 dot: sequential fused accumulation, including zero lanes.
 Eigen::Matrix4d out;
 for(int i=0;i<4;++i)for(int j=0;j<4;++j){double sum=0.;for(int k=0;k<4;++k)sum=std::fma(a(i,k),b(k,j),sum);out(i,j)=sum;}
 return out;
#else
 return a*b;
#endif
}
Eigen::Matrix4d matmul4_unfused(const Eigen::Matrix4d&a,const Eigen::Matrix4d&b){
 Eigen::Matrix4d out;
 for(int i=0;i<4;++i)for(int j=0;j<4;++j){double sum=0.;for(int k=0;k<4;++k)sum+=a(i,k)*b(k,j);out(i,j)=sum;}
 return out;
}
Eigen::Vector3d cross_xla(const Eigen::Vector3d&a,const Eigen::Vector3d&b){return {std::fma(a[1],b[2],-a[2]*b[1]),std::fma(a[2],b[0],-a[0]*b[2]),std::fma(a[0],b[1],-a[1]*b[0])};}
Eigen::Matrix3d rotation_joint(double q,const Eigen::Vector3d&axis){
 auto a=axis.normalized().eval();double c=std::cos(q),s=std::sin(q),t=1-c,x=a[0],y=a[1],z=a[2];Eigen::Matrix3d R;R<<t*x*x+c,t*x*y-s*z,t*x*z+s*y,t*x*y+s*z,t*y*y+c,t*y*z-s*x,t*x*z-s*y,t*y*z+s*x,t*z*z+c;return R;
}
Eigen::Vector3d xyz(const std::string& s) { Eigen::Vector3d v; std::istringstream in(s); if(!(in>>v[0]>>v[1]>>v[2])) throw std::invalid_argument("invalid URDF xyz: "+s); return v; }
Eigen::Matrix3d rotation(const Eigen::Vector3d& a) {
  const double c3=cos(a[0]),c2=cos(a[1]),c1=cos(a[2]),s3=sin(a[0]),s2=sin(a[1]),s1=sin(a[2]);
  Eigen::Matrix3d R;R<<c1*c2,c1*s2*s3-c3*s1,s1*s3+c1*c3*s2,c2*s1,c1*c3+s1*s2*s3,c3*s1*s2-c1*s3,-s2,c2*s3,c2*c3;return R;
}
}
RobotKinematics RobotKinematics::from_urdf(const std::string& path,const std::vector<std::string>& order,FkArithmeticProfile profile) {
  using boost::property_tree::ptree; ptree doc; read_xml(path,doc); RobotKinematics r; r.joint_order_=order;r.arithmetic_profile_=profile;
  std::unordered_map<std::string,int> indices; for(size_t i=0;i<order.size();++i) if(!indices.emplace(order[i],i).second) throw std::invalid_argument("duplicate joint ordering");
  std::set<std::string> links,children,used; std::vector<RobotJoint> pending;
  for(const auto& [key,node]:doc.get_child("robot")) {
    if(key=="link") links.insert(node.get<std::string>("<xmlattr>.name"));
    if(key!="joint") continue;
    RobotJoint j; j.name=node.get<std::string>("<xmlattr>.name"); j.parent=node.get<std::string>("parent.<xmlattr>.link"); j.child=node.get<std::string>("child.<xmlattr>.link");
    std::string type=node.get<std::string>("<xmlattr>.type");
    if(type=="revolute"||type=="continuous") j.type=RobotJoint::Revolute;
    else if(type=="prismatic") j.type=RobotJoint::Prismatic;
    else if(type!="fixed") throw std::invalid_argument("unsupported URDF joint type: "+type);
    if(auto mimic=node.get_child_optional("mimic")) {
      if(j.type==RobotJoint::Fixed)throw std::invalid_argument("fixed joint cannot mimic: "+j.name);
      j.mimic_source=mimic->get<std::string>("<xmlattr>.joint");
      j.multiplier=mimic->get<double>("<xmlattr>.multiplier",1.);
      j.offset=mimic->get<double>("<xmlattr>.offset",0.);
      if(j.mimic_source.empty()||!std::isfinite(j.multiplier)||!std::isfinite(j.offset))throw std::invalid_argument("invalid mimic coefficients: "+j.name);
      r.has_mimic_=true;
    }
    j.origin.topRightCorner<3,1>()=xyz(node.get<std::string>("origin.<xmlattr>.xyz","0 0 0"));
    j.origin.topLeftCorner<3,3>()=rotation(xyz(node.get<std::string>("origin.<xmlattr>.rpy","0 0 0")));
    if(j.type!=RobotJoint::Fixed) {
      if(!j.is_mimic()) {
        if(!indices.contains(j.name)) throw std::invalid_argument("joint missing from explicit ordering: "+j.name);
        j.actuator=indices.at(j.name);j.expanded_actuator=j.actuator;used.insert(j.name);
      }else if(indices.contains(j.name))throw std::invalid_argument("ordering contains mimic joint: "+j.name);
      j.axis=xyz(node.get<std::string>("axis.<xmlattr>.xyz","1 0 0"));
      if(j.axis.norm()==0) throw std::invalid_argument("zero joint axis"); j.axis.normalize();
      j.lower=node.get<double>("limit.<xmlattr>.lower",-INFINITY);j.upper=node.get<double>("limit.<xmlattr>.upper",INFINITY);j.velocity=node.get<double>("limit.<xmlattr>.velocity",INFINITY);
    }
    if(!children.insert(j.child).second) throw std::invalid_argument("multiple parents for URDF link"); pending.push_back(j);
  }
  if(used.size()!=order.size()) throw std::invalid_argument("ordering contains unknown or fixed joint");
  // Resolve a separate dependency graph: mimic sources need not be ancestors
  // and may occur later in either XML or kinematic traversal order.
  std::unordered_map<std::string,size_t> by_name;
  r.expanded_dofs_=static_cast<int>(order.size());
  for(size_t i=0;i<pending.size();++i){
    auto&j=pending[i];
    if(!by_name.emplace(j.name,i).second)throw std::invalid_argument("duplicate URDF joint: "+j.name);
    if(j.is_mimic())j.expanded_actuator=r.expanded_dofs_++;
  }
  std::vector<int> state(pending.size());
  std::function<void(size_t)> resolve=[&](size_t i){
    if(state[i]==2)return;
    auto&j=pending[i];
    if(state[i]==1)throw std::invalid_argument("mimic cycle at joint: "+j.name);
    state[i]=1;
    if(j.is_mimic()){
      auto it=by_name.find(j.mimic_source);
      if(it==by_name.end())throw std::invalid_argument("missing mimic source: "+j.mimic_source);
      resolve(it->second);const auto&src=pending[it->second];
      if(src.type==RobotJoint::Fixed)throw std::invalid_argument("fixed mimic source: "+j.mimic_source);
      j.actuator=src.actuator;
      j.offset=j.multiplier*src.offset+j.offset;
      j.multiplier=j.multiplier*src.multiplier;
      if(!std::isfinite(j.multiplier)||!std::isfinite(j.offset))throw std::invalid_argument("overflow in mimic chain: "+j.name);
    }
    state[i]=2;
  };
  for(size_t i=0;i<pending.size();++i)resolve(i);
  r.lower_=Eigen::VectorXd::Constant(order.size(),-INFINITY);
  r.upper_=Eigen::VectorXd::Constant(order.size(),INFINITY);
  r.velocity_=Eigen::VectorXd::Constant(order.size(),INFINITY);
  r.reduction_=Eigen::MatrixXd::Zero(r.expanded_dofs_,order.size());
  for(const auto&j:pending){
    if(j.actuator<0)continue;
    r.reduction_(j.expanded_actuator,j.actuator)=j.multiplier;
    if(j.multiplier==0.){
      if(!(j.lower<=j.offset&&j.offset<=j.upper))throw std::invalid_argument("constant mimic outside limits: "+j.name);
      continue;
    }
    // The feasible independent interval is the intersection of all physical
    // joint intervals pulled back through their affine maps.
    double lo=j.lower,hi=j.upper,v=j.velocity;
    if(j.is_mimic()){
      lo=(lo-j.offset)/j.multiplier;hi=(hi-j.offset)/j.multiplier;
      if(j.multiplier<0.)std::swap(lo,hi);
      v/=std::abs(j.multiplier);
    }
    r.lower_[j.actuator]=std::max(r.lower_[j.actuator],lo);
    r.upper_[j.actuator]=std::min(r.upper_[j.actuator],hi);
    r.velocity_[j.actuator]=std::min(r.velocity_[j.actuator],v);
    if(r.lower_[j.actuator]>r.upper_[j.actuator])throw std::invalid_argument("infeasible mimic limits: "+j.name);
  }
  // Match frax merge_fixed_links in XML elimination order. Folding at runtime
  // as (world * fixed) * joint changes rounding versus world * (fixed * joint).
  // Do not erase physical fixed links: frame/sphere consumers still query them.
  auto merged=pending;
  while(true){
    auto it=std::find_if(merged.begin(),merged.end(),[](const RobotJoint&j){return j.type==RobotJoint::Fixed;});
    if(it==merged.end())break;
    const auto fixed=*it;merged.erase(it);
    for(auto&j:merged)if(j.parent==fixed.child){
      j.origin=profile==FkArithmeticProfile::StandaloneUnfused?matmul4_unfused(fixed.origin,j.origin):matmul4(fixed.origin,j.origin);j.parent=fixed.parent;
    }
  }
  for(const auto& l:links) if(!children.contains(l)) {if(!r.root_.empty()) throw std::invalid_argument("multiple URDF roots");r.root_=l;}
  if(r.root_.empty()) throw std::invalid_argument("missing URDF root");
  std::set<std::string> visited{r.root_};
  while(!pending.empty()) { bool progress=false; for(auto it=pending.begin();it!=pending.end();) {
      if(visited.contains(it->parent)) { if(!links.contains(it->child)) throw std::invalid_argument("unknown child link"); visited.insert(it->child); r.child_joint_[it->child]=r.joints_.size();r.joints_.push_back(*it);it=pending.erase(it);progress=true;} else ++it;
    } if(!progress) throw std::invalid_argument("disconnected or cyclic URDF"); }
  for(const auto&j:r.joints_){
    const RobotJoint* fk=&j;
    if(j.type!=RobotJoint::Fixed){
      auto it=std::find_if(merged.begin(),merged.end(),[&](const RobotJoint&m){return m.name==j.name;});
      if(it!=merged.end())fk=&*it;
    }
    r.fk_parents_.push_back(fk->parent);r.fk_origins_.push_back(fk->origin);
  }
  for(const auto& name:links)r.link_ids_.emplace(name,r.link_ids_.size());
  r.pose_link_ids_=std::make_shared<const std::unordered_map<std::string,int>>(r.link_ids_);
  r.parent_joint_.assign(links.size(),-1);
  for(size_t i=0;i<r.joints_.size();++i){const auto&j=r.joints_[i];r.joint_parent_ids_.push_back(r.link_id(j.parent));r.joint_child_ids_.push_back(r.link_id(j.child));r.fk_parent_ids_.push_back(r.link_id(r.fk_parents_[i]));r.parent_joint_[r.link_id(j.child)]=i;}
  r.is_ancestor_.assign(links.size()*r.joints_.size(),0);
  for(size_t link=0;link<links.size();++link)for(int j=r.parent_joint_[link];j>=0;j=r.parent_joint_[r.joint_parent_ids_[j]])r.is_ancestor_[link*r.joints_.size()+j]=1;
  return r;
}
double RobotJoint::coordinate(const Eigen::Ref<const Eigen::VectorXd>&actuated)const{
  if(type==Fixed)return 0.;
  if(actuator<0||actuator>=actuated.size())throw std::invalid_argument("invalid joint coordinate dimension");
  if(!is_mimic())return actuated[actuator]; // Preserve every non-mimic FK bit.
  if(multiplier==0.)return offset;
  return multiplier*actuated[actuator]+offset;
}
RobotPose RobotKinematics::forward(const Eigen::VectorXd&q)const{return forward_impl(q,false);}
RobotPose RobotKinematics::forward_with_root_quaternion(const Eigen::VectorXd&q,const Eigen::Vector4d&quat)const{return forward_impl(q,false,&quat);}
RobotPose RobotKinematics::forward_sanity(const Eigen::VectorXd&q)const{return forward_impl(q,true);}
RobotPose RobotKinematics::forward_impl(const Eigen::VectorXd& q,bool sanity,const Eigen::Vector4d* root_quaternion) const {HTMR_PROFILE_SCOPE("kinematics.fk");
  if(q.size()!=nq()||(!sanity&&!q.allFinite())) throw std::invalid_argument("invalid robot configuration");
  // Frax normalizes the quaternion on every matrix conversion.
  Eigen::Quaterniond quat(q[3],q[4],q[5],q[6]);
  if(root_quaternion){
    if(!root_quaternion->allFinite()||root_quaternion->isZero(0.))throw std::invalid_argument("invalid FK root quaternion");
    quat=Eigen::Quaterniond((*root_quaternion)[0],(*root_quaternion)[1],(*root_quaternion)[2],(*root_quaternion)[3]);
  }else{
    if(!sanity&&quat.norm()==0) throw std::invalid_argument("zero root quaternion"); const double norm=std::sqrt(std::fma(q[6],q[6],std::fma(q[5],q[5],std::fma(q[3],q[3],q[4]*q[4]))));quat.w()=q[3]/norm;quat.x()=q[4]/norm;quat.y()=q[5]/norm;quat.z()=q[6]/norm;
  }
  RobotPose p; p.links.ids=pose_link_ids_;p.links.values.resize(link_ids_.size());p.origin_jacobians.resize(link_ids_.size()*2); p.root_position=q.head<3>();const double w=quat.w(),x=quat.x(),y=quat.y(),z=quat.z();p.root_rotation<<std::fma(-2*z,z,std::fma(-2*y,y,1.)),std::fma(2*x,y,-2*z*w),std::fma(2*x,z,2*y*w),std::fma(2*x,y,2*z*w),std::fma(-2*z,z,std::fma(-2*x,x,1.)),std::fma(2*y,z,-2*x*w),std::fma(2*x,z,-2*y*w),std::fma(2*y,z,2*x*w),std::fma(-2*y,y,std::fma(-2*x,x,1.));Eigen::Matrix4d base=Eigen::Matrix4d::Identity();base.topLeftCorner<3,3>()=p.root_rotation;base.topRightCorner<3,1>()=p.root_position;p.links.values[link_id(root_)]=base;
  for(size_t joint_index=0;joint_index<joints_.size();++joint_index) { const auto&j=joints_[joint_index];const auto&origin=fk_origins_[joint_index]; Eigen::Matrix4d motion=Eigen::Matrix4d::Identity(); if(j.type==RobotJoint::Revolute) motion.topLeftCorner<3,3>()=rotation_joint(j.coordinate(q.tail(q.size()-7)),j.axis);else if(j.type==RobotJoint::Prismatic) motion.topRightCorner<3,1>()=j.axis*j.coordinate(q.tail(q.size()-7));
    Eigen::Matrix4d local;
    if(sanity||arithmetic_profile_==FkArithmeticProfile::StandaloneUnfused){for(int row=0;row<4;++row)for(int col=0;col<4;++col){double value=0.;for(int k=0;k<4;++k)value+=origin(row,k)*motion(k,col);local(row,col)=value;}}
    else local=matmul4(origin,motion);
    Eigen::Matrix4d world=arithmetic_profile_==FkArithmeticProfile::StandaloneUnfused?matmul4_unfused(p.links.values[fk_parent_ids_[joint_index]],local):matmul4(p.links.values[fk_parent_ids_[joint_index]],local);p.links.values[joint_child_ids_[joint_index]]=world;p.joints.push_back(world); }
  return p;
}
Eigen::Matrix4d RobotKinematics::frame(const RobotPose& p,const std::string& name,const Eigen::Matrix4d& local) const { return frame(p,link_id(name),local); }
Eigen::Matrix4d RobotKinematics::frame(const RobotPose& p,int id,const Eigen::Matrix4d& local) const { return p.links.values.at(id)*local; }
Eigen::Vector3d RobotKinematics::point_position(const RobotPose&p,const std::string&name,const Eigen::Vector3d&local)const{
 return point_position(p,link_id(name),local);
}
Eigen::Vector3d RobotKinematics::point_position(const RobotPose&p,int id,const Eigen::Vector3d&local)const{
 const auto&tf=p.links.values.at(id);Eigen::Vector3d out;
#if defined(__linux__) && defined(__x86_64__)
 for(int k=0;k<3;++k){double offset=0.;for(int a=0;a<3;++a)offset=std::fma(tf(k,a),local[a],offset);out[k]=tf(k,3)+offset;}
#else
 out=tf.topRightCorner<3,1>()+tf.topLeftCorner<3,3>()*local;
#endif
 return out;
}
Eigen::MatrixXd RobotKinematics::jacobian(const RobotPose&p,const std::string&name,const Eigen::Vector3d&local)const{
  return jacobian(p,link_id(name),local);
}
Eigen::MatrixXd RobotKinematics::jacobian(const RobotPose&p,int id,const Eigen::Vector3d&local)const{
  if(!has_mimic_)return jacobian_impl(p,id,local,false);
  const auto full=jacobian_impl(p,id,local,true);
  Eigen::MatrixXd reduced(6,nv());reduced.leftCols(6)=full.leftCols(6);
  // Shift physical columns before reduction, including masked signed zeros.
  // Match the sequential fused dot used by the original JAX CPU backend.
  for(int row=0;row<6;++row)for(int col=0;col<nv()-6;++col){
    double sum=0.;for(int k=0;k<expanded_dofs_;++k)sum=std::fma(full(row,6+k),reduction_(k,col),sum);
    reduced(row,6+col)=sum;
  }
  return reduced;
}
Eigen::MatrixXd RobotKinematics::jacobian_impl(const RobotPose& p,int id,const Eigen::Vector3d& local,bool expanded) const {HTMR_PROFILE_SCOPE("kinematics.jacobian");
  const int ncols=expanded?6+expanded_dofs_:nv();
  const auto column=[&](const RobotJoint&j){return expanded?j.expanded_actuator:j.actuator;};
  const auto& tf=p.links.values.at(id);
  auto&cached=p.origin_jacobians.at(2*id+int(expanded));
  Eigen::MatrixXd J;
  if(cached.size())J=cached;else{
  Eigen::Vector3d pos=tf.topRightCorner<3,1>();J=Eigen::MatrixXd::Zero(6,ncols);J.topLeftCorner<3,3>().setIdentity();
  for(int k=0;k<3;++k) {Eigen::Vector3d axis=p.root_rotation.col(k);J.block<3,1>(0,3+k)=cross_xla(axis,pos-p.root_position);J.block<3,1>(3,3+k)=axis;}
  int cursor=id;while(parent_joint_[cursor]>=0) {auto idx=parent_joint_[cursor];const auto& j=joints_[idx];if(j.actuator>=0) {Eigen::Vector3d axis=p.joints[idx].topLeftCorner<3,3>()*j.axis;if(j.type==RobotJoint::Revolute) {J.block<3,1>(0,6+column(j))=cross_xla(axis,pos-p.joints[idx].topRightCorner<3,1>());J.block<3,1>(3,6+column(j))=axis;}else J.block<3,1>(0,6+column(j))=axis;}cursor=joint_parent_ids_[idx];}
  // Frax computes every joint contribution then multiplies by its ancestor
  // mask; retain signed zeros for non-ancestors instead of zero-filling.
  for(size_t idx=0;idx<joints_.size();++idx){const auto&j=joints_[idx];if(j.actuator<0||is_ancestor_[id*joints_.size()+idx])continue;
   Eigen::Vector3d axis=p.joints[idx].topLeftCorner<3,3>()*j.axis;
   Eigen::Vector3d linear=j.type==RobotJoint::Revolute?cross_xla(axis,pos-p.joints[idx].topRightCorner<3,1>()):axis;
   for(int k=0;k<3;++k){J(k,6+column(j))=0.*linear[k];J(k+3,6+column(j))=0.*(j.type==RobotJoint::Revolute?axis[k]:0.);}
  }
  cached=J;
  }
  // Frax shifts an origin Jacobian, rather than recomputing lever arms.
  // XLA CPU vector lanes and scalar tail use opposite FMA contractions.
  if(!local.isZero(0.)){
    Eigen::Vector3d offset;for(int k=0;k<3;++k){
#if defined(__linux__) && defined(__x86_64__)
      offset[k]=std::fma(tf(k,2),local[2],std::fma(tf(k,1),local[1],tf(k,0)*local[0]));
#else
      offset[k]=(tf(k,0)*local[0]+tf(k,1)*local[1])+tf(k,2)*local[2];
#endif
    }
    for(int col=0;col<ncols;++col){const Eigen::Vector3d angular=J.block<3,1>(3,col);for(int k=0;k<3;++k){const int a=(k+1)%3,b=(k+2)%3;
#if defined(__linux__) && defined(__x86_64__)
      J(k,col)+=std::fma(angular[a],offset[b],-angular[b]*offset[a]);
#else
      J(k,col)=col<(ncols/4)*4 ? J(k,col)-std::fma(angular[b],offset[a],-angular[a]*offset[b]) : J(k,col)+std::fma(angular[a],offset[b],-angular[b]*offset[a]);
#endif
    }}
  }
  return J;
}
Eigen::VectorXd RobotKinematics::lower_limits() const {return lower_;}
Eigen::VectorXd RobotKinematics::upper_limits() const {return upper_;}
Eigen::VectorXd RobotKinematics::velocity_limits() const {return velocity_;}
}
