#include "engine.hpp"
#include <stdexcept>
#include <fstream>
#include <filesystem>
#include <type_traits>
using LegacyLinearize=htmr::emr::Linearization(*)(const htmr::emr::RobotKinematics&,const Eigen::VectorXd&,const htmr::emr::EngineFrame&,const htmr::emr::EngineSettings&);
static_assert(std::is_same_v<decltype(static_cast<LegacyLinearize>(&htmr::emr::linearize_frame)),LegacyLinearize>);
int main(int argc,char**argv){using namespace htmr::emr;if(argc!=2)return 2;std::vector<std::string>names;std::ifstream order(std::filesystem::path(argv[1]).parent_path()/"joint_order.txt");std::string name;while(order>>name)names.push_back(name);auto r=RobotKinematics::from_urdf(argv[1],names);Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q[3]=1.;auto pose=r.forward(q);auto tf=r.frame(pose,"left_hip_pitch_link");EngineFrame f;f.targets.push_back({tf.topRightCorner<3,1>(),tf.topLeftCorner<3,3>()});EngineSettings s;s.tracks={{"left_hip_pitch_link",1.,1.}};s.lower=r.lower_limits();s.upper=r.upper_limits();s.velocity=r.velocity_limits();s.regularization=Eigen::VectorXd::Constant(r.nv(),10.);auto l=linearize_frame(r,q,f,s);if(l.qp.G.rows()!=2*names.size()||l.qp.P.rows()!=r.nv()||l.cost!=0.)throw std::runtime_error("stationary frame assembly");auto floor=sphere_floor(r,pose,{{"pelvis",{0,0,2},.5},{"pelvis",{0,0,1},.25}},1,10.,123.,.1);if(floor.G.rows()!=1||floor.h[0]!=6.5||floor.G(0,2)!=-1.)throw std::runtime_error("sphere floor radius and selection");auto out=retarget_target_frames(r,q,{f,f,f},s);if(out.q.rows()!=3||!out.q.allFinite())throw std::runtime_error("target-frame pipeline");for(int i=0;i<3;++i)if((out.q.row(i).transpose()-q).norm()>1e-8)throw std::runtime_error("stationary state drift"); s.feet={{"left_ankle_roll_link",Eigen::Vector3d::Zero(),0}};auto missing=linearize_frame(r,q,f,s);f.contact=Eigen::VectorXd::Zero(1);auto explicit_zero=linearize_frame(r,q,f,s);if(missing.qp.P!=explicit_zero.qp.P||missing.qp.c!=explicit_zero.qp.c)throw std::runtime_error("missing contact must mean zero");

if(s.profile!=EngineProfile::Standalone)throw std::runtime_error("default engine profile changed");
auto invalid=s;invalid.profile=EngineProfile::WholeOfflineLinuxX64;
bool rejected=false;try{retarget_target_frames(r,q,{f},invalid);}catch(const std::invalid_argument&){rejected=true;}
if(!rejected)throw std::runtime_error("whole profile accepted unsupported configuration");
}
