#include "pipeline.hpp"
#include <bit>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

// GNU ld --wrap intercepts only the engine boundary. retarget_prepared and its
// activity lambda, FK, geometry, mask construction and activity kernel are real.
namespace {
struct Case { std::uint32_t frame; Eigen::VectorXd q, previous, whole, legacy; };
const Case* current=nullptr;
std::size_t calls=0,values=0,different=0;
htmr::emr::EngineProfile expected_profile;
template<class T>T read(std::istream& f){T x{};if(!f.read(reinterpret_cast<char*>(&x),sizeof(x)))throw std::runtime_error("truncated activity fixture");return x;}
Eigen::VectorXd vector(std::istream& f,int n){Eigen::VectorXd x(n);for(auto& v:x)v=read<double>(f);return x;}
}
extern "C" htmr::emr::TrajectoryResult activity_engine_boundary(
 const htmr::emr::RobotKinematics&,const Eigen::VectorXd&,
 const std::vector<htmr::emr::EngineFrame>&,const htmr::emr::EngineSettings&,
 const htmr::emr::Activity&)
 asm("__wrap__ZN4htmr3emr22retarget_target_framesERKNS0_15RobotKinematicsERKN5Eigen6MatrixIdLin1ELi1ELi0ELin1ELi1EEERKSt6vectorINS0_11EngineFrameESaISA_EERKNS0_14EngineSettingsERKSt8functionIFS6_S8_S8_EE");
extern "C" htmr::emr::TrajectoryResult activity_engine_boundary(
 const htmr::emr::RobotKinematics&,const Eigen::VectorXd&,
 const std::vector<htmr::emr::EngineFrame>&,const htmr::emr::EngineSettings& settings,
 const htmr::emr::Activity& activity){
 if(!current||!activity||settings.profile!=expected_profile)throw std::runtime_error("missing pipeline callback/profile");
 const auto actual=activity(current->q,current->previous);
 const auto& expected=settings.profile==htmr::emr::EngineProfile::WholeOfflineLinuxX64?current->whole:current->legacy;
 if(actual.size()!=expected.size()||!actual.allFinite())throw std::runtime_error("activity shape/nonfinite");
 ++calls;
 for(int i=0;i<actual.size();++i){++values;if(std::bit_cast<std::uint64_t>(actual[i])!=std::bit_cast<std::uint64_t>(expected[i])){
  ++different;std::cerr<<"frame="<<current->frame<<" profile="<<static_cast<int>(settings.profile)<<" coord="<<i<<" actual="<<std::hexfloat<<actual[i]<<" expected="<<expected[i]<<'\n';
 }}
 return {Eigen::MatrixXd(),0};
}
int main(int argc,char**argv){try{
 using namespace htmr::emr;
 if(argc!=3){std::cerr<<"usage: test KINEMATICS_FIXTURE_DIR ACTIVITY_BIN\n";return 2;}
 if(std::endian::native!=std::endian::little)throw std::runtime_error("little-endian fixture required");
 std::filesystem::path root=argv[1];std::ifstream order(root/"joint_order.txt");std::vector<std::string> names;std::string name;while(order>>name)names.push_back(name);
 if(names.size()!=29)throw std::runtime_error("G1 joint order required");
 auto robot=RobotKinematics::from_urdf((root/"g1_29dof_rev_1_0.urdf").string(),names);
 std::ifstream f(argv[2],std::ios::binary);char magic[8]{};f.read(magic,8);
 if(std::memcmp(magic,"HTACT001",8)||read<std::uint32_t>(f)!=1)throw std::runtime_error("activity fixture version");
 const auto nc=read<std::uint32_t>(f),np=read<std::uint32_t>(f),nq=read<std::uint32_t>(f),nv=read<std::uint32_t>(f),count=read<std::uint32_t>(f);
 if(nc!=36||np!=545||nq!=36||nv!=35||count!=3)throw std::runtime_error("unproved activity fixture shape");
 const double near=read<double>(f),decay=read<double>(f);
 EngineSettings settings;settings.trajectory.smooth.local_weight=1.;
 for(unsigned i=0;i<nc;++i){auto len=read<std::uint32_t>(f);if(!len||len>256)throw std::runtime_error("capsule joint name length");std::string joint(len,'\0');f.read(joint.data(),len);std::string link;
  for(const auto& j:robot.joints())if(j.name==joint)link=j.child;
  if(joint=="yaw_joint")link=robot.root_link();
  if(link.empty())throw std::runtime_error("unknown capsule joint");
  Eigen::Vector3d p0,p1;for(auto& x:p0)x=read<double>(f);for(auto& x:p1)x=read<double>(f);
  settings.capsules.push_back({link,p0,p1,read<double>(f)});
 }
 for(unsigned i=0;i<np;++i){auto a=read<std::uint32_t>(f),b=read<std::uint32_t>(f);if(a>=nc||b>=nc)throw std::runtime_error("capsule index");settings.capsule_pairs.push_back({int(a),int(b),read<double>(f)});}
 std::vector<Case> cases;bool discriminator=false;
 for(unsigned i=0;i<count;++i){Case c;c.frame=read<std::uint32_t>(f);if(c.frame!=273+i)throw std::runtime_error("record frame");c.q=vector(f,nq);c.previous=vector(f,nv);c.whole=vector(f,nv);c.legacy=vector(f,nv);if(c.frame==274)discriminator=std::memcmp(c.whole.data(),c.legacy.data(),nv*8)!=0;cases.push_back(std::move(c));}
 if(f.peek()!=EOF||!discriminator)throw std::runtime_error("trailing bytes or missing context counterexample");
 auto solver=umr::Value::object();solver.set("sca_smooth_near",umr::Value::floating(near));solver.set("sca_smooth_decay",umr::Value::floating(decay));auto cfg=umr::Value::object();cfg.set("solver",solver);
 EngineFrame frame;frame.targets.push_back({Eigen::Vector3d::Zero(),Eigen::Matrix3d::Identity()});
 if(settings.profile!=EngineProfile::Standalone)throw std::runtime_error("default profile changed");
 // Default first, WholeOffline second, explicit legacy last: catches both a
 // bypass of the production selection and accidental persistent context state.
 for(auto profile:{EngineProfile::Standalone,EngineProfile::WholeOfflineLinuxX64,EngineProfile::Standalone}){
  settings.profile=profile;expected_profile=profile;
  for(const auto& c:cases){current=&c;retarget_prepared({frame},robot,settings,0,cfg);}
 }
 if(calls!=9||values!=315)throw std::runtime_error("engine boundary was not intercepted");
 std::cout<<calls<<" production pipeline callbacks, "<<values<<" values, "<<different<<" different\n";
 return different?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
