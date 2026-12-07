#include "human_object.hpp"
#include "emr/human/scipy_math.hpp"
#include <cstdint>
#include <cmath>
#include <stdexcept>
#if HTMR_HOI_ILP64
using HumanBlasInt=std::int64_t;
#else
using HumanBlasInt=int;
#endif
extern "C" double HTMR_HOI_DDOT(HumanBlasInt,const double*,HumanBlasInt,const double*,HumanBlasInt);
namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char*m){if(!ok)throw std::invalid_argument(m);}
double norm(const Vec3&v){return std::sqrt(HTMR_HOI_DDOT(3,v.data(),1,v.data(),1));}
Mat3 multiply(const Mat3&a,const Mat3&b){Mat3 c;for(int i=0;i<3;++i)for(int j=0;j<3;++j){double sum=0.;for(int k=0;k<3;++k)sum=std::fma(a(i,k),b(k,j),sum);c(i,j)=sum;}return c;}
Mat3 rotation(const Vec3&v){
 const double a=htmr::emr::detail::scipy_norm3(v(0),v(1),v(2));
 double(*volatile sine)(double)=std::sin;double(*volatile cosine)(double)=std::cos;
 const double s=a<=1e-3?.5-a*a/48.+a*a*a*a/3840.:sine(a/2)/a;
 const double x=s*v(0),y=s*v(1),z=s*v(2),w=cosine(a/2),xx=x*x,yy=y*y,zz=z*z,ww=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
 Mat3 r;r<<xx-yy-zz+ww,2*(xy-zw),2*(xz+yw),2*(xy+zw),-xx+yy-zz+ww,2*(yz-xw),2*(xz-yw),2*(yz+xw),-xx-yy+zz+ww;return r;
}
}
HumanObjectTargets human_object_targets(const HumanMotion&body,const ObjectGeometry&geometry,
 const std::array<HumanObjectHand,2>&inputs,const HumanObjectRobot&robot,const StandardHead&head,
 std::span<const std::string> names,const ObjectTrajectoryOptions&options,std::span<const Vec3>delta,std::span<const Pose>feedback,const ObjectFeedbackInput* computed_feedback){
 body.validate();const auto T=body.num_frames(),J=body.joint_names.size();
 require(body.human_model=="smplx","HOI human object target requires SMPLX joint semantics");
 require(T==geometry.clip().object_poses.size() && T>0,"HOI HumanMotion/object frame counts");
 require(std::isfinite(body.floor_z)&&std::isfinite(body.rest_ground)&&body.rest_up.allFinite(),"HOI invalid human floor/rest data");
 require(std::isfinite(robot.leg_length)&&robot.leg_length>0&&std::isfinite(robot.ankle_height)&&robot.left_hand_mirror.allFinite()&&!robot.human_ankles.empty(),"HOI invalid robot scene/mirror configuration");
 for(const auto&p:body.positions)require(p.allFinite(),"HOI nonfinite human position");
 for(const auto&r:body.rotations)require(r.allFinite(),"HOI nonfinite human rotation");
 for(const auto&p:body.rest_positions)require(p.allFinite(),"HOI nonfinite human rest pose");
 HumanObjectTargets out;double legs[2];int side=0;
 for(const std::string sd:{"left","right"}){auto hip=body.rest_positions.at(body.index(sd+"_hip")),knee=body.rest_positions.at(body.index(sd+"_knee")),ankle=body.rest_positions.at(body.index(sd+"_ankle"));legs[side++]=norm(knee-hip)+norm(ankle-knee);}
 out.human_leg=(legs[0]+legs[1])/2.;require(out.human_leg>0,"HOI zero human leg length");
 for(const auto&name:robot.human_ankles)out.ankle_height+=body.rest_height(name);
 out.ankle_height/=robot.human_ankles.size();
 out.scene.scale=robot.leg_length/out.human_leg;out.scene.offset={0,0,-(out.scene.scale*(out.ankle_height+body.floor_z)-robot.ankle_height)};
 std::array<HandTrajectoryInput,2> hands;Mat3 world_mirror=Mat3::Identity();world_mirror(0,0)=-1.;
 for(int sd=0;sd<2;++sd){const auto&q=inputs[sd].floating_q;require(q.rows()==static_cast<Eigen::Index>(T)&&q.cols()>=6&&q.allFinite(),"HOI floating configuration dimensions/values");auto&palms=out.world_palms[sd];palms.resize(T,Pose::Identity());
  for(size_t t=0;t<T;++t){Vec3 p=q.block<1,3>(t,0).transpose();Mat3 r=rotation(q.block<1,3>(t,3).transpose());
   if(sd==1){r=multiply(multiply(world_mirror,r),robot.left_hand_mirror);Vec3 x;for(int k=0;k<3;++k){double sum=0;for(int a=0;a<3;++a)sum=std::fma(p(a),world_mirror(a,k),sum);x(k)=sum;}p=x;}
   palms[t].block<3,3>(0,0)=r;palms[t].block<3,1>(0,3)=p;
  }
  hands[sd]={palms,inputs[sd].world_vertices,inputs[sd].contact};
 }
 out.object=object_trajectory(geometry,out.scene,hands,options,delta,feedback,{},computed_feedback);
 out.arm_directions.resize(T);side=0;
 for(const std::string sd:{"left","right"}){const int shoulder=body.index(sd+"_shoulder"),elbow=body.index(sd+"_elbow"),wrist=body.index(sd+"_wrist");for(size_t t=0;t<T;++t){const auto base=t*J;std::array<Vec3,2> v{body.positions[base+elbow]-body.positions[base+shoulder],body.positions[base+wrist]-body.positions[base+elbow]};for(int b=0;b<2;++b){const double n=htmr::emr::detail::scipy_norm3(v[b](0),v[b](1),v[b](2));require(n>0,"HOI zero human arm segment");out.arm_directions[t][side][b]=v[b]/n;}}++side;}
 const int hi=body.index("head"),le=body.index("left_eye_smplhf"),re=body.index("right_eye_smplhf");out.head_points.reserve(T);
 for(size_t t=0;t<T;++t)out.head_points.push_back(human_head_points(head,names,body.positions[t*J+hi],body.rotations[t*J+hi],body.rest_positions[hi],body.rest_positions[le],body.rest_positions[re]));
 return out;
}
HumanObjectTargets human_object_from_npz(const std::filesystem::path&motion,const std::filesystem::path&models,
 const ObjectGeometry&geometry,const std::array<HumanObjectHand,2>&hands,const HumanObjectRobot&robot,
 std::span<const std::string>names,const ObjectTrajectoryOptions&options,std::span<const Vec3>delta,std::span<const Pose>feedback,const ObjectFeedbackInput* computed_feedback){
 auto body=htmr::emr::load_motion_npz(motion,models);auto neutral=load_neutral_head(models/"smplx/SMPLX_NEUTRAL.npz");
 return human_object_targets(body,geometry,hands,robot,neutral.head,names,options,delta,feedback,computed_feedback);
}
}
