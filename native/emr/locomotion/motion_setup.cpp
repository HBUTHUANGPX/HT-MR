#include "motion_setup.hpp"
#include "scaling.hpp"
#include <Eigen/Geometry>
namespace htmr::emr {
namespace {
using V=umr::Value;const V&g(const V&v,const char*k){auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("missing motion config ")+k);return *p;}
double num(const V&v){return v.kind==V::Kind::Float?v.real:std::stod(v.text);}
std::vector<std::string> strings(const V&v){if(v.kind==V::Kind::String)return {v.text};std::vector<std::string>out;for(auto&x:v.items)out.push_back(x.text);return out;}
std::vector<HumanChain> chains(const V&v){std::vector<HumanChain>out;for(auto&c:v.items){HumanChain chain;for(auto&p:c.items)chain.push_back(strings(p));out.push_back(chain);}return out;}
Eigen::Matrix3d scipy_quat_matrix(const Eigen::Quaterniond&q){double x=q.x(),y=q.y(),z=q.z(),w=q.w();double x2=x*x,y2=y*y,z2=z*z,w2=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;Eigen::Matrix3d R;R<<((x2-y2)-z2)+w2,2*(xy-zw),2*(xz+yw),2*(xy+zw),((-x2+y2)-z2)+w2,2*(yz-xw),2*(xz-yw),2*(yz+xw),((-x2-y2)+z2)+w2;return R;}
Eigen::Vector3d vec(const V&v){return {num(v.items.at(0)),num(v.items.at(1)),num(v.items.at(2))};}
}
HumanFrameOptions configure_human_frames(const HumanMotion&m,const RobotKinematics&r,const V&cfg,const V&robot,const EngineSettings&engine){
 HumanFrameOptions out;auto&o=out.prepared;o.fps=m.fps;o.no_slip=!engine.feet.empty();o.root_smoothing=engine.trajectory.smooth.accel_weight.head(3).maxCoeff()>0;
 const auto&frames=g(cfg,"frames");for(std::size_t i=0;i<frames.items.size();++i){const auto&f=frames.items[i];out.pose_names.push_back(g(f,"human").text);const auto&rotation=g(f,"human_rot");out.rotation_names.push_back(rotation.kind==V::Kind::Null?g(f,"human").text:rotation.text);auto mode=g(f,"position").text;if(mode=="root")o.root=i;const auto&q=g(f,"rot_offset_wxyz").items;Eigen::Quaterniond quat(num(q[0]),num(q[1]),num(q[2]),num(q[3]));quat.normalize();o.targets.push_back({mode=="root"?PositionMode::Root:mode=="leg"?PositionMode::Leg:PositionMode::Upper,scipy_quat_matrix(quat)});}
 const auto&sc=g(cfg,"scaling");auto hips=strings(g(sc,"hip_center"));for(auto&h:hips){auto it=std::find(out.pose_names.begin(),out.pose_names.end(),h);if(it==out.pose_names.end()){o.hips.push_back(out.pose_names.size());out.pose_names.push_back(h);out.rotation_names.push_back(h);}else o.hips.push_back(it-out.pose_names.begin());}
 Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q[2]=num(g(robot,"default_base_height"));q[3]=1.;auto pose=r.forward(q);
 auto point=[&](const std::vector<std::string>&names){Eigen::Vector3d p=Eigen::Vector3d::Zero();for(auto&n:names)p+=r.frame(pose,n).topRightCorner<3,1>();return Eigen::Vector3d(p/static_cast<double>(names.size()));};
 auto root=r.frame(pose,g(robot,"root_link").text);o.root_offset=root.topLeftCorner<3,3>().transpose()*(root.topRightCorner<3,1>()-point(strings(g(sc,"robot_hip_center"))));
 auto length=[&](const V&v){double total=0.;for(auto&chain:chains(v)){double l=0.;for(std::size_t i=1;i<chain.size();++i)l+=(point(chain[i])-point(chain[i-1])).norm();total+=l;}return total/static_cast<double>(v.items.size());};
 const auto&floor=g(cfg,"floor");auto cp=clip_params(m,length(g(g(sc,"leg"),"robot")),length(g(g(sc,"upper"),"robot")),num(g(robot,"ankle_height")),chains(g(g(sc,"leg"),"human")),chains(g(g(sc,"upper"),"human")),strings(g(floor,"human_ankles")));o.scale=cp.scale;out.clip=cp;
 o.sigma_position=num(g(cfg,"sigma_pos"));o.sigma_rotation=num(g(cfg,"sigma_rot"));const auto&cl=g(cfg,"contact_lock");out.contact_enabled=g(cl,"enabled").truth();out.ankles=strings(g(cl,"ankles"));out.toes=strings(g(cl,"toes"));out.floor_percentile=num(g(cl,"floor_percentile"));out.height_margin=num(g(cl,"height_margin"));out.speed_threshold=num(g(cl,"speed_thresh"));o.min_frames=num(g(cl,"min_frames"));o.blend_frames=num(g(cl,"blend_frames"));o.ramp_in_frames=num(g(cl,"ramp_in_frames"));o.target_lock_frames=num(g(cl,"target_lock_frames"));o.target_lock_settle=num(g(cl,"target_lock_settle"));for(auto&a:out.ankles){std::vector<int>idx;for(std::size_t i=0;i<out.pose_names.size();++i)if(out.pose_names[i]==a)idx.push_back(i);o.ankle_pose_indices.push_back(idx);}
 const auto&af=g(cfg,"arm_frames");const auto&rc=g(cfg,"rest_calibration");out.forward=vec(g(af,"forward"));out.blend_degrees=num(g(af,"blend_deg"));if(g(af,"enabled").truth())for(auto&c:g(af,"chains").items){ArmChainSpec a{c.items.at(0).text,c.items.at(1).text,c.items.at(2).text,{}};if(g(rc,"enabled").truth())if(auto*b=g(rc,"bones").find(a.shoulder))a.reference=vec(b->items.at(1));out.arms.push_back(a);}return out;
}
}
