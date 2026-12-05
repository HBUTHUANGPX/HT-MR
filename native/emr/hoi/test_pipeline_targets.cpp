#include "pipeline_targets.hpp"
#include "pipeline_config.hpp"
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("fixture config root required");std::ifstream f(argv[1]);int T,J;f>>T>>J;
 HumanMotion b;b.human_model="smplx";b.joint_names.resize(J);for(auto&n:b.joint_names)f>>n;b.parents.assign(J,-1);b.rest_positions.assign(J,Vec3::Zero());b.positions.resize(T*J);b.rotations.resize(T*J);
 for(auto&p:b.positions)for(int k=0;k<3;++k)f>>p[k];for(auto&r:b.rotations)for(int i=0;i<3;++i)for(int j=0;j<3;++j)f>>r(i,j);Mat3 offset;for(int i=0;i<3;++i)for(int j=0;j<3;++j)f>>offset(i,j);
 CombinedHoiRobot robot;robot.hand_name="sharpa_wave";robot.body_name="unitree_g1";robot.hand_joints={std::vector<std::string>{"right_a","right_b"},std::vector<std::string>{"left_a","left_b"}};
 std::vector<std::string> hand{"right_b","right_a"},body{"left_knee_joint","left_b","right_a","right_knee_joint","left_a","right_b"};
 Vector lo=Vector::Constant(6,-.2),hi=Vector::Constant(6,1.8);lo[3]=.1;hi[3]=2.;
 auto cfg=load_hoi_pipeline_config(argv[2],robot);HumanObjectTargets target;target.scene.scale=.713;target.human_leg=.8;target.ankle_height=.1;target.arm_directions.resize(T);
 std::array<Matrix,2> floating{Matrix::Zero(T,8),Matrix::Zero(T,8)};
 for(int side=0;side<2;++side){auto&p=target.object.hands[side];p.target.assign(T,Pose::Identity());p.near=p.smoothed=p.target;p.weight=Vector::Constant(T,.4+side*.2);p.blend=Vector::Constant(T,side?.8:.1);p.contact_blend=Vector::Constant(T,side?.5:.0);floating[side].col(6).setConstant(side?9.:.3);floating[side].col(7).setConstant(side?-.8:.5);}
 const auto result=make_hoi_body_targets(b,target,floating,robot,hand,body,lo,hi,offset,cfg,Vector::Ones(T));
 if(result.finger_columns!=std::vector<int>{1,2,4,5})throw std::runtime_error("finger column order");
 for(const auto&fr:result.raw.targets){Vector expected(4);expected<<1.8,.5,-.2,.3;if(!(fr.fingers.array()==expected.array()).all())throw std::runtime_error("side/name mapped finger values or limits");if(fr.palm_weights[0]!=.4||fr.palm_weights[1]!=(.4+.2)||!fr.knee_flex||!fr.hip_xy||!fr.elbow_torso||!fr.head_still_human)throw std::runtime_error("missing full target channels");}
 auto broken=floating;broken[1].conservativeResize(T-1,8);bool rejected=false;try{make_hoi_body_targets(b,target,broken,robot,hand,body,lo,hi,offset,cfg,Vector::Ones(T));}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("frame truncation accepted");
 std::cout<<"HOI target assembly: side/name mapping, clipping, enabled posture channels and frame validation passed\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
