#include "smooth_targets.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("fixture required");std::ifstream f(argv[1]);int T,J;f>>T>>J;if(!f||T<2||J<1)throw std::runtime_error("invalid fixture");
 HumanMotion b;b.human_model="smplx";b.joint_names.resize(J);for(auto&n:b.joint_names)f>>n;
 b.parents.assign(J,-1);b.rest_positions.assign(J,Eigen::Vector3d::Zero());
 b.positions.resize(T*J);b.rotations.resize(T*J);for(auto&p:b.positions)for(int k=0;k<3;++k)f>>p[k];
 for(auto&r:b.rotations)for(int i=0;i<3;++i)for(int j=0;j<3;++j)f>>r(i,j);
 Eigen::Matrix3d off;for(int i=0;i<3;++i)for(int j=0;j<3;++j)f>>off(i,j);
 auto out=hoi_smooth_targets(b,.713,off,Eigen::Vector2d(-.2,.1),Eigen::Vector2d(1.8,2.),2.,.05,.10);
 size_t total=0,bad=0;auto check=[&](double x){double y;f>>y;if(!f)throw std::runtime_error("truncated fixture");++total;if(std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(y)){if(bad<8)std::cerr<<"mismatch "<<total<<" "<<std::hexfloat<<x<<" "<<y<<'\n';++bad;}};
 for(auto&p:out.hip_xy)for(int k=0;k<2;++k)check(p[k]);for(auto&p:out.knee_flex)for(int k=0;k<2;++k)check(p[k]);
 for(double w:out.head_still_weight)check(w);for(auto&a:out.elbow_directions)for(auto&p:a)for(int k=0;k<3;++k)check(p[k]);
 for(auto&r:out.elbow_torso)for(int i=0;i<3;++i)for(int j=0;j<3;++j)check(r(i,j));
 std::cout<<"smooth targets exact="<<total-bad<<'/'<<total<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
