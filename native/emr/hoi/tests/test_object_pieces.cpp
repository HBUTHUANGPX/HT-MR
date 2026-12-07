#include "object_pieces.hpp"
#include "pad_geometry.hpp"
#include <fstream>
#include <iostream>
#include <bit>
#include <stdexcept>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=5)throw std::runtime_error("original fixture required");std::ifstream f(argv[1]);
 size_t nv,nf;f>>nv>>nf;HandObjectBody b;
 for(size_t i=0;i<nv;++i){Vec3 p;f>>p[0]>>p[1]>>p[2];b.mesh.vertices.push_back(p);}
 for(size_t i=0;i<nf;++i){Eigen::Vector3i p;f>>p[0]>>p[1]>>p[2];b.mesh.faces.push_back(p);}
 auto r=prepare_hoi_object_pieces({b},false,true,{});
 size_t np;f>>np;if(r.raw.size()!=1||r.raw[0].size()!=np||np<=1)throw std::runtime_error("raw decomposition missing");
 size_t count=0;for(size_t k=0;k<np;++k){size_t n;f>>n;if(r.raw[0][k].size()!=n)throw std::runtime_error("part vertices count");for(size_t i=0;i<n;++i)for(int j=0;j<3;++j){double x;f>>x;++count;if(std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(r.raw[0][k][i][j]))throw std::runtime_error("CoACD original bytes");}}
 if(!f)throw std::runtime_error("fixture truncated");
 if(r.pads!=r.raw||r.head.decomposition!=r.raw||r.head.open_cavity)throw std::runtime_error("closed routing");
 std::ifstream branch(argv[2]);size_t cases;branch>>cases;
 auto read_points=[&](){size_t n;branch>>n;Points p(n);for(auto&v:p)for(int j=0;j<3;++j)branch>>v[j];return p;};
 auto exact=[](const Points&a,const Points&b){if(a.size()!=b.size())throw std::runtime_error("branch count");for(size_t i=0;i<a.size();++i)for(int j=0;j<3;++j)if(std::bit_cast<uint64_t>(a[i][j])!=std::bit_cast<uint64_t>(b[i][j]))throw std::runtime_error("branch original bytes");};
 for(size_t c=0;c<cases;++c){int open;branch>>open;auto v=read_points();size_t n;branch>>n;std::vector<Points>parts;for(size_t i=0;i<n;++i)parts.push_back(read_points());auto selected=hoi_head_object_pieces(v,parts,open);branch>>n;if(selected.size()!=n)throw std::runtime_error("head selection");for(const auto&p:selected)exact(p,read_points());}
 HandCavitySolid solid;branch>>solid.shape[0]>>solid.shape[1]>>solid.shape[2];branch>>solid.origin[0]>>solid.origin[1]>>solid.origin[2]>>solid.pitch;solid.depth.resize(solid.shape.prod());for(auto&d:solid.depth)branch>>d;
 branch>>cases;for(size_t c=0;c<cases;++c){double mm;size_t n;branch>>mm>>n;auto open=prepare_hoi_object_pieces({b},true,true,{},mm,32,solid);
  if(open.pads[0].size()!=np+n)throw std::runtime_error("surface cavity append");for(size_t i=0;i<n;++i)exact(open.pads[0][np+i],read_points());
  if(!open.head.open_cavity||open.head.decomposition.size()!=1||open.head.decomposition[0].size()!=1)throw std::runtime_error("head open single hull");exact(open.head.decomposition[0][0],b.mesh.vertices);
 }
 auto articulated=prepare_hoi_object_pieces({b,b},true,true,{},0,32,solid);if(articulated.pads!=articulated.raw)throw std::runtime_error("articulated plug forbidden");
 if(!branch)throw std::runtime_error("branch fixture truncated");
 auto robot=RobotKinematics::from_urdf(argv[3],{"r","l"});BodyStageBindings binding;
 binding.default_q=Vector::Zero(robot.nq());binding.default_q[3]=1;binding.finger_joints={0,1};binding.wrist_links={"root","root"};binding.hand_links={std::vector<std::string>{"right"},std::vector<std::string>{"left"}};
 SphereCollisionGeometry collision;collision.spheres={{"right",Vec3(0,0,.1),.01},{"left",Vec3(0,0,.1),.02}};
 std::vector<BodyStageFrame> frames(1);frames[0].fingers=Vector::Zero(2);MeshClip mesh;mesh.object_poses={Pose::Identity()};for(int i=0;i<3;++i)mesh.parts.push_back({b.mesh.vertices,mesh.object_poses});
 auto pad=prepare_hoi_pad_geometry(robot,binding,collision,frames,mesh,32,{r.pads[0],r.pads[0],r.pads[0]});
 std::ifstream pf(argv[4]);size_t pc,hc;pf>>pc>>hc;if(pc!=pad.planes.size())throw std::runtime_error("pad piece count");for(int actual:pad.owners){int owner;pf>>owner;if(owner!=actual)throw std::runtime_error("pad owner");}
 size_t plane_values=0;for(const auto&e:pad.planes)for(size_t i=0;i<hc;++i)for(int j=0;j<4;++j){double x;pf>>x;++plane_values;if(std::bit_cast<uint64_t>(x)!=std::bit_cast<uint64_t>(e(i,j)))throw std::runtime_error("original pad planes bytes");}if(!pf)throw std::runtime_error("pad fixture truncated");
 std::cout<<"original pad planes exact values="<<plane_values<<" owner count="<<pc<<"\n";
 HandPipelineResult h;h.keypoint_result.emplace();if(hoi_hand_feasible_frames(h,true).kind!=umr::Value::Kind::Null)throw std::runtime_error("keypoints null");
 h.raw_frames.resize(3);h.raw_frames[0].solve.result.evaluation.violation=-1;h.raw_frames[1].solve.result.evaluation.violation=0;h.raw_frames[2].solve.result.evaluation.violation=1;
 if(hoi_hand_feasible_frames(h,false).real!=2./3.)throw std::runtime_error("raw flags");
 h.polished_frames.resize(3);if(hoi_hand_feasible_frames(h,false).real!=2./3.)throw std::runtime_error("polished must not replace raw log");
 std::cout<<"raw CoACD original exact values="<<count<<" parts="<<np<<" and feasibility branches passed\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
