#include "hand_model.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc,char** argv){try{
 if(argc!=2)throw std::runtime_error("URDF argument");
 DexterousHandGeometry g;g.link_names={"root","finger"};g.joint_names={"slide"};
 DexterousHandPad pad;pad.link=1;pad.palmar={0,0,1};pad.axis={1,0,0};
 pad.samples={{{0,0,0},{0,0,1},Eigen::Matrix3d::Zero(),true,true},{{.01,0,0},{0,0,1},Eigen::Matrix3d::Zero(),true,true}};g.pads={pad};
 g.surface={{1,{0,0,0}},{1,{.01,0,0}},{1,{.02,0,0}}};
 g.palm_planes={{{1,0,0},0}};g.palm_coarse_planes=g.palm_planes;g.palm_candidates=1;
 g.palm_tests={{1,0,{{.02,0,0}},{{.01,0,0}}}};
 DexterousHandModel m(g,argv[1],2);DexterousHandFrame f;
 f.targets.previous_q=f.targets.prior_q=Eigen::VectorXd::Zero(7);f.targets.prior_joint_weight=Eigen::VectorXd::Zero(1);
 DexterousRowPad t;t.anchor={.009,0,0};t.direction={0,0,1};t.previous={0,0,0};t.alpha=0;f.targets.pads={t};f.psi={{0,0,0}};
 f.object_planes={{{1,0,0},-.015},{{-1,0,0},-.001}};f.object_parts=Eigen::VectorXd::Ones(1);f.object_radius=1;f.targets.has_object=1;f.near_mm=.5;f.near_count=2;f.active_pads=1;f.cull_k=1;
 auto x=Eigen::VectorXd::Zero(8).eval();x[3]=1;
 auto p=m.prepare(x,f);
 if(p.selected.size()!=1||p.selected[0]!=1||p.rows.links.size()!=2||p.rows.palm.size()!=1)throw std::runtime_error("native model did not select/prepare");
 if(std::abs(p.rows.palm[0].point.x()-.02)>1e-14||p.rows.object.size()!=2||p.rows.object[0].point.x()!=0||p.rows.object[1].point.x()!=.01)throw std::runtime_error("dense near ordering/coarse palm");
 if(p.all_depths_mm.size()!=3||std::abs(p.all_depths_mm[0]-1)>1e-12||std::abs(p.all_depths_mm[1]-5)>1e-12)throw std::runtime_error("complete native hull depths");
 // More near samples than K: deepest first, stable first index on ties.
 f.near_count=1;p=m.prepare(x,f);if(p.rows.object[0].point.x()!=.01)throw std::runtime_error("deepest near sample");
 // Global palm refinement when coarse gap < 8 mm.
 x[7]=-.015;p=m.prepare(x,f);if(p.rows.palm[0].point.x()!=.01)throw std::runtime_error("palm refinement");
 std::cout<<"native hand FK/selection tests passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
