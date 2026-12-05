#include "object_parts.hpp"
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
namespace {
template<class T>T read(std::istream&f){T x;f.read(reinterpret_cast<char*>(&x),sizeof(x));if(!f)throw std::runtime_error("truncated object parts fixture");return x;}
unsigned count(std::istream&f){auto n=read<uint32_t>(f);if(n>10000000)throw std::runtime_error("invalid fixture count");return n;}
Eigen::Vector3d vector(std::istream&f){Eigen::Vector3d v;for(auto&x:v)x=read<double>(f);return v;}
HandPoints points(std::istream&f){HandPoints p(count(f));for(auto&v:p)v=vector(f);return p;}
size_t values=0,mismatches=0;
void same(double x,double y,const char*what){++values;if(std::memcmp(&x,&y,8)){if(mismatches<12)std::cerr<<what<<" value="<<values<<" actual="<<std::hexfloat<<x<<" expected="<<y<<std::defaultfloat<<'\n';++mismatches;}}
void shape(bool ok){if(!ok)throw std::runtime_error("object parts fixture shape mismatch");}
void planes(std::istream&f,const std::vector<DexterousHandPlane>&p){for(const auto&e:p){for(int j=0;j<3;++j)same(e.normal[j],read<double>(f),"plane normal");same(e.offset,read<double>(f),"plane offset");}}
}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("expected original object-parts fixture");
 std::ifstream f(argv[1],std::ios::binary);char magic[4];f.read(magic,4);bool v2=std::memcmp(magic,"OPV2",4)==0;shape(f&&(v2||std::memcmp(magic,"OPV1",4)==0));
 const auto reductions=count(f);
 for(unsigned i=0;i<reductions;++i){auto v=points(f);int h=count(f);auto r=reduce_hand_object_part(v,h);shape(r.planes.size()==count(f));planes(f,r.planes);auto hv=points(f);shape(hv.size()==r.hull_vertices.size());for(size_t k=0;k<hv.size();++k)for(int j=0;j<3;++j)same(r.hull_vertices[k][j],hv[k][j],"hull vertex");same(r.reduction_error,read<double>(f),"reduction error");}
 const auto scenes=count(f);
 for(unsigned i=0;i<scenes;++i){
  const bool direct=v2&&count(f);
  unsigned B=count(f),T=count(f),H=count(f);double near=read<double>(f);unsigned V=count(f);
  std::vector<HandPoints> human(T,HandPoints(V));for(auto&frame:human)for(auto&v:frame)v=vector(f);
  std::vector<HandObjectBody> bodies(B);std::vector<std::vector<HandPoints>> original_parts(B);
  for(unsigned b=0;b<B;++b){auto&body=bodies[b];body.mesh.vertices=points(f);body.mesh.faces.resize(count(f));for(auto&face:body.mesh.faces)for(auto&j:face)j=read<int32_t>(f);body.poses.resize(count(f));for(auto&p:body.poses)for(int row=0;row<4;++row)for(int col=0;col<4;++col)p(row,col)=read<double>(f);original_parts[b].resize(count(f));for(auto&part:original_parts[b])part=points(f);}
  HandObjectPartsOptions o;o.max_planes=H;o.near_hand_m=near<0?std::nullopt:std::optional<double>(near);o.decomposition.preprocess_mode=2;
  // Supplied parts must replace decomposition of a different raw mesh while
  // retaining the original convex fixture's exact planes, poses and masks.
  if(direct)for(unsigned b=0;b<B;++b){bodies[b].convex_parts=original_parts[b];bodies[b].mesh.vertices={{0,0,0},{1,0,0},{0,1,0},{0,0,1}};bodies[b].mesh.faces={{0,2,1},{0,1,3},{0,3,2},{1,2,3}};}
  HandObjectPartsTrace trace;auto frames=prepare_hand_object_parts(bodies,T,human,o,&trace);
  shape(frames.size()==T&&trace.decomposed_vertices.size()==B);
  for(unsigned b=0;b<B;++b){shape(trace.decomposed_vertices[b].size()==original_parts[b].size());for(size_t p=0;p<original_parts[b].size();++p){shape(trace.decomposed_vertices[b][p].size()==original_parts[b][p].size());for(size_t v=0;v<original_parts[b][p].size();++v)for(int j=0;j<3;++j)same(trace.decomposed_vertices[b][p][v][j],original_parts[b][p][v][j],"CoACD vertex");}}
  unsigned P=count(f);shape(trace.reduced.size()==P);
  for(const auto&r:trace.reduced){auto eq=r.planes;eq.resize(H,{Eigen::Vector3d::Zero(),-1e3});planes(f,eq);}
  for(auto&w:trace.plane_widths){shape(w.size()==H);for(double x:w)same(x,read<double>(f),"plane width");}
  for(auto&r:trace.reduced)same(r.reduction_error,read<double>(f),"scene reduction error");
  for(auto&c:trace.part_centers)for(double x:c)same(x,read<double>(f),"part center");
  for(auto r:trace.part_radii)same(r,read<double>(f),"part radius");
  for(auto&frame:frames){shape(frame.object_planes.size()==size_t(P)*H&&frame.object_parts.size()==P);planes(f,frame.object_planes);for(double x:frame.object_parts)same(x,read<double>(f),"near mask");for(double x:frame.object_center)same(x,read<double>(f),"sphere center");same(frame.object_radius,read<double>(f),"sphere radius");shape(frame.targets.has_object==1.);}
  if(!v2&&i==0){shape(P>1); // A whole-object convex hull would fill the L-shaped notch.
   const Eigen::Vector3d notch(.045,.045,.015);double distance=INFINITY;
   for(unsigned p=0;p<P;++p){double peak=-INFINITY;for(unsigned h=0;h<H;++h){const auto&e=frames[0].object_planes[p*H+h];peak=std::max(peak,e.normal.dot(notch)+e.offset);}distance=std::min(distance,peak);}shape(distance>0.);
  }
 }
 shape(f.peek()==std::char_traits<char>::eof());
 auto rejects=[](auto call){try{call();}catch(const std::exception&){return;}throw std::runtime_error("invalid object input accepted");};
 rejects([]{prepare_hand_convex_parts({},1);});
 rejects([]{reduce_hand_object_part({Eigen::Vector3d::Zero()},32);});
 rejects([]{HandObjectBody b;b.mesh.vertices.resize(4,Eigen::Vector3d::Zero());b.mesh.faces.push_back({0,1,4});prepare_hand_object_parts({b},1);});
 rejects([]{HandObjectConvexBody b;b.poses.resize(2,Eigen::Matrix4d::Identity());prepare_hand_convex_parts({b},1);});
 rejects([]{HandObjectConvexBody b;b.parts={{{0,0,0},{1,0,0},{0,1,0},{1,1,0}}};prepare_hand_convex_parts({b},1);});
 std::cout<<"reductions="<<reductions<<" scenes="<<scenes<<" values="<<values<<" bit_mismatches="<<mismatches<<'\n';return mismatches?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
