#include "object_parts.hpp"
#include "emr/human/scipy_math.hpp"
#include <libqhull_r/qhull_ra.h>
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
extern "C" {
void scipy_cblas_dgemm64_(int,int,int,int64_t,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
void scipy_cblas_dgemv64_(int,int,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
}
namespace htmr::emr {
namespace {
using V=Eigen::Vector3d;
using Plane=DexterousHandPlane;
double norm(const V&v){return std::sqrt((v[0]*v[0]+v[1]*v[1])+v[2]*v[2]);}
HandPoints unique(HandPoints v){
 for(const auto&p:v)if(!p.allFinite())throw std::invalid_argument("nonfinite convex part vertex");
 std::stable_sort(v.begin(),v.end(),[](const V&a,const V&b){for(int j=0;j<3;++j){if(a[j]<b[j])return true;if(a[j]>b[j])return false;}return false;});
 v.erase(std::unique(v.begin(),v.end(),[](const V&a,const V&b){return (a.array()==b.array()).all();}),v.end());return v;
}
std::vector<double> packed(const HandPoints&v){std::vector<double>x; x.reserve(v.size()*3);for(const auto&p:v)for(double a:p)x.push_back(a);return x;}
std::vector<double> packed(const std::vector<Plane>&p){std::vector<double>x;x.reserve(p.size()*4);for(const auto&e:p){for(double a:e.normal)x.push_back(a);x.push_back(e.offset);}return x;}
struct Qhull {
 qhT state; FILE*errors=nullptr;int status=0;
 Qhull(int dim,int n,double*data,std::string flags){
  errors=std::tmpfile();if(!errors)throw std::runtime_error("object parts Qhull diagnostic stream");
  qh_zero(&state,errors);status=qh_new_qhull(&state,dim,n,data,False,flags.data(),nullptr,errors);
 }
 ~Qhull(){qh_freeqhull(&state,!qh_ALL);int n,b;qh_memfreeshort(&state,&n,&b);std::fclose(errors);}
 Qhull(const Qhull&)=delete;
};
ReducedHandObjectPart hull(const HandPoints&v){
 if(v.size()<4||v.size()>INT_MAX)throw std::invalid_argument("convex part needs 4 distinct vertices within Qhull size limit");
 auto data=packed(v);Qhull context(3,int(v.size()),data.data(),"qhull Qt");qhT*qh=&context.state;
 if(context.status)throw std::runtime_error("object part ConvexHull failed: "+std::to_string(context.status));
 ReducedHandObjectPart out;facetT*facet;
 FORALLfacets {out.planes.push_back({V(facet->normal[0],facet->normal[1],facet->normal[2]),facet->offset});}
 std::vector<int> ids;vertexT*vertex;FORALLvertices{ids.push_back(qh_pointid(qh,vertex->point));}
 std::sort(ids.begin(),ids.end());for(int id:ids)out.hull_vertices.push_back(v[id]);return out;
}
std::vector<Plane> merged(const std::vector<Plane>&eq){
 // Equivalent greedy index-order merge. The original stable-sort acceleration
 // only finds pairs; its retained order is the original Qhull facet order.
 std::vector<Plane> out;std::vector<bool> keep(eq.size(),true);
 for(size_t i=0;i<eq.size();++i)if(keep[i]){
  out.push_back(eq[i]);for(size_t j=i+1;j<eq.size();++j){
   double d=std::abs(eq[i].offset-eq[j].offset);for(int k=0;k<3;++k)d=std::max(d,std::abs(eq[i].normal[k]-eq[j].normal[k]));
   if(d<1e-9)keep[j]=false;
  }
 }return out;
}
std::vector<int> farthest(const std::vector<Plane>&eq,int k){
 std::vector<int> out{0};std::vector<double>d(eq.size(),INFINITY);
 for(int step=1;step<std::min<int>(k,eq.size());++step){
  for(size_t j=0;j<eq.size();++j)d[j]=std::min(d[j],norm(eq[j].normal-eq[out.back()].normal));
  out.push_back(int(std::max_element(d.begin(),d.end())-d.begin()));
 }return out;
}
HandPoints intersections(const std::vector<Plane>&eq,const std::vector<int>&sel,const V&inner){
 std::vector<double>x;for(int i:sel){for(double a:eq[i].normal)x.push_back(a);x.push_back(eq[i].offset);}
 std::ostringstream flags;flags.imbue(std::locale::classic());flags<<"qhull H"<<std::setprecision(17)<<inner[0]<<','<<inner[1]<<','<<inner[2];
 Qhull context(4,int(sel.size()),x.data(),flags.str());qhT*qh=&context.state;
 if(context.status)throw std::runtime_error("HalfspaceIntersection failed");
 HandPoints points;facetT*facet;FORALLfacets{
  V v;for(int j=0;j<3;++j)v[j]=-facet->normal[j]/facet->offset+inner[j];points.push_back(v);
 }return points;
}
std::vector<double> plane_values(const HandPoints&v,const std::vector<Plane>&eq){
 const auto x=packed(v),p=packed(eq);std::vector<double>out(v.size()*eq.size());
 if(!v.empty()&&!eq.empty())scipy_cblas_dgemm64_(101,111,112,v.size(),eq.size(),3,1.,x.data(),3,p.data(),4,0.,out.data(),eq.size());
 for(size_t i=0;i<v.size();++i)for(size_t j=0;j<eq.size();++j)out[i*eq.size()+j]+=eq[j].offset;
 return out;
}
std::pair<V,double> sphere(const HandPoints&v){
 V lo=v.front(),hi=lo;for(const V&p:v)for(int j=0;j<3;++j){lo[j]=std::min(lo[j],p[j]);hi[j]=std::max(hi[j],p[j]);}
 V c=.5*(lo+hi);double radius=0;for(const V&p:v)radius=std::max(radius,norm(p-c));return {c,radius};
}
V einsum(const Eigen::Matrix4d&p,const V&v){
 // NumPy's contiguous three-lane sum pairs 0/2 before 1, then adds
 // to its zero-initialized output (including the sign of an exact zero).
 V out;for(int i=0;i<3;++i)out[i]=0.+detail::numpy_einsum3(p(i,0),p(i,1),p(i,2),v[0],v[1],v[2]);return out;
}
void validate(const std::vector<HandObjectConvexBody>&bodies,size_t frames,const std::vector<HandPoints>&human,const HandObjectPartsOptions&o){
 if(bodies.empty())throw std::invalid_argument("no object bodies");
 if(o.max_planes<=0||o.max_planes>INT_MAX/4)throw std::invalid_argument("positive bounded max_planes required");
 if(o.near_hand_m&&!std::isfinite(*o.near_hand_m))throw std::invalid_argument("nonfinite near_hand_m");
 if(!human.empty()&&human.size()!=frames)throw std::invalid_argument("object parts human frame count");
 for(const auto&h:human)for(const V&v:h)if(!v.allFinite())throw std::invalid_argument("nonfinite human vertex");
 for(const auto&body:bodies){
  if(!body.poses.empty()&&body.poses.size()!=frames)throw std::invalid_argument("object parts pose frame count");
  for(const auto&p:body.poses)if(!p.allFinite())throw std::invalid_argument("nonfinite object pose");
 }
}
}
ReducedHandObjectPart reduce_hand_object_part(const HandPoints&vertices,int max_planes){
 if(max_planes<=0)throw std::invalid_argument("positive max_planes required");
 auto out=hull(unique(vertices));const auto full=merged(out.planes);out.planes=full;
 if(int(full.size())<=max_planes)return out;
 V inner=V::Zero();for(const V&p:out.hull_vertices)for(int j=0;j<3;++j)inner[j]+=p[j];inner/=double(out.hull_vertices.size());
 auto sel=farthest(full,std::max(8,max_planes/2));double error=INFINITY;
 while(true){
  std::vector<double>viol;bool valid=true;
  try{viol=plane_values(intersections(full,sel,inner),full);if(viol.empty())throw std::runtime_error("empty halfspace intersection");error=std::max(0.,*std::max_element(viol.begin(),viol.end()));}
  catch(const std::runtime_error&){valid=false;}
  if(int(sel.size())>=max_planes||error<=1e-6)break;
  int next=-1;
  if(!valid){
   for(int i:farthest(full,int(sel.size())+1))if(std::find(sel.begin(),sel.end(),i)==sel.end()){next=i;break;}
   if(next<0)for(size_t i=0;i<full.size();++i)if(std::find(sel.begin(),sel.end(),int(i))==sel.end()){next=int(i);break;}
  }else{
   next=int(std::max_element(viol.begin(),viol.end())-viol.begin())%int(full.size());
   if(std::find(sel.begin(),sel.end(),next)!=sel.end())break;
  }
  if(next<0)throw std::runtime_error("object part reduction exhausted facets");sel.push_back(next);
 }
 out.planes.clear();for(int i:sel)out.planes.push_back(full[i]);out.reduction_error=error;return out;
}
std::vector<DexterousHandFrame> prepare_hand_convex_parts(const std::vector<HandObjectConvexBody>&bodies,size_t T,const std::vector<HandPoints>&human,const HandObjectPartsOptions&o,HandObjectPartsTrace*trace){
 validate(bodies,T,human,o);HandObjectPartsTrace info;HandPoints all;int part_id=0;
 const size_t H=o.max_planes;
 for(size_t b=0;b<bodies.size();++b){
  info.decomposed_vertices.push_back(bodies[b].parts);
  for(const auto&part:bodies[b].parts){
   const int id=part_id++;auto v=unique(part);if(v.size()<4)continue;
   auto r=reduce_hand_object_part(v,o.max_planes);
   if(r.planes.size()>H)throw std::invalid_argument("reduced planes exceed original padding capacity");
   auto[c,rad]=sphere(r.hull_vertices);info.part_centers.push_back(c);info.part_radii.push_back(rad);
   const auto val=plane_values(r.hull_vertices,r.planes);std::vector<double>width(H,INFINITY);
   for(size_t j=0;j<r.planes.size();++j){width[j]=-INFINITY;for(size_t i=0;i<r.hull_vertices.size();++i)width[j]=std::max(width[j],-val[i*r.planes.size()+j]);}
   info.plane_widths.push_back(std::move(width));all.insert(all.end(),r.hull_vertices.begin(),r.hull_vertices.end());
   info.body_ids.push_back(int(b));info.part_ids.push_back(id);info.reduced.push_back(std::move(r));
  }
 }
 if(info.reduced.empty())throw std::invalid_argument("no convex part with at least 4 distinct vertices");
 const auto[center,radius]=sphere(all);const size_t P=info.reduced.size();
 if(P>size_t(INT_MAX)/H)throw std::length_error("too many object planes");
 std::vector<DexterousHandFrame>result(T);
 for(size_t t=0;t<T;++t){
  auto&f=result[t];f.targets.has_object=1.;f.object_parts=Eigen::VectorXd::Ones(P);f.object_planes.reserve(P*H);HandPoints centres;
  for(size_t k=0;k<P;++k){
   const auto&body=bodies[info.body_ids[k]];const Eigen::Matrix4d pose=body.poses.empty()?Eigen::Matrix4d::Identity():body.poses[t];
   auto eq=info.reduced[k].planes;eq.resize(H,{V::Zero(),-1e3});std::vector<double>nw(H*3),off(H);
   if(bodies.size()==1){
    double R[9];for(int i=0;i<3;++i)for(int j=0;j<3;++j)R[3*i+j]=pose(i,j);
    const auto e=packed(eq);scipy_cblas_dgemm64_(101,111,112,H,3,3,1.,e.data(),4,R,3,0.,nw.data(),3);
    V origin=pose.topRightCorner<3,1>();scipy_cblas_dgemv64_(101,111,H,3,1.,nw.data(),3,origin.data(),1,0.,off.data(),1);
   }else for(size_t h=0;h<H;++h){
    V n=einsum(pose,eq[h].normal);for(int j=0;j<3;++j)nw[3*h+j]=n[j];off[h]=0.+detail::numpy_einsum3(n[0],n[1],n[2],pose(0,3),pose(1,3),pose(2,3));
   }
   for(size_t h=0;h<H;++h)f.object_planes.push_back({V(nw[3*h],nw[3*h+1],nw[3*h+2]),eq[h].offset<=-1e3+1e-9?-1e3:eq[h].offset-off[h]});
   centres.push_back(einsum(pose,info.part_centers[k])+pose.topRightCorner<3,1>());
  }
  if(bodies.size()==1){const auto&body=bodies[0];const Eigen::Matrix4d pose=body.poses.empty()?Eigen::Matrix4d::Identity():body.poses[t];f.object_center=einsum(pose,center)+pose.topRightCorner<3,1>();f.object_radius=radius;}
  else {
   V lo=V::Constant(INFINITY),hi=V::Constant(-INFINITY);
   for(size_t k=0;k<P;++k)for(int j=0;j<3;++j){lo[j]=std::min(lo[j],centres[k][j]-info.part_radii[k]);hi[j]=std::max(hi[j],centres[k][j]+info.part_radii[k]);}
   f.object_center=.5*(lo+hi);f.object_radius=0.;for(size_t k=0;k<P;++k)f.object_radius=std::max(f.object_radius,norm(centres[k]-f.object_center)+info.part_radii[k]);
  }
  if(o.near_hand_m&&!human.empty()&&!human[t].empty()){
   const auto val=plane_values(human[t],f.object_planes);
   for(size_t k=0;k<P;++k){double nearest=INFINITY;for(size_t v=0;v<human[t].size();++v){double peak=-INFINITY;for(size_t h=0;h<H;++h)peak=std::max(peak,val[v*P*H+k*H+h]);nearest=std::min(nearest,peak);}f.object_parts[k]=nearest<*o.near_hand_m?1.:0.;}
  }
 }
 if(trace)*trace=std::move(info);return result;
}
std::vector<DexterousHandFrame> prepare_hand_object_parts(const std::vector<HandObjectBody>&bodies,size_t T,const std::vector<HandPoints>&human,const HandObjectPartsOptions&o,HandObjectPartsTrace*trace){
 std::vector<HandObjectConvexBody>convex;convex.reserve(bodies.size());
 // Validate every body and temporal input before entering the external native
 // decomposer; errors must not partially run expensive decompositions.
 for(const auto&body:bodies){convex.push_back({body.convex_parts,body.poses});if(body.mesh.vertices.size()<4||body.mesh.faces.empty())throw std::invalid_argument("object mesh requires vertices and triangular faces");for(const V&p:body.mesh.vertices)if(!p.allFinite())throw std::invalid_argument("nonfinite object mesh vertex");for(const auto&face:body.mesh.faces)for(int j:face)if(j<0||size_t(j)>=body.mesh.vertices.size())throw std::invalid_argument("object mesh face index");}
 validate(convex,T,human,o);
 if(!(o.decomposition.threshold>0)||!std::isfinite(o.decomposition.threshold)||o.decomposition.resolution<=0||o.decomposition.mcts_iterations<=0)throw std::invalid_argument("invalid object CoACD options");
 for(size_t b=0;b<bodies.size();++b){
  if(!convex[b].parts.empty())continue;
  umr::ConvexMesh mesh;for(const V&p:bodies[b].mesh.vertices)mesh.vertices.push_back({p[0],p[1],p[2]});for(const auto&f:bodies[b].mesh.faces)mesh.faces.push_back({f[0],f[1],f[2]});
  const auto parts=umr::decompose_coacd(mesh,o.decomposition);if(parts.empty())throw std::runtime_error("CoACD returned no object parts");
  for(const auto&part:parts){HandPoints v;for(const auto&p:part.vertices)v.emplace_back(p[0],p[1],p[2]);convex[b].parts.push_back(std::move(v));}
 }
 return prepare_hand_convex_parts(convex,T,human,o,trace);
}
} // namespace htmr::emr
