#include "cavity_object_parts.hpp"
#include "geometry_backend.hpp"
#include <libqhull_r/qhull_ra.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <numeric>
#include <stdexcept>
extern "C" void scipy_cblas_dgemm64_(int,int,int,int64_t,int64_t,int64_t,double,const double*,int64_t,const double*,int64_t,double,double*,int64_t);
namespace htmr::emr {
namespace {
using I=Eigen::Vector3i;using V=Eigen::Vector3d;using Points=std::vector<I>;
using Rows=Eigen::Matrix<double,Eigen::Dynamic,3,Eigen::RowMajor>;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
size_t at(const I&n,const I&p){return (size_t(p[0])*n[1]+p[1])*n[2]+p[2];}
size_t volume(const I&n){size_t v=1;for(int j=0;j<3;++j){need(n[j]>0&&v<=SIZE_MAX/size_t(n[j]),"cavity part grid size");v*=n[j];}return v;}
// Preserve scipy ConvexHull vertex order (ascending input indices in 3D).
HandPoints hull_vertices(const HandPoints&p){
 std::vector<double>data;for(auto&v:p)for(double x:v)data.push_back(x);
 FILE*errors=std::tmpfile();if(!errors)throw std::runtime_error("cavity Qhull diagnostic stream");
 qhT state;qhT*qh=&state;qh_zero(qh,errors);char flags[]="qhull Qt";
 int code=qh_new_qhull(qh,3,int(p.size()),data.data(),False,flags,nullptr,errors);HandPoints out;
 if(!code){std::vector<int>ids;vertexT*vertex;FORALLvertices{ids.push_back(qh_pointid(qh,vertex->point));}std::sort(ids.begin(),ids.end());for(int id:ids)out.push_back(p[id]);}
 qh_freeqhull(qh,!qh_ALL);int a,b;qh_memfreeshort(qh,&a,&b);std::fclose(errors);
 if(code)throw std::runtime_error("cavity ConvexHull failed");return out;
}
std::vector<double> eval(const HandPoints&p,const std::vector<DexterousHandPlane>&planes){
 std::vector<double>x,e,out(p.size()*planes.size());for(auto&v:p)for(double a:v)x.push_back(a);for(auto&v:planes){for(double a:v.normal)e.push_back(a);e.push_back(v.offset);}
 if(!p.empty())scipy_cblas_dgemm64_(101,111,112,p.size(),planes.size(),3,1.,x.data(),3,e.data(),4,0.,out.data(),planes.size());
 for(size_t i=0;i<p.size();++i)for(size_t j=0;j<planes.size();++j)out[i*planes.size()+j]+=planes[j].offset;return out;
}
}
HandCavityParts prepare_hand_cavity_parts(const HandCavitySolid&s,const HandCavityPartsOptions&o){
 need(s.origin.allFinite()&&std::isfinite(s.pitch)&&s.pitch>0,"cavity part origin/pitch");need(o.step>0&&o.max_parts>0&&o.max_planes>0&&std::isfinite(o.min_depth_m),"cavity part options");need(s.depth.size()==volume(s.shape),"cavity depth dimensions");for(float v:s.depth)need(std::isfinite(v),"nonfinite cavity depth");
 HandCavityParts out;out.report.min_depth_mm=1000.*o.min_depth_m;I shape;for(int j=0;j<3;++j)shape[j]=1+(s.shape[j]-1)/o.step;size_t N=volume(shape);std::vector<float>depth(N);std::vector<uint8_t>core(N),seen(N),covered(N);size_t core_count=0;
 // NumPy weak Python scalar comparison casts the threshold to depth's float32.
 float threshold=float(o.min_depth_m+.003);for(int x=0;x<shape[0];++x)for(int y=0;y<shape[1];++y)for(int z=0;z<shape[2];++z){I p(x,y,z);size_t k=at(shape,p);depth[k]=s.depth[at(s.shape,p*o.step)];core[k]=depth[k]>threshold;core_count+=core[k];}
 if(!core_count)return out;
 std::vector<Points>components;
 for(int x=0;x<shape[0];++x)for(int y=0;y<shape[1];++y)for(int z=0;z<shape[2];++z){I p(x,y,z);size_t k=at(shape,p);if(!core[k]||seen[k])continue;Points component;std::deque<I>work{p};seen[k]=1;while(!work.empty()){I q=work.front();work.pop_front();component.push_back(q);for(int j=0;j<3;++j)for(int d:{-1,1}){I next=q;next[j]+=d;if(next[j]>=0&&next[j]<shape[j]){size_t id=at(shape,next);if(core[id]&&!seen[id]){seen[id]=1;work.push_back(next);}}}}std::sort(component.begin(),component.end(),[&](const I&a,const I&b){return at(shape,a)<at(shape,b);});components.push_back(std::move(component));}
 std::stable_sort(components.begin(),components.end(),[](const Points&a,const Points&b){return a.size()>b.size();});std::deque<Points>queue;for(auto&c:components)queue.push_back(std::move(c));
 const double pitch=s.pitch*o.step;const double padding=std::ceil(.006/pitch);need(padding<=double(INT_MAX/4),"cavity containment padding");const int pad=int(padding);
 while(!queue.empty()){
  Points idx=std::move(queue.front());queue.pop_front();if(idx.size()<64){++out.report.dropped_pieces;continue;}
  HandPoints pts;for(const I&i:idx)pts.push_back(s.origin+pitch*i.cast<double>());
  ReducedHandObjectPart reduced;
  try{auto hv=hull_vertices(pts);reduced=reduce_hand_object_part(hv,o.max_planes);}catch(const std::runtime_error&){++out.report.dropped_pieces;continue;}
  I lo=idx.front(),hi=lo;for(const I&i:idx){lo=lo.cwiseMin(i);hi=hi.cwiseMax(i);}lo.array()-=pad;hi.array()+=pad+1;
  HandPoints box;std::vector<I>indices;volume(hi-lo);for(int x=lo[0];x<hi[0];++x)for(int y=lo[1];y<hi[1];++y)for(int z=lo[2];z<hi[2];++z){I p(x,y,z);indices.push_back(p);box.push_back(s.origin+pitch*p.cast<double>());}
  auto values=eval(box,reduced.planes);bool inside=true;float min_depth=INFINITY;
  for(size_t k=0;k<box.size();++k){bool in=true;for(size_t h=0;h<reduced.planes.size();++h)if(values[k*reduced.planes.size()+h]>0.){in=false;break;}if(!in)continue;const I&p=indices[k];if((p.array()<0).any()||(p.array()>=shape.array()).any()){inside=false;break;}min_depth=std::min(min_depth,depth[at(shape,p)]);}
  if(inside&&min_depth>0){out.parts.push_back(std::move(reduced.hull_vertices));for(const I&i:idx)covered[at(shape,i)]=1;continue;}
  if(out.parts.size()+queue.size()+2>size_t(o.max_parts)){++out.report.dropped_pieces;continue;}
  V mean=V::Zero();for(const I&i:idx)for(int j=0;j<3;++j)mean[j]+=double(i[j]);mean/=double(idx.size());Rows centered(idx.size(),3);for(size_t i=0;i<idx.size();++i)for(int j=0;j<3;++j)centered(i,j)=double(idx[i][j])-mean[j];
  const auto axis=geometry_backend::principal_axis(geometry_backend::centered_gram(centered));auto projection=geometry_backend::project_rows(centered,axis);std::vector<double>sorted(projection.data(),projection.data()+projection.size());std::sort(sorted.begin(),sorted.end());size_t middle=sorted.size()/2;double cut=sorted.size()%2?sorted[middle]:(sorted[middle-1]+sorted[middle])*.5;
  size_t greater=0;for(double v:projection)greater+=v>cut;if(!greater||greater==idx.size()){++out.report.dropped_pieces;continue;}
  double lap=projection.maxCoeff()-projection.minCoeff()>6.*.006/pitch?.006/pitch:0.;Points a,b;for(size_t k=0;k<idx.size();++k){if(projection[k]>cut-lap)a.push_back(idx[k]);if(projection[k]<=cut+lap)b.push_back(idx[k]);}queue.push_back(std::move(a));queue.push_back(std::move(b));
 }
 out.report.parts=out.parts.size();out.report.covered=double(std::count(covered.begin(),covered.end(),uint8_t(1)))/double(core_count);return out;
}
std::vector<DexterousHandFrame> prepare_hand_convex_parts_with_cavities(const std::vector<HandObjectConvexBody>&bodies,size_t T,const std::vector<HandPoints>&human,const std::vector<std::optional<HandCavitySolid>>&solids,const HandObjectPartsOptions&o,const HandCavityPartsOptions&c,HandObjectPartsTrace*trace,std::vector<HandCavityPartsReport>*reports){
 need(solids.empty()||solids.size()==bodies.size(),"cavity solids/body count");std::vector<HandCavityPartsReport>report(bodies.size());auto convex=bodies;
 if(!solids.empty()&&((bodies.size()==1&&!c.articulated)||c.allow_articulated))for(size_t b=0;b<bodies.size();++b)if(solids[b]){
  auto options=c;options.max_planes=o.max_planes;auto plug=prepare_hand_cavity_parts(*solids[b],options);report[b]=plug.report;
  convex[b].parts.insert(convex[b].parts.end(),plug.parts.begin(),plug.parts.end());
 }
 auto frames=prepare_hand_convex_parts(convex,T,human,o,trace);if(reports)*reports=std::move(report);return frames;
}
std::vector<DexterousHandFrame> prepare_hand_object_parts_with_cavities(const std::vector<HandObjectBody>&bodies,size_t T,const std::vector<HandPoints>&human,const std::vector<std::optional<HandCavitySolid>>&solids,const HandObjectPartsOptions&o,const HandCavityPartsOptions&c,HandObjectPartsTrace*trace,std::vector<HandCavityPartsReport>*reports){
 need(solids.empty()||solids.size()==bodies.size(),"cavity solids/body count");bool enabled=!solids.empty()&&((bodies.size()==1&&!c.articulated)||c.allow_articulated);
 if(!enabled){if(reports)reports->assign(bodies.size(),{});return prepare_hand_object_parts(bodies,T,human,o,trace);}
 HandObjectPartsTrace raw;auto frames=prepare_hand_object_parts(bodies,T,human,o,&raw);std::vector<HandObjectConvexBody>convex(bodies.size());
 for(size_t b=0;b<bodies.size();++b)convex[b]={std::move(raw.decomposed_vertices[b]),bodies[b].poses};
 return prepare_hand_convex_parts_with_cavities(convex,T,human,solids,o,c,trace,reports);
}
}
