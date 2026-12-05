#include "hand_model.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V3=Eigen::Vector3d;using Vec=Eigen::VectorXd;
void need(bool ok,const char* s){if(!ok)throw std::invalid_argument(s);}
V3 world(const DexterousRowLink& l,const V3& p){
 // Batched surface_world dot_general contracts from +0 before translation.
 V3 v=V3::Zero();
 for(int i=0;i<3;++i)for(int k=0;k<3;++k)v[i]=std::fma(l.rotation(i,k),p[k],v[i]);
 return v+l.position;
}
std::pair<double,int> plane_max(const V3& p,const std::vector<DexterousHandPlane>& planes,int begin,int end){
 double v=-std::numeric_limits<double>::infinity();int idx=begin;
 for(int i=begin;i<end;++i){const double z=p.dot(planes[i].normal)+planes[i].offset;if(z>v){v=z;idx=i;}}
 return {v,idx};
}
std::pair<double,int> object_value(const V3& x,const DexterousHandFrame& f){
 const int per=static_cast<int>(f.object_planes.size()/f.object_parts.size());
 double best=std::numeric_limits<double>::infinity();int plane=plane_max(x,f.object_planes,0,per).second;
 for(int p=0;p<f.object_parts.size();++p){const auto [v,i]=plane_max(x,f.object_planes,p*per,(p+1)*per);
  if(f.object_parts[p]>0&&v<best){best=v;plane=i;}}
 return {best,plane};
}
std::vector<int> ordered(const std::vector<double>& a,bool descending=false){
 std::vector<int> idx(a.size());std::iota(idx.begin(),idx.end(),0);
 std::stable_sort(idx.begin(),idx.end(),[&](int i,int j){return descending?a[i]>a[j]:a[i]<a[j];});return idx;
}
template<class T>void read(std::istream& f,T& v){f>>v;need(bool(f),"hand data: truncated input");}
template<class D>void values(std::istream& f,Eigen::MatrixBase<D>& v){for(int i=0;i<v.rows();++i)for(int j=0;j<v.cols();++j)read(f,v(i,j));}
int count(std::istream& f){int n;read(f,n);need(n>=0&&n<=20000000,"hand data: invalid count");return n;}
DexterousHandPlane plane(std::istream& f){DexterousHandPlane p;values(f,p.normal);read(f,p.offset);return p;}
}
DexterousHandModel::DexterousHandModel(DexterousHandGeometry g,const std::string& urdf,int cluster_size)
    :geometry_(std::move(g)),robot_(RobotKinematics::from_urdf(urdf,geometry_.joint_names)){
 const auto& d=geometry_;const int L=static_cast<int>(d.link_names.size());
 auto valid_link=[&](int i){need(i>=0&&i<L,"hand geometry: link index");};
 need(!d.surface.empty()&&!d.palm_planes.empty()&&!d.palm_coarse_planes.empty()&&!d.palm_tests.empty(),"hand geometry: missing surface/palm");valid_link(d.palm_link);
 std::map<std::string,const RobotJoint*> parents;for(const auto& j:robot_.joints())parents[j.child]=&j;
 for(const auto& name:d.link_names){std::string body=name;
  while(body!=robot_.root_link()){need(parents.contains(body),"hand geometry: unknown URDF link");const auto& j=*parents.at(body);if(j.type!=RobotJoint::Fixed)break;body=j.parent;}
  body_links_.push_back(body);
 }
 for(const auto& p:d.pads){valid_link(p.link);need(!p.samples.empty(),"hand geometry: empty pad");bool valid=false;for(const auto& s:p.samples)valid|=s.solver_valid;need(valid,"hand geometry: no solver-valid sample");}
 for(const auto& t:d.tips)valid_link(t.link);
 for(const auto& c:d.capsules)valid_link(c.link);
 for(const auto& p:d.palm_tests){valid_link(p.link);need(!p.axis.empty()&&d.palm_candidates>0&&d.palm_candidates<=static_cast<int>(p.points.size()),"hand geometry: palm candidate count");}
 std::vector<V3> points;std::vector<int> links;std::map<int,std::vector<V3>> bylink;
 for(const auto& p:d.surface){valid_link(p.link);points.push_back(p.point);links.push_back(p.link);bylink[p.link].push_back(p.point);}
 clusters_=clusters_of(points,links,cluster_size,cluster_size);
 for(const auto& [link,pts]:bylink){V3 lo=pts.front(),hi=lo;for(const auto& p:pts){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}V3 cen=.5*(lo+hi);double rad=0;for(const auto& p:pts)rad=std::max(rad,(p-cen).norm());sphere_links_.push_back(link);sphere_centres_.push_back(cen);sphere_radii_.push_back(rad);}
}
DexterousPreparedState DexterousHandModel::prepare(const Vec& x,const DexterousHandFrame& f)const{
 const auto& g=geometry_;const int F=static_cast<int>(g.pads.size()),K=f.near_count;
 need(x.size()==robot_.nq()&&f.targets.pads.size()==g.pads.size()&&f.psi.size()==g.pads.size()&&f.targets.tips.size()==g.tips.size()&&f.targets.bones.size()==f.style_pads.size(),"hand frame: target dimensions");
 need(f.object_parts.size()>0&&!f.object_planes.empty()&&f.object_planes.size()%f.object_parts.size()==0,"hand frame: object part layout");
 need(K>0&&K<=static_cast<int>(g.surface.size())&&f.active_pads>=0&&f.cull_k>0&&f.cull_min>=0,"hand frame: selection settings");
 DexterousPreparedState out;auto& a=out.rows;a=f.targets;a.x=x;a.links.clear();
 const auto pose=robot_.forward(x);
 for(size_t i=0;i<g.link_names.size();++i){const auto& P=pose.links.at(g.link_names[i]);const auto& body=pose.links.at(body_links_[i]);const auto J=robot_.jacobian(pose,body_links_[i]);
  a.links.push_back({P.topLeftCorner<3,3>(),P.topRightCorner<3,1>(),body.topRightCorner<3,1>(),J.topRows(3),J.bottomRows(3)});}
 out.selected=Eigen::VectorXi::Zero(F);
 std::vector<double> active;int nactive=0;for(const auto& p:a.pads){active.push_back(p.active);nactive+=p.active>0;}
 auto ids=ordered(active,true);if(nactive<=f.active_pads)ids.resize(std::min(F,f.active_pads));else{ids.resize(F);std::iota(ids.begin(),ids.end(),0);}
 // Full valid-sample search is the exact fallback of pad_nearest. It preserves
 // original sample index ties and never substitutes a nearest-cluster heuristic.
 for(int i:ids){const auto& p=g.pads[i];const auto& l=a.links[p.link];const auto& t=a.pads[i];const V3 c=l.rotation.transpose()*(t.anchor-l.position);const V3 aim=(c+t.alpha*f.psi[i])/(1+t.alpha);
  double best=std::numeric_limits<double>::infinity();int idx=0;
  for(int j=0;j<static_cast<int>(p.samples.size());++j){const auto& s=p.samples[j];const double score=s.solver_valid?s.point.squaredNorm()-2*aim.dot(s.point):std::numeric_limits<double>::infinity();if(score<best){best=score;idx=j;}}
  out.selected[i]=idx;
 }
 for(int i=0;i<F;++i){const auto& p=g.pads[i];const auto& s=p.samples[out.selected[i]];auto& t=a.pads[i];t.link=p.link;t.point=s.point;t.normal=s.normal;t.shape=s.shape;t.palmar=p.palmar;}
 for(size_t i=0;i<g.tips.size();++i){auto& t=a.tips[i];const auto& gt=g.tips[i];t.link=gt.link;t.apex=gt.apex;t.belly=gt.belly;}
 for(size_t i=0;i<f.style_pads.size();++i){int sp=f.style_pads[i];need(sp>=0&&sp<F,"hand frame: style pad index");a.bones[i].link=g.pads[sp].link;a.bones[i].axis=g.pads[sp].axis;}
 a.capsules=g.capsules;a.self_pairs=g.self_pairs;a.finger_pairs=g.finger_pairs;
 std::vector<V3> X;X.reserve(g.surface.size());for(const auto& p:g.surface)X.push_back(world(a.links[p.link],p.point));
 bool outside=true;for(size_t i=0;i<sphere_links_.size();++i){const V3 c=world(a.links[sphere_links_[i]],sphere_centres_[i]);outside&=object_value(c,f).first-sphere_radii_[i]>0;}
 std::vector<int> pid;std::vector<double> depths;
 if(outside){pid.push_back(0);depths.push_back(0);}
 else{
  std::vector<double> bound;int nc=0;for(size_t i=0;i<clusters_.centres.size();++i){double b=object_value(world(a.links[clusters_.links[i]],clusters_.centres[i]),f).first-clusters_.radii[i];bound.push_back(b);nc+=b<=0;}
  const int ck=std::min(f.cull_k,static_cast<int>(bound.size()));int k=ck;
  if(f.cull_min>0){for(int level=f.cull_min;level<ck;level*=2){if(nc<=level){k=level;break;}if(level>ck/2)break;}}
  if(nc>ck){
   int ninside=0;std::vector<bool> inside(X.size());for(size_t i=0;i<X.size();++i){inside[i]=(X[i]-f.object_center).squaredNorm()<=f.object_radius*f.object_radius;ninside+=inside[i];}
   for(size_t i=0;i<X.size();++i){pid.push_back(static_cast<int>(i));depths.push_back((ninside>2048||inside[i])?std::max(-object_value(X[i],f).first,0.):0.);}
  }else{
   const auto order=ordered(bound);for(int j=0;j<k;++j){int cl=order[j];for(size_t s=0;s<clusters_.members[cl].size();++s){int i=clusters_.members[cl][s];pid.push_back(i);double d=std::max(-object_value(X[i],f).first,0.);depths.push_back(clusters_.mask[cl][s]&&bound[cl]<=0?d:0.);}}
  }
 }
 // This is the complete collision reduction input, either all samples or the
 // certified culled set including its zero padding, in source reduction order.
 out.all_depths_m=Eigen::Map<const Vec>(depths.data(),depths.size());
 for(double& depth:depths)depth*=1000*a.has_object;
 out.all_depths_mm=Eigen::Map<const Vec>(depths.data(),depths.size());
 std::vector<int> near;for(int i=0;i<static_cast<int>(depths.size());++i)if(depths[i]>f.near_mm)near.push_back(i);
 const int nn=static_cast<int>(near.size());if(nn>K){near=ordered(depths,true);near.resize(K);}else near.resize(K,0);
 a.object.clear();for(int i=0;i<K;++i){const int pt=pid[near[i]];const auto& surf=g.surface[pt];const int pi=outside?0:object_value(X[pt],f).second;const auto& e=f.object_planes[pi];a.object.push_back({surf.link,surf.point,e.normal,e.offset,i<nn?1.:0.});}
 const auto& pl=a.links[g.palm_link];a.palm_link=g.palm_link;a.palm.clear();
 auto palm_point=[&](int link,const V3& p)->V3{return pl.rotation.transpose()*(world(a.links[link],p)-pl.position);};
 double mingap=std::numeric_limits<double>::infinity();
 for(const auto& test:g.palm_tests){double best=std::numeric_limits<double>::infinity();int pi=0;V3 local=test.axis.front();for(const auto& pt:test.axis){auto [v,idx]=plane_max(palm_point(test.link,pt),g.palm_planes,0,g.palm_planes.size());if(v<best){best=v;pi=idx;local=pt;}}
  mingap=std::min(mingap,(best-test.cover_radius)*1000);const auto& eq=g.palm_planes[pi];a.palm.push_back({test.link,local,eq.normal,eq.offset,test.cover_radius});}
 if(mingap<8.)for(size_t i=0;i<g.palm_tests.size();++i){const auto& test=g.palm_tests[i];std::vector<double> coarse;for(const auto& pt:test.points)coarse.push_back(plane_max(palm_point(test.link,pt),g.palm_coarse_planes,0,g.palm_coarse_planes.size()).first);
  auto order=ordered(coarse);double best=std::numeric_limits<double>::infinity();int planeidx=0,ptidx=0;
  for(int j=0;j<g.palm_candidates;++j){int pt=order[j];auto [v,pi]=plane_max(palm_point(test.link,test.points[pt]),g.palm_planes,0,g.palm_planes.size());if(v<best){best=v;planeidx=pi;ptidx=pt;}}
  const auto& eq=g.palm_planes[planeidx];a.palm[i]={test.link,test.points[ptidx],eq.normal,eq.offset,0};
 }
 return out;
}
DexterousConvergeResult DexterousHandModel::solve(const Vec& x,const DexterousHandFrame& f,const DexterousPreparedBounds& b,const DexterousPreparedOptions& o,int n)const{
 DexterousPreparedSolver solver([this,&f](const Vec& q){return prepare(q,f);},b,o);return solver.solve(x,n);
}
DexterousHandModel DexterousHandModel::load(std::istream& f,const std::string& urdf,int cluster_size){
 int magic;read(f,magic);need(magic==670043,"hand geometry: magic");DexterousHandGeometry g;
 g.joint_names.resize(count(f));g.link_names.resize(count(f));for(auto& s:g.joint_names)read(f,s);for(auto& s:g.link_names)read(f,s);
 g.pads.resize(count(f));for(auto& p:g.pads){read(f,p.link);values(f,p.palmar);values(f,p.axis);p.samples.resize(count(f));for(auto& s:p.samples){values(f,s.point);values(f,s.normal);values(f,s.shape);int v,sv;read(f,v);read(f,sv);s.valid=v;s.solver_valid=sv;}}
 g.tips.resize(count(f));for(auto& t:g.tips){read(f,t.link);values(f,t.apex);values(f,t.belly);}
 g.capsules.resize(count(f));for(auto& c:g.capsules){read(f,c.link);values(f,c.p0);values(f,c.p1);read(f,c.radius);}
 g.finger_pairs=count(f);g.self_pairs.resize(count(f));for(auto& p:g.self_pairs)values(f,p);
 g.surface.resize(count(f));for(auto& s:g.surface){read(f,s.link);values(f,s.point);}
 read(f,g.palm_link);g.palm_candidates=count(f);int np=count(f);for(int i=0;i<np;++i)g.palm_planes.push_back(plane(f));np=count(f);for(int i=0;i<np;++i)g.palm_coarse_planes.push_back(plane(f));
 g.palm_tests.resize(count(f));for(auto& p:g.palm_tests){read(f,p.link);read(f,p.cover_radius);p.axis.resize(count(f));for(auto& v:p.axis)values(f,v);p.points.resize(count(f));for(auto& v:p.points)values(f,v);}
 return DexterousHandModel(std::move(g),urdf,cluster_size);
}
DexterousHandFrame load_dexterous_hand_frame(std::istream& f,const DexterousHandGeometry& g){
 DexterousHandFrame out;auto& a=out.targets;const int nv=6+g.joint_names.size();a.previous_q.resize(nv);a.prior_q.resize(nv);a.prior_joint_weight.resize(nv-6);
 values(f,a.previous_q);values(f,a.prior_q);values(f,a.prior_joint_weight);read(f,a.has_previous);read(f,a.has_object);read(f,a.prior_translation_weight);read(f,a.prior_rotation_weight);
 int follow;read(f,follow);if(follow){a.reference_step=Vec(nv);values(f,*a.reference_step);}
 a.pads.resize(g.pads.size());out.psi.resize(g.pads.size());for(size_t i=0;i<a.pads.size();++i){auto& p=a.pads[i];values(f,p.anchor);values(f,p.direction);values(f,p.previous);values(f,out.psi[i]);for(double* v:{&p.alpha,&p.rho,&p.active,&p.previous_valid,&p.orient_gate})read(f,*v);}
 a.tips.resize(g.tips.size());for(auto& t:a.tips){values(f,t.target_apex);values(f,t.target_normal);read(f,t.weight);}
 a.bones.resize(count(f));out.style_pads.resize(a.bones.size());for(size_t i=0;i<a.bones.size();++i){read(f,out.style_pads[i]);values(f,a.bones[i].target);read(f,a.bones[i].weight);}
 int nh;read(f,nh);if(nh>=0){need(nh>0&&nh<100000,"hand frame: other hand count");a.other_hand=std::vector<DexterousOtherCapsule>(nh);for(auto& c:*a.other_hand){values(f,c.p0);values(f,c.p1);read(f,c.radius);}}
 int np=count(f);for(int i=0;i<np;++i)out.object_planes.push_back(plane(f));out.object_parts.resize(count(f));values(f,out.object_parts);values(f,out.object_center);read(f,out.object_radius);
 read(f,out.near_count);read(f,out.near_mm);read(f,out.active_pads);read(f,out.cull_k);read(f,out.cull_min);return out;
}
}
