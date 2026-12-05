#include "surface_integration.hpp"
#include "surface_pair_distance.hpp"
#include "surface_polish.hpp"
#include <chrono>
#include "surface_preparation.hpp"
#include "surface_numerics.hpp"
#include "surface_linear.hpp"
#include "surface_rows.hpp"
#include "surface_nonlinear.hpp"
#include "bounds.hpp"
#include "surface_information.hpp"
#include "trajectory_filter.hpp"
#include <Eigen/LU>
#include <xmmintrin.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V=Eigen::Vector3d;using Vec=Eigen::VectorXd;using Mat=Eigen::MatrixXd;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
double dot(const V&a,const V&b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
V world(const Eigen::Matrix4d&P,const V&v){V out;for(int i=0;i<3;++i){double s=0;for(int k=0;k<3;++k)s=std::fma(P(i,k),v[k],s);out[i]=s+P(i,3);}return out;}
V local(const Eigen::Matrix4d&P,const V&v){V d=v-P.topRightCorner<3,1>(),out;for(int i=0;i<3;++i){double s=0;for(int k=0;k<3;++k)s=std::fma(P(k,i),d[k],s);out[i]=s;}return out;}
V nearest_aa(const V&w,const V&ref){double t2=dot(w,w);if(t2<1e-6)return w;double t=std::sqrt(t2);V u=w/t;return u*(t+2*std::numbers::pi*std::nearbyint((dot(u,ref)-t)/(2*std::numbers::pi)));}
Vec integrate(const DexterousHandModel&m,const Vec&x,const Vec&v){
  Vec out=surface_detail::integrate_surface_configuration(x,v);
  auto lo=m.robot().lower_limits(),hi=m.robot().upper_limits();
  for(int j=0;j<lo.size();++j)out[j+7]=std::clamp(x[j+7]+v[j+6],lo[j],hi[j]);return out;
}
// Original initial self-gap expression fuses the segment numerator and t.
std::pair<double,double> initial_segment_params(const V&p0,const V&p1,const V&q0,const V&q1){
 auto fused_dot=[](const V&a,const V&b){return std::fma(a[2],b[2],std::fma(a[1],b[1],std::fma(a[0],b[0],0.)));};
 // XLA lowers squared norms in y,x,z order; mixed dot reductions use x,y,z.
 auto squared=[](const V&v){return std::fma(v[2],v[2],std::fma(v[0],v[0],v[1]*v[1]));};
 V d1=p1-p0,d2=q1-q0,r=p0-q0;double a=squared(d1),e=squared(d2),b=fused_dot(d1,d2),c=fused_dot(d1,r),f=fused_dot(d2,r);
 constexpr double eps=1e-12;double as=std::max(a,eps),es=std::max(e,eps),denom=std::fma(a,e,-b*b);
 bool point=e<=eps,parallel=denom<=eps*as*es;
 double s=std::clamp(parallel?0.:std::fma(b,f,-c*e)/denom,0.,1.);
 double t=std::fma(b,s,f)/es;
 if(t<0)s=std::clamp(-c/as,0.,1.);else if(t>1)s=std::clamp((b-c)/as,0.,1.);
 t=std::clamp(t,0.,1.);if(point){s=std::clamp(-c/as,0.,1.);t=0.;}return {s,t};
}
// Original iterative capsule kernel uses separate xyz sums, then fused
// determinant, numerator and t expressions. Keep shared hand bounds untouched.
std::pair<double,double> surface_segment_params(const V&p0,const V&p1,const V&q0,const V&q1){
 V d1=p1-p0,d2=q1-q0,r=p0-q0;double a=dot(d1,d1),e=dot(d2,d2),b=dot(d1,d2),c=dot(d1,r),f=dot(d2,r);
 constexpr double eps=1e-12;double as=std::max(a,eps),es=std::max(e,eps),denom=std::fma(a,e,-b*b);
 bool point=e<=eps,parallel=denom<=eps*as*es;
 double s=std::clamp(parallel?0.:std::fma(b,f,-c*e)/denom,0.,1.);
 double t=std::fma(b,s,f)/es;
 if(t<0)s=std::clamp(-c/as,0.,1.);else if(t>1)s=std::clamp((b-c)/as,0.,1.);
 t=std::clamp(t,0.,1.);if(point){s=std::clamp(-c/as,0.,1.);t=0.;}return {s,t};
}
struct Kinematics {
  std::vector<Eigen::Matrix4d> P;
  std::vector<Mat> Jv,Jw;HandPoints O;
};
struct Context {
  const DexterousHandModel&m;const DexterousHandGeometry&g;
  std::vector<std::string> body;
  std::vector<int> subset;
  std::vector<std::array<int,3>> blocks;
  Context(const DexterousHandModel&model,double fraction):m(model),g(m.geometry()),subset(hand_surface_subset(g,fraction)){
    need(!subset.empty(),"surface polish: empty robot surface");
    std::map<std::string,const RobotJoint*> parents;for(const auto&j:m.robot().joints())parents[j.child]=&j;
    for(const auto&name:g.link_names){auto b=name;while(b!=m.robot().root_link()){const auto&j=*parents.at(b);if(j.type!=RobotJoint::Fixed)break;b=j.parent;}body.push_back(b);}
    for(int a=0;a<int(subset.size());){int l=g.surface[subset[a]].link,b=a+1;while(b<int(subset.size())&&g.surface[subset[b]].link==l)++b;blocks.push_back({l,a,b});a=b;}
  }
  Kinematics kin(const Vec&x,bool jac=true)const{
    Kinematics out;auto pose=m.robot().forward(x);
    for(size_t i=0;i<g.link_names.size();++i){out.P.push_back(pose.links.at(g.link_names[i]));
      if(jac){auto J=m.robot().jacobian(pose,body[i]);out.Jv.push_back(J.topRows(3));out.Jw.push_back(J.bottomRows(3));out.O.push_back(pose.links.at(body[i]).topRightCorner<3,1>());}}
    return out;
  }
  Mat jpt(const Kinematics&k,int link,const V&p)const{
    return surface_detail::point_jacobian(k.Jv[link],k.Jw[link],p-k.O[link]);
  }
};
struct Pair {V pa,pb,n;double gap;int a,b;};
std::vector<Pair> pairs(const Context&c,const Kinematics&k,bool initial=false){
  std::vector<Pair> out;const auto&g=c.g;int nf=g.finger_pairs;
  if(nf==0){need(g.self_pairs.empty(),"surface polish: self pairs without finger groups");return out;}
  need(g.self_pairs.size()%nf==0,"surface polish: unequal capsule pair groups");int per=g.self_pairs.size()/nf;need(per>0,"surface polish: empty finger pair group");
  HandPoints p0,p1;for(const auto&cap:g.capsules){p0.push_back(world(k.P[cap.link],cap.p0));p1.push_back(world(k.P[cap.link],cap.p1));}
  for(int f=0;f<nf;++f){Pair best;best.gap=INFINITY;
    for(int j=f*per;j<(f+1)*per;++j){int a=g.self_pairs[j][0],b=g.self_pairs[j][1];auto[sa,tb]=initial?initial_segment_params(p0[a],p1[a],p0[b],p1[b]):surface_segment_params(p0[a],p1[a],p0[b],p1[b]);
      V pa,pb,d;
      for(int axis=0;axis<3;++axis){
        pa[axis]=std::fma(sa,p1[a][axis]-p0[a][axis],p0[a][axis]);
        pb[axis]=std::fma(tb,p1[b][axis]-p0[b][axis],p0[b][axis]);
        // self_gaps_mm uses segment_segment_distance's expanded difference;
        // the iterative analytic rows materialize both closest points first.
        d[axis]=initial?std::fma(-tb,p1[b][axis]-p0[b][axis],pa[axis]-p0[b][axis]):pa[axis]-pb[axis];
      }
      // Initial self_gaps_mm is a fused reduction; analytic iterative rows
      // materialize their pair-vector norm with the separate vector-tail rule.
      double dist=initial?std::sqrt(std::fma(d[2],d[2],std::fma(d[0],d[0],d[1]*d[1]))+1e-30):surface_detail::surface_pair_distance(d,j,g.self_pairs.size());double gap=((dist-g.capsules[a].radius)-g.capsules[b].radius)*1000.;
      if(gap<best.gap)best={pa,pb,(pa-pb)/dist,gap,g.capsules[a].link,g.capsules[b].link};
    }out.push_back(best);
  }return out;
}
double softplus(double x){return surface_detail::softplus(x);}
double sigmoid(double x){return surface_detail::sigmoid(x);}
std::vector<int> sorted(const std::vector<double>&v,bool descending){std::vector<int> ids(v.size());std::iota(ids.begin(),ids.end(),0);std::stable_sort(ids.begin(),ids.end(),[&](int a,int b){return descending?v[a]>v[b]:v[a]<v[b];});return ids;}
void validate(const HandSurfaceSettings&s){
  need(s.surface_iters>=0&&s.surface_k>0&&s.surface_nonzero_size>=0,"surface polish: iteration/row settings");
  need(s.surface_sample_frac>0&&s.surface_sample_frac<=1,"surface polish: sample fraction");
  for(double x:{s.surface_tol_mm,s.surface_w_pen,s.surface_w_gap,s.surface_wt,s.surface_wt_bodies,s.surface_wr,s.surface_wj,s.surface_reach_mm,s.surface_w_self,s.surface_skip_far_mm,s.surface_info_lambda,s.anchor_max_depth_mm,s.m_mm})need(std::isfinite(x),"surface polish: nonfinite setting");
}
struct FrameWork {
  Vec x0;HandPoints selected;std::vector<int> pad_indices,pts;
  Vec wg,target,tol,reference_gaps;double before=0;
};
FrameWork prepare(const Context&ctx,const HandSurfaceScene&scene,int t,const Vec&q,const DexterousHandFrame&frame,const HandSurfaceSettings&s){
  FrameWork out;out.x0=dexterous_card_to_x(q);auto k=ctx.kin(out.x0,false);const auto&g=ctx.g;
  int F=g.pads.size();need(frame.targets.pads.size()==size_t(F)&&frame.psi.size()==size_t(F),"surface polish: pad target dimensions");
  out.wg.resize(F);out.target.resize(F);std::vector<double> tolerance(g.link_names.size(),s.surface_tol_mm);double deep=std::max(s.surface_tol_mm,s.anchor_max_depth_mm);
  for(int f=0;f<F;++f){const auto&pad=g.pads[f];const auto&ref=frame.targets.pads[f];need(ref.anchor.allFinite()&&frame.psi[f].allFinite()&&std::isfinite(ref.alpha)&&ref.alpha!=-1&&std::isfinite(ref.active)&&std::isfinite(ref.rho),"surface polish: invalid pad target");V c=local(k.P[pad.link],ref.anchor),aim=(c+ref.alpha*frame.psi[f])/(1+ref.alpha);double best=INFINITY;int selected=-1;
    for(int j=0;j<int(pad.samples.size());++j)if(pad.samples[j].solver_valid){V p=pad.samples[j].point;double score=dot(p,p)-2*dot(aim,p);if(score<best){best=score;selected=j;}}
    need(selected>=0,"surface polish: no solver-valid pad sample");V p=pad.samples[selected].point;out.selected.push_back(p);out.pad_indices.push_back(selected);V sw=world(k.P[pad.link],p),d=sw-ref.anchor;
    bool near=dot(d,d)<=std::pow(s.surface_reach_mm/1000.,2);
    out.target[f]=std::max(sample_hand_surface_scene_mm(scene,t,ref.anchor).distance,-deep);
    out.wg[f]=s.surface_w_gap*ref.rho*ref.active*double(near);
    if(out.wg[f]>0)tolerance[pad.link]=std::max(tolerance[pad.link],std::clamp(-out.target[f]+.2,s.surface_tol_mm,deep+.2));
  }
  int N=ctx.subset.size(),n_cand=std::min(2048,N),nz=std::min(s.surface_nonzero_size?s.surface_nonzero_size:n_cand,n_cand);
  HandPoints X;std::vector<double> coarse;std::vector<int> close;
  for(int i=0;i<N;++i){const auto&p=g.surface[ctx.subset[i]];X.push_back(world(k.P[p.link],p.point));coarse.push_back(nearest_hand_surface_scene(scene,t,X.back())*1000.);if(coarse.back()<3-s.surface_tol_mm)close.push_back(i);}
  std::vector<int> candidates;
  // Batch-global branch has the same scatter-max when <= n_cand qualify.
  if(int(close.size())>nz){candidates=sorted(coarse,false);candidates.resize(n_cand);}else{candidates=close;candidates.resize(nz,0);}
  std::vector<double> dense(N,-1e3);out.before=-INFINITY;
  for(int i:candidates){double d=coarse[i]<3-s.surface_tol_mm?-sample_hand_surface_scene_mm(scene,t,X[i]).distance:-1e3;out.before=std::max(out.before,d);dense[i]=std::max(dense[i],d);}
  for(auto [l,a,b]:ctx.blocks){std::vector<double> d(dense.begin()+a,dense.begin()+b);auto order=sorted(d,true);for(int j=0;j<std::min(s.surface_k,b-a);++j)out.pts.push_back(a+order[j]);}
  out.tol.resize(out.pts.size());for(int i=0;i<out.tol.size();++i)out.tol[i]=tolerance[g.surface[ctx.subset[out.pts[i]]].link];
  auto pair=pairs(ctx,k,true);out.reference_gaps.resize(pair.size());for(int i=0;i<out.reference_gaps.size();++i)out.reference_gaps[i]=std::min(pair[i].gap,s.m_mm);return out;
}
struct SurfaceFloatingScope {unsigned old=_mm_getcsr();SurfaceFloatingScope(){_mm_setcsr(old|0x8040);}~SurfaceFloatingScope(){_mm_setcsr(old);}};
Vec solve(const Mat&H,const Vec&b){SurfaceFloatingScope scope;return surface_detail::lapack_solve(H,b);}
void frame_run(const Context&ctx,const HandSurfaceScene&scene,int t,const Vec&q,const DexterousHandFrame&frame,const HandSurfaceSettings&s,HandSurfacePass&result){
  auto work=prepare(ctx,scene,t,q,frame,s);const auto&g=ctx.g;int nv=q.size(),F=g.pads.size(),N=work.pts.size(),C=g.finger_pairs;
  Vec x=work.x0,delta=Vec::Zero(nv),prior=hand_surface_prior_weights(s,nv-6),cap(nv),total(nv),lo=ctx.m.robot().lower_limits(),hi=ctx.m.robot().upper_limits();
  cap.head<3>().setConstant(.002);cap.segment<3>(3).setConstant(.03);cap.tail(nv-6).setConstant(.06);
  total.head<3>().setConstant(.003);total.segment<3>(3).setConstant(.05);total.tail(nv-6).setConstant(.15);
  Mat H=Mat::Zero(nv,nv);
  for(int iteration=0;iteration<s.surface_iters;++iteration){auto k=ctx.kin(x);Mat J=Mat::Zero(F+N+C+nv,nv);Vec r=Vec::Zero(J.rows());double worst=0;
    HandPoints pad_points,penetration_points;pad_points.reserve(F);penetration_points.reserve(N);
    for(int f=0;f<F;++f)pad_points.push_back(world(k.P[g.pads[f].link],work.selected[f]));
    for(int i=0;i<N;++i){const auto&pt=g.surface[ctx.subset[work.pts[i]]];penetration_points.push_back(world(k.P[pt.link],pt.point));}
    auto pad_sd=sample_hand_surface_scene_mm(scene,t,pad_points),penetration_sd=sample_hand_surface_scene_mm(scene,t,penetration_points);
    for(int f=0;f<F;++f){int l=g.pads[f].link;const V&p=pad_points[f];const auto&sd=pad_sd[f];r[f]=work.wg[f]*std::fma(1000.,sd.distance_m,-work.target[f]);J.row(f)=surface_detail::weighted_surface_row(sd.gradient,ctx.jpt(k,l,p),work.wg[f]);}
    for(int i=0;i<N;++i){const auto&pt=g.surface[ctx.subset[work.pts[i]]];const V&p=penetration_points[i];const auto&sd=penetration_sd[i];double excess=std::fma(-1000.,sd.distance_m,-work.tol[i])*5.;
      r[F+i]=s.surface_w_pen*.2*softplus(excess);J.row(F+i)=surface_detail::weighted_surface_row(sd.gradient,ctx.jpt(k,pt.link,p),-s.surface_w_pen*sigmoid(excess));worst=std::max(worst,-sd.distance-work.tol[i]);}
    auto pair=pairs(ctx,k);for(int i=0;i<C;++i){const auto&p=pair[i];double shortfall=(work.reference_gaps[i]-p.gap)*5.;r[F+N+i]=s.surface_w_self*.2*softplus(shortfall);J.row(F+N+i)=surface_detail::weighted_surface_row(p.n,ctx.jpt(k,p.a,p.pa)-ctx.jpt(k,p.b,p.pb),-s.surface_w_self*1000.*sigmoid(shortfall));}
    r.tail(nv)=prior.cwiseProduct(delta);J.bottomRows(nv)=prior.asDiagonal();
    H=surface_detail::batched_gram(J);Vec gradient;{SurfaceFloatingScope scope;gradient=surface_detail::batched_transposed_gemv(J,r);}
    Vec lb(nv),ub(nv);for(int j=0;j<nv;++j){double roomlo=j<6?-INFINITY:lo[j-6]-x[j+1],roomhi=j<6?INFINITY:hi[j-6]-x[j+1];lb[j]=std::min(std::max(-total[j]-delta[j],roomlo),0.);ub[j]=std::max(std::min(total[j]-delta[j],roomhi),0.);}
    Vec v=solve(H,-gradient);std::vector<bool> held(nv);
    for(int round=0;round<3;++round){Vec vb=Vec::Zero(nv);for(int j=0;j<nv;++j){held[j]=held[j]||v[j]<lb[j]||v[j]>ub[j];if(held[j])vb[j]=std::clamp(v[j],lb[j],ub[j]);}
      Mat hf=H;Vec rhs=-(gradient+H*vb);for(int j=0;j<nv;++j)if(held[j]){hf.row(j).setZero();hf.col(j).setZero();hf(j,j)=1;rhs[j]=vb[j];}v=solve(hf,rhs);
    }
    for(int j=0;j<nv;++j)v[j]=std::clamp(v[j],lb[j],ub[j]);v/=std::max((v.cwiseAbs().array()/cap.array()).maxCoeff(),1.);
    if(!s.surface_monotone){x=integrate(ctx.m,x,v);delta+=v;result.step_scale(t,iteration)=1;}
    else{for(double scale:{1.,.5,.25}){Vec trial=integrate(ctx.m,x,scale*v);auto kp=ctx.kin(trial,false);double depth=-INFINITY;
        for(int i=0;i<N;++i){const auto&p=g.surface[ctx.subset[work.pts[i]]];depth=std::max(depth,-sample_hand_surface_scene_mm(scene,t,world(kp.P[p.link],p.point)).distance-work.tol[i]);}
        if(depth<=worst+.05){x=trial;delta+=scale*v;result.step_scale(t,iteration)=scale;break;}
      }}
  }
  Vec card=dexterous_x_to_card(x);card.segment<3>(3)=nearest_aa(card.segment<3>(3),q.segment<3>(3));auto k=ctx.kin(x,false);double after=-INFINITY;
  for(int i:work.pts){const auto&p=g.surface[ctx.subset[i]];after=std::max(after,-sample_hand_surface_scene_mm(scene,t,world(k.P[p.link],p.point)).distance);}
  result.q.row(t)=card;result.delta.row(t)=delta;result.hessians[t]=H;result.polished[t]=true;result.depth_before[t]=work.before;result.depth_after[t]=after;result.pad_samples[t]=std::move(work.pad_indices);for(int i:work.pts)result.penetration_samples[t].push_back(ctx.subset[i]);
}
HandSurfaceStats statistics(const HandSurfacePass&p){HandSurfaceStats s;int count=0;s.depth_mm_max_before=-INFINITY;s.depth_mm_max_after=-INFINITY;
  for(int t=0;t<p.q.rows();++t)if(p.polished[t]){++count;s.depth_mm_max_before=std::max(s.depth_mm_max_before,p.depth_before[t]);s.depth_mm_max_after=std::max(s.depth_mm_max_after,p.depth_after[t]);s.depth_mm_mean_before+=std::max(p.depth_before[t],0.);s.depth_mm_mean_after+=std::max(p.depth_after[t],0.);}
  if(!count)return {};s.depth_mm_mean_before/=count;s.depth_mm_mean_after/=count;return s;
}
}
std::vector<int> hand_surface_subset(const DexterousHandGeometry&g,double fraction){
  if(fraction>=1){std::vector<int> all(g.surface.size());std::iota(all.begin(),all.end(),0);return all;}
  need(fraction>0&&std::isfinite(fraction),"surface subset: fraction");std::set<int> tips;for(auto&t:g.tips)tips.insert(t.link);
  std::map<int,std::vector<int>> links;for(int i=0;i<int(g.surface.size());++i)links[g.surface[i].link].push_back(i);std::vector<int> out;
  for(auto&[link,ids]:links){double f=tips.count(link)?std::min(1.,2*fraction):fraction;int n=std::min(int(ids.size()),std::max(16,int(std::nearbyint(f*ids.size()))));std::vector<double> d(ids.size());std::vector<int> chosen{0};
    for(size_t i=0;i<ids.size();++i){V v=g.surface[ids[i]].point-g.surface[ids[0]].point;d[i]=dot(v,v);}
    while(int(chosen.size())<n){int j=std::max_element(d.begin(),d.end())-d.begin();chosen.push_back(j);for(size_t i=0;i<ids.size();++i){V v=g.surface[ids[i]].point-g.surface[ids[j]].point;d[i]=std::min(d[i],dot(v,v));}}
    std::sort(chosen.begin(),chosen.end());for(int i:chosen)out.push_back(ids[i]);
  }return out;
}
Vec hand_surface_prior_weights(const HandSurfaceSettings&s,int joints){Vec out(6+joints);out.head<3>().setConstant(s.surface_wt*1000.);out.segment<3>(3).setConstant(s.surface_wr);out.tail(joints).setConstant(s.surface_wj);return out;}
Vec hand_surface_far_bound(const DexterousHandModel&m,const HandSurfaceScene&scene,const Mat&q){
  need(q.cols()==m.robot().nv()&&size_t(q.rows())==scene.frames&&q.allFinite(),"surface far test: input dimensions");
  std::map<int,HandPoints> points;for(const auto&p:m.geometry().surface)points[p.link].push_back(p.point);
  struct Sphere{int link;V center;double radius;};std::vector<Sphere> spheres;
  for(auto&[l,pts]:points){V lo=pts[0],hi=lo;for(const auto&p:pts){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}V c=.5*(lo+hi);double radius=0;for(const auto&p:pts){V d=p-c;radius=std::max(radius,std::sqrt(dot(d,d)));}spheres.push_back({l,c,radius});}
  Vec out(q.rows());for(int t=0;t<q.rows();++t){auto poses=m.robot().forward(dexterous_card_to_x(q.row(t)));double best=INFINITY;
    for(const auto&s:spheres){V cw=world(poses.links.at(m.geometry().link_names[s.link]),s.center);
      for(size_t k=0;k<scene.grids.size();++k){const auto&grid=scene.grids[k];const auto&P=scene.poses[k][scene.poses[k].size()==1?0:t];V p=local(P,cw),inside;
        for(int j=0;j<3;++j)inside[j]=grid.origin[j]+std::clamp((p[j]-grid.origin[j])/grid.spacing,0.,double(grid.shape[j]-1))*grid.spacing;
        V diff=p-inside;double distance=std::sqrt(dot(diff,diff));double lb=((sample_hand_surface_grid(grid,p).distance-distance)-s.radius)-grid.spacing*std::sqrt(3.);best=std::min(best,std::max(lb,distance-s.radius));
      }}out[t]=best*1000.;}return out;
}
HandSurfacePass polish_hand_surface_pass(const DexterousHandModel&m,const std::vector<DexterousHandFrameInput>&fr,const HandSurfaceScene&scene,const Mat&q,const HandSurfaceSettings&s,const std::optional<std::vector<int>>&sel){
  validate(s);int T=q.rows(),nv=m.robot().nv();need(q.cols()==nv&&q.allFinite()&&fr.size()==size_t(T)&&scene.frames==size_t(T),"surface pass: frame dimensions");
  HandSurfacePass out;out.q=q;out.delta=Mat::Zero(T,nv);out.step_scale=Mat::Zero(T,s.surface_iters);out.hessians.assign(T,Mat::Zero(nv,nv));out.polished.assign(T,false);out.depth_before=Vec::Zero(T);out.depth_after=Vec::Zero(T);out.penetration_samples.resize(T);out.pad_samples.resize(T);
  std::vector<int> frames;if(sel)frames=*sel;else{frames.resize(T);std::iota(frames.begin(),frames.end(),0);}Context ctx(m,s.surface_sample_frac);
  for(int t:frames){need(t>=0&&t<T,"surface pass: selected frame index");frame_run(ctx,scene,t,q.row(t),fr[t].frame,s,out);}out.stats=statistics(out);return out;
}
Mat apply_hand_surface_change(const DexterousHandModel&m,const Mat&q,const Mat&v){need(q.rows()==v.rows()&&q.cols()==v.cols()&&q.cols()==m.robot().nv(),"surface apply: dimensions");Mat out=q;for(int t=0;t<q.rows();++t){Vec card=dexterous_x_to_card(integrate(m,dexterous_card_to_x(q.row(t)),v.row(t)));card.segment<3>(3)=nearest_aa(card.segment<3>(3),q.row(t).segment<3>(3));out.row(t)=card;}return out;}
HandSurfacePolishResult polish_prepared_hand_surface(const DexterousHandModel&m,const HandPreparedClip&prepared,const HandSurfaceScene&scene,const Mat&q,const HandSurfaceSettings&settings){
  using Clock=std::chrono::steady_clock;
  auto stage=Clock::now();
  HandSurfacePolishResult out;
  auto record=[&](const char* key){auto dt=std::chrono::duration<double>(Clock::now()-stage).count();auto* old=out.timing.find(key);out.timing.set(key,umr::Value::floating(dt+(old?old->real:0)));stage=Clock::now();};
  out.q=q;int T=q.rows();need(q.cols()==m.robot().nv()&&q.allFinite()&&prepared.inputs.size()==size_t(T),"surface polish: input frame dimensions");validate(settings);
  if(settings.surface_iters==0||scene.grids.empty()||T==0)return out;
  need(scene.frames==size_t(T),"surface polish: scene frame count");
  auto s=settings;bool articulated=s.articulated||scene.grids.size()>1;std::string smooth=articulated&&!s.surface_smooth_bodies.empty()?s.surface_smooth_bodies:s.surface_smooth;need(smooth=="sg"||smooth=="info","surface polish: smooth mode");if(articulated&&s.surface_wt_bodies>=0)s.surface_wt=s.surface_wt_bodies;
  if(s.surface_skip_far_mm>=0){out.far_lower_bound=hand_surface_far_bound(m,scene,q);for(int t=0;t<T;++t)if(out.far_lower_bound[t]<=s.surface_skip_far_mm)out.selected_frames.push_back(t);}
  else{out.selected_frames.resize(T);std::iota(out.selected_frames.begin(),out.selected_frames.end(),0);}
  record("far_s");
  for(int pass=0;pass<std::max(1,s.surface_passes);++pass){auto raw=polish_hand_surface_pass(m,prepared.inputs,scene,out.q,s,out.selected_frames);Mat next;
    if(smooth!="info"||!out.selected_frames.empty()||s.track_empty)record("terms_s");
    if(smooth=="info"){
      if(out.selected_frames.empty()&&!s.track_empty)next=out.q;
      else {auto delta=dexterous::information_smooth(raw.delta,raw.hessians,raw.polished,hand_surface_prior_weights(s,m.robot().nv()-6),s.surface_info_lambda);record("smooth_s");next=apply_hand_surface_change(m,out.q,delta);record("apply_s");}
    }else{next=raw.q;if(s.surface_sg_window>1&&T>s.surface_sg_window){Mat difference=raw.q-out.q;next=out.q+dexterous::savgol_filter(difference,s.surface_sg_window,2);}}
    auto lo=m.robot().lower_limits(),hi=m.robot().upper_limits();
    if(s.float32_limits)for(int j=0;j<lo.size();++j){lo[j]=double(float(lo[j]));hi[j]=double(float(hi[j]));}
    for(int t=0;t<T;++t)for(int j=0;j<lo.size();++j)next(t,6+j)=std::clamp(next(t,6+j),lo[j],hi[j]);out.q=std::move(next);
    if(pass==0)out.stats=raw.stats;else{out.stats.depth_mm_max_after=raw.stats.depth_mm_max_after;out.stats.depth_mm_mean_after=raw.stats.depth_mm_mean_after;}out.passes.push_back(std::move(raw));
  }out.stats.skipped_far_frac=1.-double(out.selected_frames.size())/T;return out;
}
HandSurfacePolishResult polish_hand_surface(const DexterousHandModel&m,const PreparedHumanHand&human,const HandPreparedClip&prepared,const HandAnchors&anchors,const std::vector<HandObjectBody>&bodies,const Mat&q,const HandSurfaceSettings&settings,const HandSurfaceGridOptions&grid_options){
  need(human.frames.size()==size_t(q.rows())&&anchors.size()==size_t(q.rows()),"surface polish: human/anchor frame count");
  auto preparation=prepare_hand_surface(human,anchors,bodies,settings,grid_options);
  return polish_prepared_hand_surface(m,prepared,preparation.scene,q,settings);
}
} // namespace htmr::emr
