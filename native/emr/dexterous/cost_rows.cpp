#include "cost_rows.hpp"
#include "bounds.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace htmr::emr {
namespace {
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
using Mat=Eigen::MatrixXd;
using Vec=Eigen::VectorXd;
constexpr double mm=1000.;
const double sqrt_half=std::sqrt(.5);
// JAX CPU linalg.norm is a compiled multiply/reduce/sqrt fusion. Its
// three-component kernel rounds y*y, then contracts x*x and z*z with FMA.
// Keep this local to sliding_contact: eager sum(x*x) has a different boundary.
double sliding_normal_norm(const V3& n) {
  return std::sqrt(std::fma(n.z(),n.z(),std::fma(n.x(),n.x(),n.y()*n.y())));
}
// Batched JAX dot_general contracts the inner dimension from +0 using FMA.
// Materialize the result before outer scalar weights, as in the eager source.
template<class A,class B>
Mat source_product(const Eigen::MatrixBase<A>& a,const Eigen::MatrixBase<B>& b) {
  Mat out(a.rows(),b.cols());
  for(int i=0;i<a.rows();++i)for(int j=0;j<b.cols();++j){
    double v=0.;for(int k=0;k<a.cols();++k)v=std::fma(a(i,k),b(k,j),v);
    out(i,j)=v;
  }
  return out;
}
// Eager batched row contraction: vector loop covers multiples of four columns;
// scalar remainder uses separately rounded products, starting with first term.
template<class A,class B> Mat source_row_product(const A& a,const B& b) {
  Mat out=source_product(a,b);const int bulk=(b.cols()/4)*4;
  for(int j=bulk;j<b.cols();++j){double v=a(0,0)*b(0,j);for(int k=1;k<b.rows();++k)v+=a(0,k)*b(k,j);out(0,j)=v;}return out;
}
M3 skew(const V3& a) { M3 s; s<<0,-a.z(),a.y(),a.z(),0,-a.x(),-a.y(),a.x(),0;return s; }
template<bool Compiled>
V3 point(const DexterousRowLink& l,const V3& p) {return source_product(l.rotation,p)+l.position;}
template<bool Compiled>
Mat jpoint(const DexterousRowLink& l,const V3& p) {return l.linear-source_product(skew(p-l.origin),l.angular);}
template<bool Compiled>
Mat jdir(const DexterousRowLink& l,const V3& d) {return source_product(-skew(d),l.angular);}
void check(bool b,const char* msg) {if(!b)throw std::invalid_argument(msg);}
void validate(const DexterousRowInput& a) {
  const auto nv=a.x.size()-1;
  check(nv>=6,"dexterous rows: x must contain a floating quaternion base");
  check(a.previous_q.size()==nv&&a.prior_q.size()==nv&&a.prior_joint_weight.size()==nv-6,
        "dexterous rows: CARD/prior dimensions");
  check(!a.reference_step||a.reference_step->size()==nv,"dexterous rows: reference step dimensions");
  check(a.x.segment<4>(3).squaredNorm()>0,"dexterous rows: zero quaternion");
  for(const auto& l:a.links) check(l.linear.rows()==3&&l.angular.rows()==3&&l.linear.cols()==nv&&l.angular.cols()==nv,
                                 "dexterous rows: link Jacobian dimensions");
  auto link=[&](int i){check(i>=0&&i<static_cast<int>(a.links.size()),"dexterous rows: link index");};
  for(const auto& p:a.pads) link(p.link);
  for(const auto& p:a.tips) link(p.link);
  for(const auto& p:a.bones) link(p.link);
  for(const auto& p:a.capsules) link(p.link);
  for(const auto& p:a.object) link(p.link);
  if(!a.palm.empty()) link(a.palm_link);
  for(const auto& p:a.palm) link(p.link);
  check(a.finger_pairs>=0&&((a.finger_pairs==0&&a.self_pairs.empty())||
       (a.finger_pairs>0&&!a.self_pairs.empty()&&a.self_pairs.size()%a.finger_pairs==0)),
       "dexterous rows: uniform contiguous self-pair groups required");
  for(const auto& p:a.self_pairs) for(int i=0;i<2;++i)
    check(p[i]>=0&&p[i]<static_cast<int>(a.capsules.size()),"dexterous rows: capsule index");
  check(!a.other_hand||!a.other_hand->empty(),"dexterous rows: empty other hand");
}
// jnp.round is ties-to-even, independent of the host's floating-point rounding mode.
double round_even(double x) {
  double f=std::floor(x),d=x-f;
  return d<.5?f:d>.5?f+1:(std::fmod(f,2.)==0?f:f+1);
}
struct Chart {V3 value;M3 derivative;};
// Differentiate the exact source quat_to_aa branches, including normalization and
// right multiplication by exp(body angular velocity). No small-angle substitute
// beyond the branches already present in model.py (1e-16 and 1e-6).
Chart principal_chart(const Eigen::Vector4d& raw) {
  const double norm=raw.norm();
  Eigen::Vector4d q=raw/norm;
  Eigen::Matrix<double,4,3> dq;
  dq.row(0)=-.5*raw.tail<3>().transpose();
  dq.bottomRows<3>()=.5*(raw[0]*M3::Identity()+skew(raw.tail<3>()));
  dq=((Eigen::Matrix4d::Identity()-q*q.transpose())/norm*dq).eval();
  if(q[0]<0){q=-q;dq=-dq;}
  V3 v=q.tail<3>();double s2=v.squaredNorm();
  double scale;Eigen::RowVector3d dscale;
  if(s2<1e-16) {scale=2/q[0];dscale=(-2/(q[0]*q[0]))*dq.row(0);}
  else {
    const double s=std::sqrt(s2),angle=std::atan2(s,q[0]);
    const Eigen::RowVector3d ds=v.transpose()*dq.bottomRows<3>()/s;
    scale=2*angle/s;
    dscale=2*((q[0]*ds-s*dq.row(0))/(s2+q[0]*q[0])/s-angle*ds/s2);
  }
  return {scale*v,scale*dq.bottomRows<3>()+v*dscale};
}
Chart nearest_chart(const Chart& p,const V3& ref) {
  const double t2=p.value.squaredNorm();
  if(t2<1e-6)return p;
  const double t=std::sqrt(t2);
  const V3 u=p.value/t;
  const double k=round_even((u.dot(ref)-t)/(2*std::numbers::pi));
  const double turns=2*std::numbers::pi*k;
  return {u*(t+turns),((1+turns/t)*M3::Identity()-(turns/(t*t*t))*p.value*p.value.transpose())*p.derivative};
}
// Literal forward-mode primitive ordering of the pinned eager JAX chart.
Chart source_principal(const Eigen::Vector4d& raw,bool compiled=false) {
  const double norm=std::sqrt(std::fma(raw[3],raw[3],std::fma(raw[2],raw[2],std::fma(raw[0],raw[0],raw[1]*raw[1]))));
  Eigen::Vector4d q=raw/norm;
  Eigen::Matrix<double,4,3> dq;
  for(int j=0;j<3;++j) {
    const double dw=-0.,dx=j==0?.5:0.,dy=j==1?.5:0.,dz=j==2?.5:0.;
    dq(0,j)=((raw[0]*dw-raw[1]*dx)-raw[2]*dy)-raw[3]*dz;
    dq(1,j)=((raw[0]*dx+raw[1]*dw)+raw[2]*dz)-raw[3]*dy;
    dq(2,j)=((raw[0]*dy-raw[1]*dz)+raw[2]*dw)+raw[3]*dx;
    dq(3,j)=((raw[0]*dz+raw[1]*dy)-raw[2]*dx)+raw[3]*dw;
    double sum=0.;for(int i=0;i<4;++i){const double v=raw[i]*dq(i,j);sum+=v+v;}
    const double dn=sum*(.5/norm),inv2=1./(norm*norm);
    for(int i=0;i<4;++i)dq(i,j)=compiled?std::fma((-dn)*raw[i],inv2,dq(i,j)/norm):dq(i,j)/norm+((-dn)*raw[i])*inv2;
  }
  if(q[0]<0){q=-q;dq=-dq;}
  const V3 v=q.tail<3>();
  // The compiled chart and its JVP use the same XLA three-lane dot kernel.
  const double s2=compiled?std::fma(v[2],v[2],std::fma(v[0],v[0],v[1]*v[1]))
                          :(v[0]*v[0]+v[1]*v[1])+v[2]*v[2];
  const bool small=s2<1e-16;const double s=std::sqrt(small?1.:s2),angle=std::atan2(s,q[0]);
  const double scale=small?2./q[0]:(2.*angle)/s;
  M3 d;
  for(int j=0;j<3;++j){
    double dot=0.;for(int i=0;i<3;++i)dot=std::fma(v[i],dq(i+1,j),dot);
    const double ds=(small?0.:(dot+dot))*(.5/s);
    const double atan_denominator=compiled?std::fma(s,s,q[0]*q[0])
                                          :std::fma(q[0],q[0],s*s);
    const double atan_ds=q[0]/atan_denominator;
    const double atan_dw=-s/std::fma(s,s,q[0]*q[0]);
    // The compiled three-direction atan2 JVP peels direction zero: its two
    // products are materialized before addition; directions one/two use FMA.
    const double da=compiled&&j==0?ds*atan_ds+dq(0,j)*atan_dw
                                 :std::fma(ds,atan_ds,dq(0,j)*atan_dw);
    const double dscale=small?((-dq(0,j))*2.)*(1./(q[0]*q[0])):std::fma(-(ds*(2.*angle)),1./(s*s),(2.*da)/s);
    // XLA's negative-quaternion branch contracts the scale*dq term; the
    // positive branch contracts dscale*v. The sign selection changes the
    // rounding boundary even though both expressions are algebraically equal.
    for(int i=0;i<3;++i)d(i,j)=compiled&&raw[0]<0
        ?std::fma(scale,dq(i+1,j),dscale*v[i])
        :std::fma(dscale,v[i],scale*dq(i+1,j));
  }
  return {scale*v,d};
}
Chart source_nearest(const Chart& p,const V3& ref,bool compiled=false) {
  const double t2=compiled?std::fma(p.value[2],p.value[2],std::fma(p.value[0],p.value[0],p.value[1]*p.value[1]))
                          :(p.value[0]*p.value[0]+p.value[1]*p.value[1])+p.value[2]*p.value[2];
  if(t2<1e-6)return p;
  const double t=std::sqrt(t2);const V3 u=p.value/t;
  const double k=round_even((((u[0]*ref[0]+u[1]*ref[1])+u[2]*ref[2])-t)/(2*std::numbers::pi));
  const double angle=t+2*std::numbers::pi*k;M3 d;
  for(int j=0;j<3;++j){
    double dot=0.;for(int i=0;i<3;++i)dot=std::fma(p.derivative(i,j),p.value[i],dot);
    const double dt=(dot+dot)*(.5/t);
    for(int i=0;i<3;++i){const double du=std::fma(-(dt*p.value[i]),1./(t*t),p.derivative(i,j)/t);d(i,j)=compiled?std::fma(u[i],dt,du*angle):std::fma(du,angle,u[i]*dt);}
  }
  return {u*angle,d};
}
V3 compiled_chart_delta(const Chart& p,const V3& ref,bool scalar_tail=false) {
  const double t2=std::fma(p.value[2],p.value[2],std::fma(p.value[0],p.value[0],p.value[1]*p.value[1]));
  if(t2<1e-6)return p.value-ref;
  const double t=std::sqrt(t2);const V3 u=p.value/t;
  const double k=round_even((((u[0]*ref[0]+u[1]*ref[1])+u[2]*ref[2])-t)/(2*std::numbers::pi));
  const double angle=std::fma(2*std::numbers::pi,k,t);
  V3 d;for(int i=0;i<3;++i)d[i]=scalar_tail&&i==2?u[i]*angle-ref[i]:std::fma(u[i],angle,-ref[i]);return d;
}
Vec card(const DexterousRowInput& a,const Chart& p) {
  Vec q(a.x.size()-1);q.head<3>()=a.x.head<3>();q.segment<3>(3)=p.value;q.tail(q.size()-6)=a.x.tail(q.size()-6);return q;
}
struct Gap {double gap;V3 pa,pb,normal;int ca,cb;double meters;};
// Compiled residual uses segment_segment_distance, whose fused expression is
// ((p0 + s*d1) - q0) - t*d2. The analytic Jacobian deliberately constructs
// pa and pb separately; these are distinct rounding contexts.
std::pair<double,double> compiled_segment_params(const V3& p0,const V3& p1,const V3& q0,const V3& q1,bool packed=false) {
  const V3 d1=p1-p0,d2=q1-q0,r=p0-q0;
  auto dot=[&](const V3& a,const V3& b){double v=0.;for(int i=0;i<3;++i)v=packed?v+a[i]*b[i]:std::fma(a[i],b[i],v);return v;};
  auto sq=[](const V3& v){return std::fma(v[2],v[2],std::fma(v[0],v[0],v[1]*v[1]));};
  const double a=packed?d1.squaredNorm():sq(d1),e=packed?d2.squaredNorm():sq(d2),b=dot(d1,d2),c=dot(d1,r),f=dot(d2,r);
  const double as=std::max(a,1e-12),es=std::max(e,1e-12),den=std::fma(a,e,-b*b);
  const bool parallel=den<=1e-12*as*es;
  double st=std::clamp(parallel?0.:std::fma(b,f,-c*e)/den,0.,1.);
  double tt=std::fma(b,st,f)/es;
  if(tt<0)st=std::clamp(-c/as,0.,1.);else if(tt>1)st=std::clamp((b-c)/as,0.,1.);
  tt=std::clamp(tt,0.,1.);
  if(e<=1e-12){st=std::clamp(-c/as,0.,1.);tt=0.;}
  return {st,tt};
}
double compiled_segment_gap(const V3& p0,const V3& p1,const V3& q0,const V3& q1,double ra,double rb,bool sequence=false) {
  const auto [st,tt]=compiled_segment_params(p0,p1,q0,q1);
  const V3 d1=p1-p0,d2=q1-q0;
  auto sq=[](const V3& v){return std::fma(v[2],v[2],std::fma(v[0],v[0],v[1]*v[1]));};
  V3 d;for(int i=0;i<3;++i)d[i]=std::fma(-tt,d2[i],std::fma(st,d1[i],p0[i])-q0[i]);
  const double distance=std::sqrt(sq(d)+1e-30);
  return sequence?(distance-ra)-rb:distance+(-ra-rb);
}
template<bool Compiled>
Gap gap(const V3& a0,const V3& a1,const V3& b0,const V3& b1,double ra,double rb,int ca,int cb,bool packed=false) {
  const auto [s,t]=Compiled?compiled_segment_params(a0,a1,b0,b1,packed):dexterous_segment_params(a0,a1,b0,b1);
  V3 pa=a0+s*(a1-a0),pb=b0+t*(b1-b0);
  if constexpr(Compiled)for(int i=0;i<(packed?2:3);++i){pa[i]=std::fma(s,a1[i]-a0[i],a0[i]);pb[i]=std::fma(t,b1[i]-b0[i],b0[i]);}
  const V3 d=pa-pb;
  const double dist=std::sqrt((Compiled&&!packed?std::fma(d[2],d[2],std::fma(d[0],d[0],d[1]*d[1])):d.squaredNorm())+1e-30);
  const double meters=Compiled?dist+(-ra-rb):dist-ra-rb;
  return {meters*mm,pa,pb,d/dist,ca,cb,meters};
}
template<bool Compiled>
std::vector<Gap> self_gaps(const DexterousRowInput& a,bool sequence=false) {
  std::vector<Gap> out;
  if(a.finger_pairs==0)return out;
  const int per=static_cast<int>(a.self_pairs.size())/a.finger_pairs;
  for(int g=0;g<a.finger_pairs;++g) {
    Gap best{};best.gap=std::numeric_limits<double>::infinity();double residual_gap=std::numeric_limits<double>::infinity();
    for(int j=0;j<per;++j) {
      const auto pair=a.self_pairs[g*per+j];const auto& ca=a.capsules[pair[0]];const auto& cb=a.capsules[pair[1]];
      const auto& la=a.links[ca.link];const auto& lb=a.links[cb.link];
      const auto v=gap<Compiled>(point<Compiled>(la,ca.p0),point<Compiled>(la,ca.p1),point<Compiled>(lb,cb.p0),point<Compiled>(lb,cb.p1),ca.radius,cb.radius,pair[0],pair[1],a.self_pairs.size()==90&&g*per+j<88);
      if constexpr(Compiled)residual_gap=std::min(residual_gap,compiled_segment_gap(point<Compiled>(la,ca.p0),point<Compiled>(la,ca.p1),point<Compiled>(lb,cb.p0),point<Compiled>(lb,cb.p1),ca.radius,cb.radius,sequence));
      if(v.gap<best.gap)best=v; // first argmin on ties
    }
    if constexpr(Compiled)best.meters=residual_gap;
    out.push_back(best);
  }
  return out;
}
Vec smooth_delta(const DexterousRowInput& a,const Vec& q,const Chart& p) {
  Vec d=q-a.previous_q;d.segment<3>(3)=nearest_chart(p,a.previous_q.segment<3>(3)).value-a.previous_q.segment<3>(3);
  if(a.reference_step)d-=*a.reference_step;
  return d;
}
} // namespace

template<bool Compiled>
DexterousCostRows dexterous_cost_rows_impl(const DexterousRowInput& a,const DexterousRowConfig& c,double margin,bool sequence=false) {
  validate(a);
  const int nv=static_cast<int>(a.x.size())-1,F=static_cast<int>(a.pads.size()),T=static_cast<int>(a.tips.size()),B=static_cast<int>(a.bones.size());
  // Preserve ravel order: each group's items first, xyz within each item.
  const int reach=0,cone=3*F,slip=6*F,tip=9*F,nrm=tip+3*T,bone=nrm+3*T;
  const int smooth=bone+3*B,self=smooth+nv,orient=self+a.finger_pairs+(a.other_hand?static_cast<int>(a.capsules.size()):0),prior=orient+3*F;
  DexterousCostRows o;
  o.main=Vec::Zero(prior+nv);o.main_jacobian=Mat::Zero(prior+nv,nv);
  o.object=Vec::Zero(a.object.size());o.object_jacobian=Mat::Zero(a.object.size(),nv);
  o.hard=Vec::Zero(a.object.size()+a.palm.size());o.hard_jacobian=Mat::Zero(o.hard.size(),nv);
  auto put=[&](int row,const V3& r,const Mat& J){o.main.segment<3>(row)=r;o.main_jacobian.middleRows(row,3)=J;};
  for(int f=0;f<F;++f) {
    const auto& p=a.pads[f];const auto& l=a.links[p.link];const auto& R=l.rotation;
    const Mat Jp=jpoint<Compiled>(l,l.position);
    const Mat Dc=[&]()->Mat {return source_product(R.transpose(),(source_product(skew(p.anchor-l.position),l.angular)-Jp).eval());}();
    M3 Pt=M3::Identity()-p.normal*p.normal.transpose();
    if constexpr(Compiled)for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      Pt(i,j)=std::fma(-p.normal[i],p.normal[j],i==j?1.:0.);
    const Mat Ds=[&]()->Mat {return source_product(Pt,Dc)/(1+p.alpha);}();
    const V3 sw=point<Compiled>(l,p.point);
    const V3 nw=[&]()->V3 {return source_product(R,p.normal);}();
    const double wa=p.rho*c.w_c*p.active;
     put(reach+3*f,wa*(sw-p.anchor)*mm,wa*mm*(jpoint<Compiled>(l,sw)+source_product(R,Ds))); 
    const double wc=wa*std::sqrt(c.lam)*c.r_mm*sqrt_half;
    // sliding_contact normalizes n0 even when ds is zero; analytic source assumes
    // the fitted geometry's unit normals and tangent-projected shape operators.
     put(cone+3*f,wc*(source_product(R,(p.normal/sliding_normal_norm(p.normal)).eval())-p.direction),wc*(jdir<Compiled>(l,nw)+source_product(R,source_product(p.shape,Ds)))); 
    const double ws=p.rho*c.w_fix*p.active*p.previous_valid;
    put(slip+3*f,ws*(p.point-p.previous)*mm,(ws*mm)*Ds);
    const V3 pd=[&]()->V3 {return source_product(R,p.palmar);}();
    const double wo=p.rho*p.active*p.orient_gate*c.w_orient*sqrt_half;
    put(orient+3*f,wo*(pd-p.direction),wo*jdir<Compiled>(l,pd));
  }
  for(int i=0;i<T;++i) {
    const auto& t=a.tips[i];const auto& l=a.links[t.link];const double sfw=std::sqrt(t.weight);
    const V3 apex=point<Compiled>(l,t.apex);
    const V3 belly=[&]()->V3 {return source_product(l.rotation,t.belly);}();
    put(tip+3*i,c.w_tip*sfw*(apex-t.target_apex)*mm,c.w_tip*sfw*mm*jpoint<Compiled>(l,apex));
    put(nrm+3*i,c.w_n*sqrt_half*sfw*(belly-t.target_normal),c.w_n*sqrt_half*sfw*jdir<Compiled>(l,belly));
  }
  for(int i=0;i<B;++i) {
    const auto& b=a.bones[i];const auto& l=a.links[b.link];
    const V3 axis=[&]()->V3 {return source_product(l.rotation,b.axis);}();
    const double w=c.w_b*sqrt_half*std::sqrt(b.weight);
    put(bone+3*i,w*(axis-b.target),w*jdir<Compiled>(l,axis));
  }
  const Chart p=principal_chart(a.x.segment<4>(3));const Vec q=card(a,p);
  const auto prev=source_nearest(source_principal(a.x.segment<4>(3),Compiled),a.previous_q.segment<3>(3),Compiled),pr=source_nearest(source_principal(a.x.segment<4>(3),Compiled),a.prior_q.segment<3>(3),Compiled);
  Vec ds=smooth_delta(a,q,p),dp=q-a.prior_q;dp.segment<3>(3)=pr.value-a.prior_q.segment<3>(3);
  if constexpr(Compiled){
    const auto principal=source_principal(a.x.segment<4>(3),true);
    ds.segment<3>(3)=compiled_chart_delta(principal,a.previous_q.segment<3>(3),true);
    if(a.reference_step)ds.segment<3>(3)-=a.reference_step->segment<3>(3);
    // The compiled prior concatenate kernel contracts the first two chart
    // lanes, then materializes the third product before subtracting the prior.
    // This is the same scalar tail boundary as the smooth residual above.
    dp.segment<3>(3)=compiled_chart_delta(principal,a.prior_q.segment<3>(3),true);
  }

  Vec ws=Vec::Constant(nv,c.w_theta);ws.head<3>().setConstant(c.w_t*mm);ws.segment<3>(3).setConstant(c.w_omega);
  Vec wp(nv);wp.head<3>().setConstant(a.prior_translation_weight*mm);wp.segment<3>(3).setConstant(a.prior_rotation_weight);wp.tail(nv-6)=a.prior_joint_weight;
  o.main.segment(smooth,nv)=a.has_previous*ws.cwiseProduct(ds);
  o.main.segment(prior,nv)=a.has_previous*wp.cwiseProduct(dp);
  Mat js=ws.asDiagonal(),jp=wp.asDiagonal();
  js.block<3,3>(3,3)=c.w_omega*prev.derivative;jp.block<3,3>(3,3)=a.prior_rotation_weight*pr.derivative;
  o.main_jacobian.middleRows(smooth,nv)=a.has_previous*js;o.main_jacobian.middleRows(prior,nv)=a.has_previous*jp;
  const auto gaps=self_gaps<Compiled>(a,sequence);
  for(int i=0;i<a.finger_pairs;++i) {
    const auto& g=gaps[i];const auto& la=a.links[a.capsules[g.ca].link];const auto& lb=a.links[a.capsules[g.cb].link];
    o.main[self+i]=c.w_self*std::max(Compiled?std::fma(-mm,g.meters,c.m_mm):c.m_mm-g.gap,0.);
     o.main_jacobian.row(self+i)=(c.m_mm-g.gap>0?-c.w_self*mm:0.)*source_row_product(g.normal.transpose(),(jpoint<Compiled>(la,g.pa)-jpoint<Compiled>(lb,g.pb)).eval()); 
  }
  if(a.other_hand)for(int i=0;i<static_cast<int>(a.capsules.size());++i) {
    const auto& ca=a.capsules[i];const auto& l=a.links[ca.link];
    Gap best{};best.gap=std::numeric_limits<double>::infinity();best.meters=std::numeric_limits<double>::infinity();double residual_gap=std::numeric_limits<double>::infinity();
    const V3 a0=point<Compiled>(l,ca.p0),a1=point<Compiled>(l,ca.p1);
    for(const auto& cb:*a.other_hand) {
      // The compiled analytic normal constructs both closest points with FMA
      // in all three coordinates, then subtracts and reduces their distance.
      auto v=gap<Compiled>(a0,a1,cb.p0,cb.p1,ca.radius,cb.radius,i,0);
      if constexpr(Compiled) {
        // Original other_hand_gaps supplies both residual and Jacobian argmin.
        // Its distance expression and sequential radius subtraction have a
        // separate rounding context from the analytic normal above.
        const double meters=compiled_segment_gap(a0,a1,cb.p0,cb.p1,ca.radius,cb.radius,true);
        residual_gap=std::min(residual_gap,meters);
        v.gap=meters*mm;
        v.meters=meters;
      } else {
        const auto [ss,tt]=dexterous_segment_params(a0,a1,cb.p0,cb.p1);
        const V3 diff=((a0+ss*(a1-a0))-cb.p0)-tt*(cb.p1-cb.p0);
        const double square=(diff[0]*diff[0]+diff[1]*diff[1])+diff[2]*diff[2];
        v.gap=(std::sqrt(square+1e-30)-ca.radius-cb.radius)*mm;
      }
      // Select in meters before conversion to mm, as original argmin(g).
      if(Compiled?v.meters<best.meters:v.gap<best.gap)best=v; // first tie wins
    }
    const int row=self+a.finger_pairs+i;
    o.main[row]=c.w_hh*std::max(Compiled?std::fma(-mm,residual_gap,c.hh_m_mm):c.hh_m_mm-best.gap,0.);
     o.main_jacobian.row(row)=(c.hh_m_mm-best.gap>0?-c.w_hh*mm:0.)*source_row_product(best.normal.transpose(),jpoint<Compiled>(l,best.pa)); 
  }
  for(int i=0;i<static_cast<int>(a.object.size());++i) {
    const auto& obj=a.object[i];const auto& l=a.links[obj.link];const V3 X=point<Compiled>(l,obj.point);
    const double raw=-(obj.normal.dot(X)+obj.offset),depth=std::max(raw,0.)*mm*a.has_object;
    const Eigen::RowVectorXd dD=[&]()->Eigen::RowVectorXd {return (raw>0?-mm*a.has_object:0.)*source_row_product(obj.normal.transpose(),jpoint<Compiled>(l,X));}();
    o.object[i]=obj.valid*c.w_obj*std::max(Compiled?std::fma(std::max(raw,0.),mm*a.has_object,-c.eps_mm):depth-c.eps_mm,0.);
     o.object_jacobian.row(i)=(depth>c.eps_mm?obj.valid*c.w_obj:0.)*dD; 
    o.hard[i]=obj.valid>0?(Compiled?std::fma(-std::max(raw,0.),mm*a.has_object,c.delta_max_mm-margin):c.delta_max_mm-margin-depth):100.;
    o.hard_jacobian.row(i)=static_cast<double>(obj.valid>0)*(-dD);
  }
  for(int i=0;i<static_cast<int>(a.palm.size());++i) {
    const auto& p0=a.palm[i];const auto& l=a.links[p0.link];const auto& palm=a.links[a.palm_link];
    const V3 X=point<Compiled>(l,p0.point);
    const V3 Xp=[&]()->V3 {return source_product(palm.rotation.transpose(),(X-palm.position).eval());}();
    const Mat dXp=[&]()->Mat {
      const Mat rhs=jpoint<Compiled>(l,X)-jpoint<Compiled>(palm,palm.position)+source_product(skew(X-palm.position),palm.angular);
      Mat result=source_product(palm.rotation.transpose(),rhs);
      // Pinned XLA CPU packs columns 0/1 into unfused lanes. The
      // 18-row standalone shape packs 16; compiled SHARPA packs all 280;
      // compiled Dex5 (9 palm tests x 26 DoF) packs 232 of 234 elements.
      // Column 2 and the scalar tail retain FMA.
      const int unfused_count = a.palm.size()==2 && nv==9 ? 16 :
          Compiled && a.palm.size()==10 && nv==28 ? 280 :
          Compiled && a.palm.size()==9 && nv==26 ? 232 : 0;
      for(int r=0;r<2;++r)for(int j=0;j<nv;++j)if(i*nv+j<unfused_count){
        double v=0.;for(int k=0;k<3;++k)v+=palm.rotation(k,r)*rhs(k,j);result(r,j)=v;
      }
      return result;
    }();
    const int row=static_cast<int>(a.object.size())+i;
    if constexpr(Compiled) {
      const double dot=source_product(p0.normal.transpose(),Xp)(0,0);
      o.hard[row]=std::fma(dot+p0.plane_offset-p0.cover_radius,mm,-(c.m_mm+margin));
    } else o.hard[row]=(p0.normal.dot(Xp)+p0.plane_offset-p0.cover_radius)*mm-c.m_mm-margin;
     o.hard_jacobian.row(row)=mm*source_row_product(p0.normal.transpose(),dXp); 
  }
  return o;
}

template<bool Compiled>
DexterousCardCosts dexterous_card_costs_impl(const DexterousRowInput& a,const DexterousRowConfig& c,const Vec& depths) {
  validate(a);DexterousCardCosts o;
  for(const auto& p:a.pads) {
    const auto& l=a.links[p.link];const V3 sw=point<Compiled>(l,p.point);
    const V3 nw=[&]()->V3 {return source_product(l.rotation,p.normal);}();
    const double rho2=p.rho*p.rho*p.active;
    o.reach+=rho2*(c.w_c*c.w_c)*((sw-p.anchor)*mm).squaredNorm();
    o.cone+=rho2*(c.w_c*c.w_c)*c.lam*(c.r_mm*c.r_mm)*(1-nw.dot(p.direction));
    o.anti_slip+=rho2*(c.w_fix*c.w_fix)*((p.point-p.previous)*mm).squaredNorm()*p.previous_valid;
  }
  for(const auto& t:a.tips) {
    const auto& l=a.links[t.link];
    o.style_tip+=t.weight*((point<Compiled>(l,t.apex)-t.target_apex)*mm).squaredNorm();
     o.style_normal+=t.weight*(1-V3(source_product(l.rotation,t.belly)).dot(t.target_normal)); 
  }
  o.style_tip*=c.w_tip*c.w_tip;o.style_normal*=c.w_n*c.w_n;
     for(const auto& b:a.bones)o.style_bone+=b.weight*(1-V3(source_product(a.links[b.link].rotation,b.axis)).dot(b.target)); 
  o.style_bone*=c.w_b*c.w_b;
  const auto p=principal_chart(a.x.segment<4>(3));const Vec d=smooth_delta(a,card(a,p),p);
  o.smooth=a.has_previous*(c.w_theta*c.w_theta*d.tail(d.size()-6).squaredNorm()+c.w_t*c.w_t*(d.head<3>()*mm).squaredNorm()+c.w_omega*c.w_omega*d.segment<3>(3).squaredNorm());
  for(const auto& g:self_gaps<Compiled>(a)){const double r=std::max(c.m_mm-g.gap,0.);o.collision_self+=r*r;}
  o.collision_self*=c.w_self*c.w_self;
  for(int i=0;i<depths.size();++i){const double r=std::max(depths[i]-c.eps_mm,0.);o.collision_object+=r*r;}
  o.collision_object*=c.w_obj*c.w_obj;
  return o;
}
DexterousCostRows dexterous_cost_rows(const DexterousRowInput& a,const DexterousRowConfig& c,double m,ArithmeticProfile profile) {
  return dexterous_cost_rows(a,c,m,profile,RowExecutionContext::Materialized);
}
DexterousCostRows dexterous_cost_rows(const DexterousRowInput& a,const DexterousRowConfig& c,double m,ArithmeticProfile profile,RowExecutionContext context) {
  if(profile!=ArithmeticProfile::Legacy&&profile!=ArithmeticProfile::EagerReference)
    throw std::invalid_argument("unknown hand arithmetic profile");
  if(context==RowExecutionContext::CompiledSolver||context==RowExecutionContext::CompiledSequence) {
    if(profile!=ArithmeticProfile::Legacy)throw std::invalid_argument("compiled solver requires production Legacy arithmetic");
    return dexterous_cost_rows_impl<true>(a,c,m,context==RowExecutionContext::CompiledSequence);
  }
  if(context!=RowExecutionContext::Materialized)throw std::invalid_argument("unknown hand row execution context");
  return dexterous_cost_rows_impl<false>(a,c,m);
}
DexterousCardCosts dexterous_card_costs(const DexterousRowInput& a,const DexterousRowConfig& c,const Vec& d,ArithmeticProfile profile) {
  if(profile!=ArithmeticProfile::Legacy&&profile!=ArithmeticProfile::EagerReference)
    throw std::invalid_argument("unknown hand arithmetic profile");
  return dexterous_card_costs_impl<false>(a,c,d);
}
} // namespace htmr::emr
