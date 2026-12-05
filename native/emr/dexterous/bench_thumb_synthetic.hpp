// Native procedural training geometry ported from EMR human/synthetic.py and
// human/hand.py. EMR license: native/reference/EMR-LICENSE. Primitive icosahedron
// coordinates follow trimesh (native/reference/Trimesh-LICENSE.md).
#pragma once
#include "bench_thumb_random.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace htmr::emr::bench_thumb_detail {
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
using Pose=Eigen::Isometry3d;
using Angles=Eigen::Matrix<double,5,4,Eigen::RowMajor>;
inline V3 unit(const V3 &v) {return v/std::max(v.norm(),1e-12);}
inline double smooth(double x) {x=std::clamp(x,0.,1.);return x*x*(3.-2.*x);}
inline M3 rotation(int axis,double a) {
  M3 r=M3::Identity();int i=(axis+1)%3,j=(axis+2)%3;
  r(i,i)=r(j,j)=std::cos(a);r(i,j)=-std::sin(a);r(j,i)=std::sin(a);return r;
}
inline M3 palm_frame(const std::array<V3,5> &bases) {
  V3 f=unit(bases[2]),a=bases[4]-bases[1];a=unit(a-a.dot(f)*f);
  M3 w;w.col(0)=f;w.col(1)=a;w.col(2)=f.cross(a);return w;
}
struct Shape {
  std::array<V3,5> bases{{{.024,.020,-.007},{.074,.021,0},{.077,0,.001},{.072,-.018,0},{.065,-.034,-.002}}};
  std::array<std::array<double,3>,5> lengths{{{.044,.031,.027},{.041,.023,.021},{.044,.026,.022},{.042,.025,.021},{.033,.019,.019}}};
  std::array<std::array<double,4>,5> radii{{{.0115,.0102,.0094,.0088},{.0095,.0085,.0078,.0072},{.0098,.0088,.0080,.0074},{.0092,.0082,.0075,.0070},{.0082,.0074,.0068,.0064}}};
  double back=-.012,top=.011,bottom=-.016;
  void vary(umr::Pcg64 &rng) {
    double g=1.+.03*standard_normal(rng);
    for(auto &b:bases)b*=g;
    for(auto &l:lengths)for(double &v:l)v=v*g*(1.+.02*standard_normal(rng));
    for(auto &r:radii)for(double &v:r)v*=g;
    back*=g;top*=g;bottom*=g;
  }
  std::array<M3,5> rest() const {
    std::array<M3,5> r;V3 x=unit(V3(.8,.52,-.28)),p(0,-.8,-.6),z=-unit(p-p.dot(x)*x);
    r[0].col(0)=x;r[0].col(1)=z.cross(x);r[0].col(2)=z;
    constexpr double splay[]{.07,0.,-.07,-.16};
    for(int k=1;k<5;++k)r[k]=rotation(2,splay[k-1]);
    return r;
  }
  double front(double y) const {
    for(int k=4;k>=2;--k)if(y<bases[k-1][1]) {
      if(y<=bases[4][1])return bases[4][0]+.004;
      double s=(y-bases[k][1])/(bases[k-1][1]-bases[k][1]);
      return bases[k][0]+s*(bases[k-1][0]-bases[k][0])+.004;
    }
    return bases[1][0]+.004;
  }
  std::array<double,3> profile(int k,double s) const {
    const auto &l=lengths[k];const auto &r=radii[k];double end=l[0]+l[1]+l[2]-r[3],dip=l[0]+l[1];
    double body=std::min(s,end),radius;
    if(body<=0)radius=r[0];else if(body<l[0])radius=r[0]+body/l[0]*(r[1]-r[0]);
    else if(body<dip)radius=r[1]+(body-l[0])/l[1]*(r[2]-r[1]);
    else radius=r[2]+(body-dip)/(end-dip)*(r[3]-r[2]);
    double u=(body-dip)/l[2],bump=std::abs(u-.5)<.25?.5*(1.+std::cos(std::numbers::pi*(u-.5)/.25)):0.;
    double cap=std::sqrt(std::clamp(1.-std::pow(std::max(s-end,0.)/r[3],2),0.,1.));
    double y=cap*radius;return {y,1.05*(1.+.18*bump)*y,.92*y};
  }
  bool inside_palm(const V3 &p) const {
    double lo=bases[4][1]-radii[4][0]-.003,hi=bases[1][1]+radii[1][0]+.003;
    V3 u(2.*(p[0]-back)/(front(p[1])-back)-1.,(2.*p[1]-(hi+lo))/(hi-lo),
         (2.*p[2]-(top+bottom))/(top-bottom));
    return u.array().abs().pow(4).sum()<1.-1e-6;
  }
  bool inside_tube(int k,const V3 &p,const M3 &r) const {
    V3 q=r.transpose()*(p-bases[k]);double end=lengths[k][0]+lengths[k][1]+lengths[k][2];
    if(q[0]<=-.6*radii[k][0]||q[0]>=end)return false;
    auto radii_at=profile(k,q[0]);double z=q[2]<0?radii_at[1]:radii_at[2];
    return std::pow(q[1]/radii_at[0],2)+std::pow(q[2]/z,2)<1.-1e-6;
  }
};
struct Vertex {
  V3 rest;
  int finger=-1,region=15,parent=0,child=0;
  double weight=0;
  bool palmar=false;
};
struct SyntheticHand {
  Shape shape;
  std::array<M3,5> rest;
  std::array<Pose,16> inverse_rest;
  std::vector<Vertex> vertices;
  std::vector<Eigen::Vector3i> faces;
  std::array<int,5> apex{};
  std::array<Pose,16> bones(const Angles &q) const {
    std::array<Pose,16> b;b[0]=Pose::Identity();
    for(int k=0;k<5;++k) {
      int n=1+3*k;b[n]=Pose::Identity();
      b[n].linear()=rest[k]*rotation(2,q(k,1))*rotation(1,q(k,0));
      b[n].translation()=shape.bases[k];
      for(int s=1;s<3;++s) {
        Pose step=Pose::Identity();step.linear()=rotation(1,q(k,s+1));
        step.translation()[0]=shape.lengths[k][s-1];b[n+s]=b[n+s-1]*step;
      }
    }return b;
  }
  std::vector<V3> pose(const Angles &q) const {
    auto b=bones(q);for(int i=0;i<16;++i)b[i]=b[i]*inverse_rest[i];
    std::vector<V3> out;out.reserve(vertices.size());
    for(const auto &v:vertices)out.push_back((1.-v.weight)*(b[v.parent]*v.rest)+v.weight*(b[v.child]*v.rest));
    return out;
  }
  std::vector<V3> normals(const std::vector<V3> &p) const {
    std::vector<V3> n(p.size(),V3::Zero());
    for(const auto &f:faces){V3 fn=(p[f[1]]-p[f[0]]).cross(p[f[2]]-p[f[0]]);for(int i:f)n[i]+=fn;}
    for(auto &v:n)v=unit(v);
    return n;
  }
  explicit SyntheticHand(Shape s={}) : shape(std::move(s)),rest(shape.rest()) {
    // Rounded palm: a three-times-subdivided icosahedron, then L4 normalization.
    constexpr double a=.5257311121191336,b=.85065080835204;
    std::vector<V3> ico{{-a,b,0},{a,b,0},{-a,-b,0},{a,-b,0},{0,-a,b},{0,a,b},
      {0,-a,-b},{0,a,-b},{b,0,-a},{b,0,a},{-b,0,-a},{-b,0,a}};
    std::vector<Eigen::Vector3i> tri{{0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},{1,5,9},
      {5,11,4},{11,10,2},{10,7,6},{7,1,8},{3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
      {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}};
    for(int level=0;level<3;++level) {
      std::map<std::pair<int,int>,int> mid;std::vector<Eigen::Vector3i> next;
      auto midpoint=[&](int i,int j){auto key=std::minmax(i,j);auto pair=std::pair{key.first,key.second};
        if(auto it=mid.find(pair);it!=mid.end())return it->second;
        int index=ico.size();ico.push_back(.5*(ico[i]+ico[j]));mid[pair]=index;return index;};
      for(const auto &f:tri){int ab=midpoint(f[0],f[1]),bc=midpoint(f[1],f[2]),ca=midpoint(f[2],f[0]);
        next.push_back({f[0],ab,ca});next.push_back({ab,f[1],bc});next.push_back({ca,bc,f[2]});next.push_back({ab,bc,ca});}
      for(auto &p:ico){double n=p.norm();p+=(p/n)*(1.-n);}tri=std::move(next);
    }
    double ylo=shape.bases[4][1]-shape.radii[4][0]-.003,yhi=shape.bases[1][1]+shape.radii[1][0]+.003;
    for(V3 u:ico){u/=std::pow(u.array().abs().pow(4).sum(),.25);double y=.5*(yhi+ylo)+.5*(yhi-ylo)*u[1];
      Vertex v;v.rest={shape.back+.5*(u[0]+1.)*(shape.front(y)-shape.back),y,
        .5*(shape.top+shape.bottom)+.5*(shape.top-shape.bottom)*u[2]};vertices.push_back(v);}
    faces=std::move(tri);
    for(int k=0;k<5;++k) {
      const auto &l=shape.lengths[k];const auto &r=shape.radii[k];
      double end=l[0]+l[1]+l[2]-r[3];std::vector<double> stations{-.6*r[0]};
      const int rings[]{7,5,5};const double start[]{0,l[0],l[0]+l[1]},finish[]{l[0],l[0]+l[1],end};
      for(int seg=0;seg<3;++seg)for(int i=0;i<rings[seg];++i)
        stations.push_back(start[seg]+(finish[seg]-start[seg])*i/(seg==2?rings[seg]-1:rings[seg]));
      for(int i=1;i<=4;++i)stations.push_back(end+r[3]*std::sin(.5*std::numbers::pi*i/5.));
      int offset=vertices.size();
      auto vertex=[&](double s,double y,double z,bool palmar){
        Vertex v;v.finger=k;v.rest=shape.bases[k]+rest[k]*V3(s,y,z);v.palmar=palmar;
        const double joints[]{0,l[0],l[0]+l[1]};int nearest=0;
        for(int i=1;i<3;++i)if(std::abs(s-joints[i])<std::abs(s-joints[nearest]))nearest=i;
        double h=.6*r[nearest];v.weight=smooth((s-joints[nearest]+h)/(2.*h));
        v.parent=nearest==0?0:3*k+nearest;v.child=1+3*k+nearest;
        int dominant=v.weight>.5?v.child:v.parent;v.region=dominant?dominant-1:15;vertices.push_back(v);
      };
      for(double s:stations){auto rr=shape.profile(k,s);for(int j=0;j<16;++j){double phi=2.*std::numbers::pi*j/16.;
        double y=rr[0]*std::cos(phi),z=(std::sin(phi)<0?rr[1]:rr[2])*std::sin(phi);
        vertex(s,y,z,-z>.3*std::hypot(y,z));}}
      vertex(l[0]+l[1]+l[2],0,0,false);
      for(int i=0;i<int(stations.size())-1;++i) {
        for(int j=0;j<16;++j)faces.push_back({offset+16*i+j,offset+16*i+(j+1)%16,offset+16*(i+1)+(j+1)%16});
        for(int j=0;j<16;++j)faces.push_back({offset+16*i+j,offset+16*(i+1)+(j+1)%16,offset+16*(i+1)+j});
      }
      int last=offset+16*(stations.size()-1),tip=offset+16*stations.size();
      for(int j=0;j<16;++j)faces.push_back({last+j,last+(j+1)%16,tip});
    }
    std::vector<bool> hidden(vertices.size()),keep(vertices.size());
    for(size_t i=0;i<vertices.size();++i){const auto &v=vertices[i];hidden[i]=v.finger!=-1&&shape.inside_palm(v.rest);
      for(int k=0;k<5;++k)if(v.finger!=k)hidden[i]=hidden[i]||shape.inside_tube(k,v.rest,rest[k]);}
    std::vector<Eigen::Vector3i> visible;for(const auto &f:faces)if(!hidden[f[0]]&&!hidden[f[1]]&&!hidden[f[2]]){
      visible.push_back(f);for(int i:f)keep[i]=true;}
    std::vector<int> indices(vertices.size());std::vector<Vertex> kept;
    for(size_t i=0;i<vertices.size();++i)if(keep[i]){indices[i]=kept.size();kept.push_back(vertices[i]);}
    for(auto &f:visible)for(int &i:f)i=indices[i];
    vertices=std::move(kept);faces=std::move(visible);
    auto rest_bones=bones(Angles::Zero());for(int i=0;i<16;++i)inverse_rest[i]=rest_bones[i].inverse();
    std::vector<V3> points;for(const auto &v:vertices)points.push_back(v.rest);auto n=normals(points);
    for(int k=0;k<5;++k){int region=3*k+2;V3 axis=rest[k].col(0),palmar=V3::Zero();
      double lo=std::numeric_limits<double>::infinity(),hi=-lo;
      for(size_t i=0;i<vertices.size();++i)if(vertices[i].region==region){double t=points[i].dot(axis);lo=std::min(lo,t);hi=std::max(hi,t);if(vertices[i].palmar)palmar+=n[i];}
      palmar=unit(palmar-palmar.dot(axis)*axis);
      std::vector<int> candidates;double height=-std::numeric_limits<double>::infinity();
      for(size_t i=0;i<vertices.size();++i)if(vertices[i].region==region&&vertices[i].palmar&&points[i].dot(axis)>=hi-2./3.*(hi-lo)){
        candidates.push_back(i);height=std::max(height,points[i].dot(palmar));}
      V3 center=V3::Zero();std::vector<int> plateau;
      for(int i:candidates)if(points[i].dot(palmar)>=height-.001){plateau.push_back(i);center+=points[i];}
      if(plateau.empty())throw std::runtime_error("synthetic thumb: no distal apex");
      center/=plateau.size();double best=std::numeric_limits<double>::infinity();
      for(int i:plateau){double d=(points[i]-center).norm();if(d<best){best=d;apex[k]=i;}}
    }
  }
  std::vector<int> thumb_neighbours(const Angles &initial) const {
    auto p=pose(initial);std::vector<int> ids;
    for(size_t i=0;i<vertices.size();++i)if(vertices[i].region==2&&vertices[i].palmar&&
        (p[i]-p[apex[0]]).norm()<=.003)ids.push_back(i);
    if(std::find(ids.begin(),ids.end(),apex[0])==ids.end())ids.push_back(apex[0]);
    return ids;
  }
  Eigen::Matrix<double,1,12> features(const Angles &q,const M3 &wrist,
                                     const std::vector<int> &neighbours) const {
    auto b=bones(q);auto n=normals(pose(q));V3 pad=V3::Zero();for(int i:neighbours)pad+=n[i];
    Eigen::Matrix<double,1,12> x;M3 transform=wrist*palm_frame(shape.bases).transpose();
    for(int k=0;k<3;++k)x.segment<3>(3*k)=(transform*b[1+k].linear().col(0)).transpose();
    x.tail<3>()=(transform*unit(pad)).transpose();return x;
  }
};
struct Object {
  int kind=0; // 0 sphere, 1 cylinder, 2 box
  V3 size=V3::Zero();Pose pose=Pose::Identity();
  double sdf(const V3 &hand_point) const {
    V3 p=pose.inverse()*hand_point;
    if(kind==0)return p.norm()-size[0];
    if(kind==1){Eigen::Vector2d q(std::hypot(p[0],p[1])-size[0],std::abs(p[2])-.5*size[1]);return q.cwiseMax(0.).norm()+std::min(q.maxCoeff(),0.);}
    V3 q=p.cwiseAbs()-.5*size;return q.cwiseMax(0.).norm()+std::min(q.maxCoeff(),0.);
  }
};
inline Eigen::RowVector4d synergy(double mcp,double pip,double dip,double abd=0) {
  return Eigen::RowVector4d(mcp,abd,pip,dip)*(std::numbers::pi/180.);
}
struct Plan {Object object;Angles open=Angles::Zero(),closed=Angles::Zero();bool seat=false,seat_thumb=false;double target=0;};
inline Plan plan_for(SyntheticHand &h,int preset,umr::Pcg64 &rng) {
  Plan p;double draw=uniform(rng,-1.,1.);
  if(preset==0){p.object.kind=1;p.object.size={.025*(1.+.08*draw),.16,0};double a=20.*std::numbers::pi/180.;
    V3 z(std::sin(a),std::cos(a),0),x(std::cos(a),-std::sin(a),0);p.object.pose.linear().col(0)=x;p.object.pose.linear().col(1)=z.cross(x);p.object.pose.linear().col(2)=z;
    p.object.pose.translation()=V3(.055,0,h.shape.bottom-p.object.size[0]-.010);
    p.open.row(0)=synergy(-40,0,0,-10);p.closed.row(0)=synergy(30,60,60,40);
    for(int k=1;k<5;++k)p.closed.row(k)=synergy(85,100,70);
    p.seat=true;p.seat_thumb=true;p.target=-.001;
  }else if(preset==1){p.object.size[0]=.024*(1.+.08*draw);
    p.open.row(0)=synergy(-25,0,0);p.open.row(1)=p.open.row(2)=synergy(10,5,5);p.open.row(3)=synergy(20,30,20,-15);p.open.row(4)=synergy(25,35,25,-20);
    p.closed.row(0)=synergy(40,45,30);p.closed.row(1)=p.closed.row(2)=synergy(75,70,40);p.closed.row(3)=synergy(25,25,15,-15);p.closed.row(4)=synergy(30,25,15,-20);
    auto v=h.pose(p.open+.55*(p.closed-p.open)),n=h.normals(v);V3 center=V3::Zero();for(int k=0;k<3;++k)center+=v[h.apex[k]]+p.object.size[0]*n[h.apex[k]];p.object.pose.translation()=center/3.;
  }else if(preset==2){p.object.kind=2;double scale=1.+.08*draw;p.object.size={.020*scale,.050*scale,.004};
    p.open.row(0)=synergy(-30,0,0);p.open.row(1)=synergy(55,85,45);p.open.row(2)=synergy(65,90,50);p.open.row(3)=synergy(70,90,50);p.open.row(4)=synergy(75,90,50);p.closed=p.open;p.closed.row(0)=synergy(30,20,40);
    auto bone=h.bones(p.open)[5];auto v=h.pose(p.open);double length=h.shape.lengths[1][1],side=-std::numeric_limits<double>::infinity();
    for(size_t i=0;i<v.size();++i)if(h.vertices[i].region==4){V3 local=bone.inverse()*v[i];if(std::abs(local[0]-.5*length)<.25*length)side=std::max(side,local[1]);}
    if(!std::isfinite(side))throw std::runtime_error("synthetic thumb: no index middle side");
    double squeeze=uniform(rng,.001,.002);M3 r;r.col(0)=V3(1,0,0);r.col(1)=V3(0,0,-1);r.col(2)=V3(0,1,0);
    p.object.pose.linear()=bone.linear()*r;p.object.pose.translation()=bone*V3(.65*length,side+.5*p.object.size[2]-squeeze,.5*p.object.size[1]-h.shape.radii[1][1]);
  }else{p.object.kind=2;double scale=1.+.08*draw;p.object.size={.20*scale,.13*scale,.05};p.object.pose.translation()=V3(.075,-.005,h.shape.bottom-.5*p.object.size[2]-.010);
    p.open.row(0)=synergy(-25,0,0);p.closed.row(0)=p.open.row(0);for(int k=1;k<5;++k){p.open.row(k)=synergy(-5,0,0);p.closed.row(k)=synergy(45,10,5);}p.seat=true;p.target=-.0015;
  }
  return p;
}
inline double thumb_closure(const SyntheticHand &hand,Plan &p,double squeeze) {
  if(p.seat){auto v=hand.pose(p.open);auto gap=[&](double lam){double best=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<v.size();++i)if(hand.vertices[i].region>=15||(p.seat_thumb&&hand.vertices[i].region==0))best=std::min(best,p.object.sdf(v[i]+V3(0,0,-lam)));
    return best-p.target;};
    double lo=-.05,previous=gap(lo),hi=lo;bool found=false;
    for(int i=1;i<=200;++i){hi=-.05+.001*i;double next=gap(hi);if(previous>0&&next<=0){found=true;break;}lo=hi;previous=next;}
    if(!found)throw std::runtime_error("synthetic thumb: cannot seat object");
    for(int i=0;i<40;++i){double mid=.5*(lo+hi);if(gap(mid)>0)lo=mid;else hi=mid;}
    p.object.pose.translation()+=V3(0,0,.5*(lo+hi));
  }
  if((p.closed.row(0)-p.open.row(0)).norm()==0)return 0.;
  auto gap=[&](double s){Angles q=p.open;q.row(0)+=s*(p.closed.row(0)-p.open.row(0));auto v=hand.pose(q);double best=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<v.size();++i)if(hand.vertices[i].finger==0&&hand.vertices[i].region<15&&!(p.seat_thumb&&hand.vertices[i].region==0))best=std::min(best,p.object.sdf(v[i]));
    return best+squeeze;};
  if(gap(0)<=0)return 0.;
  double lo=0,hi=0;bool found=false;
  for(int i=1;i<=40;++i){hi=double(i)/40.;if(gap(hi)<=0){found=true;break;}lo=hi;}
  if(!found)return 1.;
  for(int i=0;i<30;++i){double mid=.5*(lo+hi);if(gap(mid)>0)lo=mid;else hi=mid;}
  return .5*(lo+hi);
}
inline Eigen::MatrixXd synthetic_episode_features(int preset,int seed,const M3 &wrist) {
  umr::Pcg64 rng{uint64_t(seed)};Shape shape;shape.vary(rng);SyntheticHand h(shape);Plan p=plan_for(h,preset,rng);
  uniform(rng,-std::numbers::pi,std::numbers::pi); // Global yaw cancels in R_init^T directions.
  double squeeze=uniform(rng,.001,.002);for(int k=1;k<5;++k)uniform(rng,.001,.002);
  double closure=thumb_closure(h,p,squeeze);auto neighbours=h.thumb_neighbours(p.open);
  constexpr int durations[]{15,12,6,15,6,15,9,12};Eigen::MatrixXd x(90,12);int frame=0;
  for(int phase=0;phase<8;++phase)for(int i=1;i<=durations[phase];++i){double tau=double(i)/durations[phase];
    double sigma=phase==0||phase==7?0.:phase==1?smooth(tau):phase==6?1.-smooth(tau):1.;
    Angles q=p.open;q.row(0)+=sigma*closure*(p.closed.row(0)-p.open.row(0));
    // Other fingers and global wrist translations do not enter thumb features.
    x.row(frame++)=h.features(q,wrist,neighbours);
  }return x;
}
inline Eigen::MatrixXd synthetic_sweep_features(int seed,const M3 &wrist) {
  SyntheticHand h;umr::Pcg64 rng(std::vector<uint32_t>{7919,uint32_t(seed)});
  constexpr double lo[]{-40,-15,-5,-5},hi[]{40,45,70,70};Eigen::Matrix<double,7,4,Eigen::RowMajor> keys;
  for(int i=0;i<7;++i)for(int k=0;k<4;++k)keys(i,k)=uniform(rng,lo[k]*std::numbers::pi/180.,hi[k]*std::numbers::pi/180.);
  Angles q=Angles::Zero();q.row(0)=keys.row(0);auto neighbours=h.thumb_neighbours(q);Eigen::MatrixXd x(90,12);
  for(int t=0;t<90;++t){double u=6.*t/89.;int i=std::min(int(std::floor(u)),5);double s=smooth(u-i);q.row(0)=(1.-s)*keys.row(i)+s*keys.row(i+1);x.row(t)=h.features(q,wrist,neighbours);}return x;
}
} // namespace htmr::emr::bench_thumb_detail
