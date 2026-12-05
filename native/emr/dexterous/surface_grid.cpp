#include "surface_grid.hpp"
#include "umr/random.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <climits>
#include <map>
#include <numeric>
#include <random>
#include <mutex>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <set>
#include <memory>
#include <embree4/rtcore.h>
#include <stdexcept>
namespace htmr::emr {
// Existing native ATen implementation of the original generalized winding
// test, with bounded chunks. No Python and no large-mesh rejection branch.
std::vector<bool> hand_contact_winding(const HandPoints&,const HandMesh&);
namespace {
using V=Eigen::Vector3d;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
double dot(const V&a,const V&b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
double length(const V&a){return std::sqrt(dot(a,a));}
struct PointTree {
  const HandPoints &p;std::vector<int> ids;
  struct Node {V lo,hi;int a,b,left=-1,right=-1;};std::vector<Node> nodes;
  explicit PointTree(const HandPoints&points):p(points),ids(p.size()){
    std::iota(ids.begin(),ids.end(),0);build(0,ids.size());
  }
  int build(int a,int b){
    int n=nodes.size();Node node{p[ids[a]],p[ids[a]],a,b};
    for(int i=a+1;i<b;++i){node.lo=node.lo.cwiseMin(p[ids[i]]);node.hi=node.hi.cwiseMax(p[ids[i]]);}
    nodes.push_back(node);
    if(b-a>16){int dim; (node.hi-node.lo).maxCoeff(&dim);int mid=(a+b)/2;
      std::nth_element(ids.begin()+a,ids.begin()+mid,ids.begin()+b,[&](int i,int j){return p[i][dim]<p[j][dim];});
      int left=build(a,mid),right=build(mid,b);nodes[n].left=left;nodes[n].right=right;
    }return n;
  }
  double bound(int n,const V&v)const{const auto&x=nodes[n];V d=V::Zero();for(int j=0;j<3;++j)d[j]=std::max({x.lo[j]-v[j],v[j]-x.hi[j],0.});return dot(d,d);}
  void query(int n,const V&v,double&best)const{
    const auto&x=nodes[n];if(bound(n,v)>best)return;
    if(x.left<0){for(int i=x.a;i<x.b;++i){V d=v-p[ids[i]];best=std::min(best,dot(d,d));}return;}
    int a=x.left,b=x.right;if(bound(a,v)>bound(b,v))std::swap(a,b);query(a,v,best);query(b,v,best);
  }
  double distance(const V&v)const{double best=INFINITY;query(0,v,best);return std::sqrt(best);}
};
struct MeshInside {
  const HandMesh&m;bool watertight=true;
  std::vector<int> component;HandPoints normals;
  std::vector<V> lows,highs;
  std::optional<umr::Pcg64> rng;
  const HandPoints* replay;size_t replay_position=0;
  V retry_direction(){
    V d;
    if(replay){need(replay_position<replay->size(),"surface grid: missing original retry input");d=(*replay)[replay_position++];}
    else if(rng){for(int j=0;j<3;++j)d[j]=double(rng->next64()>>11)*0x1.0p-53-.5;}
    else {
      // trimesh.util._RANDOM_DEFAULT is a shared process stream, initialized
      // once from OS entropy. Do not restart it for every body or grid.
      static std::mutex mutex;
      static umr::Pcg64 shared([]{std::random_device rd;return std::vector<uint32_t>{rd(),rd(),rd(),rd()};}());
      std::lock_guard lock(mutex);
      for(int j=0;j<3;++j)d[j]=double(shared.next64()>>11)*0x1.0p-53-.5;
    }
    need(d.allFinite()&&length(d)>0,"surface grid: invalid retry direction");
    return d*(1./length(d));
  }
  MeshInside(const HandMesh&mesh,const std::optional<uint64_t>&seed,const HandPoints* trace):m(mesh),replay(trace){
    if(seed)rng.emplace(*seed);
    int F=m.faces.size();std::vector<int> parent(F);std::iota(parent.begin(),parent.end(),0);
    auto root=[&](int x){while(parent[x]!=x){parent[x]=parent[parent[x]];x=parent[x];}return x;};
    std::map<std::pair<int,int>,std::vector<int>> edges;
    for(int i=0;i<F;++i){auto f=m.faces[i];V n=(m.vertices[f[1]]-m.vertices[f[0]]).cross(m.vertices[f[2]]-m.vertices[f[1]]);double l=length(n);normals.push_back(l>1e-13?V(n*(1./l)):V::Zero());
      for(int j=0;j<3;++j)edges[std::minmax(f[j],f[(j+1)%3])].push_back(i);}
    for(auto&[e,fs]:edges){watertight &= fs.size()==2;if(fs.size()==2)parent[root(fs[1])]=root(fs[0]);}
    // trimesh.body_count is vertex-connected, whereas split() uses face
    // adjacency. Touching shells sharing a vertex use the single-mesh parity
    // path unless some other vertex component causes split() to run.
    std::vector<int> vp(m.vertices.size());std::iota(vp.begin(),vp.end(),0);
    auto vr=[&](int x){while(vp[x]!=x){vp[x]=vp[vp[x]];x=vp[x];}return x;};
    for(auto f:m.faces)for(int j=1;j<3;++j)vp[vr(f[j])]=vr(f[0]);
    std::set<int> vertex_components;for(int i=0;i<int(vp.size());++i)vertex_components.insert(vr(i));
    if(vertex_components.size()==1)for(int i=0;i<F;++i)parent[i]=0;
    std::map<int,int> groups;
    for(int i=0;i<F;++i){int r=root(i);if(!groups.count(r)){groups[r]=groups.size();lows.push_back(V::Constant(INFINITY));highs.push_back(V::Constant(-INFINITY));}int k=groups.at(r);component.push_back(k);
      for(int j=0;j<3;++j){V v=m.vertices[m.faces[i][j]];lows[k]=lows[k].cwiseMin(v);highs[k]=highs[k].cwiseMax(v);}}

  }
  struct Scene {
    std::unique_ptr<std::remove_pointer_t<RTCDevice>,decltype(&rtcReleaseDevice)> device{nullptr,rtcReleaseDevice};
    std::unique_ptr<std::remove_pointer_t<RTCScene>,decltype(&rtcReleaseScene)> scene{nullptr,rtcReleaseScene};
    const MeshInside& owner;std::vector<int> faces;V origin;double scale,diagonal;
    Scene(const MeshInside&o,int k):owner(o),origin(o.lows[k]) {
      diagonal=length(o.highs[k]-origin);scale=100./diagonal;
      device.reset(rtcNewDevice(nullptr));need(bool(device),"surface grid: Embree device");
      need(rtcGetDeviceProperty(device.get(),RTC_DEVICE_PROPERTY_VERSION)==40400,"surface grid requires Embree 4.4.0");
      scene.reset(rtcNewScene(device.get()));need(bool(scene),"surface grid: Embree scene");rtcSetSceneFlags(scene.get(),RTC_SCENE_FLAG_ROBUST);
      std::unique_ptr<std::remove_pointer_t<RTCGeometry>,decltype(&rtcReleaseGeometry)> geo(rtcNewGeometry(device.get(),RTC_GEOMETRY_TYPE_TRIANGLE),rtcReleaseGeometry);
      need(bool(geo),"surface grid: Embree geometry");
      for(size_t i=0;i<o.component.size();++i)if(o.component[i]==k)faces.push_back(i);
      auto*v=static_cast<float*>(rtcSetNewGeometryBuffer(geo.get(),RTC_BUFFER_TYPE_VERTEX,0,RTC_FORMAT_FLOAT3,4*sizeof(float),faces.size()*3));
      auto*f=static_cast<unsigned*>(rtcSetNewGeometryBuffer(geo.get(),RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT3,3*sizeof(unsigned),faces.size()));
      need(v&&f,"surface grid: Embree buffer");
      for(size_t i=0;i<faces.size();++i)for(int j=0;j<3;++j){f[3*i+j]=3*i+j;for(int c=0;c<3;++c)v[(3*i+j)*4+c]=(o.m.vertices[o.m.faces[faces[i]][j]][c]-origin[c])*scale;}
      rtcCommitGeometry(geo.get());rtcAttachGeometry(scene.get(),geo.get());rtcCommitScene(scene.get());need(rtcGetDeviceError(device.get())==RTC_ERROR_NONE,"surface grid: Embree construction");
    }
    int hit(const V&p,const V&d)const{RTCRayHit r{};r.ray.org_x=(p[0]-origin[0])*scale;r.ray.org_y=(p[1]-origin[1])*scale;r.ray.org_z=(p[2]-origin[2])*scale;
      r.ray.dir_x=d[0];r.ray.dir_y=d[1];r.ray.dir_z=d[2];r.ray.tnear=0;r.ray.tfar=1e37f;r.ray.mask=0xffffffff;r.hit.geomID=r.hit.primID=r.hit.instID[0]=RTC_INVALID_GEOMETRY_ID;
      rtcIntersect1(scene.get(),&r,nullptr);return r.hit.geomID==RTC_INVALID_GEOMETRY_ID?-1:faces[r.hit.primID];}
    int count(V p,V d)const{d*=1./length(d);double base=std::max(1e-8,diagonal*1e-6);V offset=d*base;int last=-1,n=0;
      for(int i=0;i<100;++i){int f=hit(p,d);if(f<0)break;if(f==last){offset*=2;p+=offset;continue;}last=f;const auto&normal=owner.normals[f];double den=dot(d,normal);if(std::abs(den)<=1e-5)break;
        double t=dot(owner.m.vertices[owner.m.faces[f][0]]-p,normal)/den;p=(d*t+p)+offset;offset=d*base;++n;}return n;}
  };
  std::vector<bool> contains(const HandPoints&p){
    if(!watertight)return hand_contact_winding(p,m);
    std::vector<bool> out(p.size());std::vector<std::vector<int>> broken(lows.size());
    for(size_t k=0;k<lows.size();++k){Scene scene(*this,k);V dir(.4395064455,.617598629942,.652231566745);
      for(size_t i=0;i<p.size();++i){if(out[i]||!(p[i].array()>lows[k].array()).all()||!(p[i].array()<highs[k].array()).all())continue;
        int a=scene.count(p[i],dir),b=scene.count(p[i],-dir);if(a%2==b%2)out[i]=out[i]||bool(a%2);else if(a&&b)broken[k].push_back(i);}
      if(!broken[k].empty()){V d=retry_direction();
        for(int i:broken[k])if(!out[i]){int a=scene.count(p[i],d),b=scene.count(p[i],-d);if(a%2==b%2)out[i]=a%2;}}
    }return out;
  }
};
size_t index(const HandSurfaceGrid&g,int x,int y,int z){return (size_t(x)*g.shape[1]+y)*g.shape[2]+z;}
V local(const Eigen::Matrix4d&P,const V&p){V d=p-P.topRightCorner<3,1>(),v;for(int j=0;j<3;++j){double s=0;for(int k=0;k<3;++k)s=std::fma(P(k,j),d[k],s);v[j]=s;}return v;}
}
std::vector<bool> hand_surface_mesh_inside(const HandMesh&m,const HandPoints&points,std::optional<uint64_t> retry_seed){
  need(!m.vertices.empty()&&!m.faces.empty(),"surface inside: empty mesh");
  for(const auto&v:m.vertices)need(v.allFinite(),"surface inside: nonfinite vertex");
  for(auto f:m.faces)for(int j=0;j<3;++j)need(f[j]>=0&&size_t(f[j])<m.vertices.size(),"surface inside: face index");
  for(const auto&p:points)need(p.allFinite(),"surface inside: nonfinite query");
  MeshInside inside(m,retry_seed,nullptr);return inside.contains(points);
}
static HandSurfaceGrid build_grid(const HandMesh&m,const HandSurfaceGridOptions&o,const HandPoints* replay){
  need(!m.vertices.empty()&&!m.faces.empty(),"surface grid: empty mesh");
  need(o.spacing>0&&std::isfinite(o.spacing)&&o.margin>=0&&std::isfinite(o.margin)&&o.surface_samples>0,"surface grid: settings");
  V lo=V::Constant(INFINITY),hi=V::Constant(-INFINITY);
  for(const auto&v:m.vertices)need(v.allFinite(),"surface grid: nonfinite vertex");
  for(auto f:m.faces)for(int j=0;j<3;++j)need(f[j]>=0&&size_t(f[j])<m.vertices.size(),"surface grid: face index");
  for(auto f:m.faces)for(int j=0;j<3;++j){lo=lo.cwiseMin(m.vertices[f[j]]);hi=hi.cwiseMax(m.vertices[f[j]]);}
  HandSurfaceGrid g;g.origin=lo.array()-o.margin;g.spacing=o.spacing;
  V step;size_t count=1;
  for(int j=0;j<3;++j){double stop=(hi[j]+o.margin)+o.spacing;double n=std::ceil((stop-g.origin[j])/o.spacing);need(n>=2&&n<INT_MAX,"surface grid: shape");g.shape[j]=int(n);step[j]=(g.origin[j]+o.spacing)-g.origin[j];need(count<=SIZE_MAX/size_t(g.shape[j]),"surface grid overflow");count*=g.shape[j];}
  // Same PCG64 stream, area-CDF and barycentric arithmetic as trimesh seed=0.
  HandPoints sampled;sampled.reserve(o.surface_samples);std::vector<double> cdf;double area=0;
  for(auto f:m.faces){V a=m.vertices[f[1]]-m.vertices[f[0]],b=m.vertices[f[2]]-m.vertices[f[1]];area+=.5*length(a.cross(b));cdf.push_back(area);}
  need(area>0,"surface grid: zero mesh area");umr::Pcg64 rng(0);auto uniform=[&](){return double(rng.next64()>>11)*0x1.0p-53;};
  std::vector<int> fs;fs.reserve(o.surface_samples);for(int i=0;i<o.surface_samples;++i)fs.push_back(std::lower_bound(cdf.begin(),cdf.end(),uniform()*area)-cdf.begin());
  for(int f:fs){double a=uniform(),b=uniform();if(a+b>1){a=std::abs(a-1);b=std::abs(b-1);}auto face=m.faces[f];V base=m.vertices[face[0]];sampled.push_back(((m.vertices[face[1]]-base)*a+(m.vertices[face[2]]-base)*b)+base);}
  PointTree tree(sampled);MeshInside inside(m,o.ray_retry_seed,replay);g.values.resize(count);
  HandPoints band;std::vector<size_t> ids;
  auto flush=[&](){auto mask=inside.contains(band);for(size_t i=0;i<ids.size();++i)if(mask[i])g.values[ids[i]]=-g.values[ids[i]];band.clear();ids.clear();};
  for(int x=0;x<g.shape[0];++x)for(int y=0;y<g.shape[1];++y)for(int z=0;z<g.shape[2];++z){
    // np.arange computes (start+spacing)-start, then start+i*step.
    V p(g.origin[0]+x*step[0],g.origin[1]+y*step[1],g.origin[2]+z*step[2]);double d=tree.distance(p);size_t at=index(g,x,y,z);g.values[at]=float(d);
    if(d<o.margin){band.push_back(p);ids.push_back(at);if(ids.size()==100000)flush();}
  }if(!ids.empty())flush();if(replay)need(inside.replay_position==replay->size(),"surface grid: unused original retry input");return g;
}
HandSurfaceGrid build_hand_surface_grid(const HandMesh&m,const HandSurfaceGridOptions&o){
  const char* fast=std::getenv("EMR_FAST_PREP");
  if(!fast||std::string(fast)!="1")return build_grid(m,o,nullptr);
  // Reuse the same sampled grid for repeated objects in a finite clip batch.
  // Keys retain every raw byte and numerical setting, with bounded storage.
  std::string key;
  auto append=[&](const auto& x){key.append(reinterpret_cast<const char*>(&x),sizeof(x));};
  append(o.spacing);append(o.margin);append(o.surface_samples);
  append(o.ray_retry_seed.has_value());if(o.ray_retry_seed)append(*o.ray_retry_seed);
  append(m.vertices.size());for(const auto& p:m.vertices)for(int i=0;i<3;++i)append(p[i]);
  append(m.faces.size());for(const auto& f:m.faces)for(int i=0;i<3;++i)append(f[i]);
  static std::mutex cache_mutex;
  static std::deque<std::pair<std::string,HandSurfaceGrid>> cache;
  {std::lock_guard lock(cache_mutex);for(const auto& entry:cache)if(entry.first==key)return entry.second;}
  auto grid=build_grid(m,o,nullptr);
  {std::lock_guard lock(cache_mutex);if(cache.size()>=8)cache.pop_front();cache.emplace_back(std::move(key),grid);}
  return grid;
}
HandSurfaceGrid build_hand_surface_grid_replay(const HandMesh&m,const HandSurfaceGridOptions&o,const HandPoints&retry){return build_grid(m,o,&retry);}
static HandSurfaceSample sample_grid_adjoint(const HandSurfaceGrid&g,const V&p,double scale,bool runtime_spacing=false,bool fused_tail=false){
  need(p.allFinite(),"surface grid: nonfinite query");
  V w,chain;Eigen::Vector3i i;
  for(int j=0;j<3;++j){double raw=runtime_spacing?(p[j]-g.origin[j])/g.spacing:(p[j]-g.origin[j])*(1./g.spacing),hi=g.shape[j]-1.0001,clipped=std::clamp(raw,0.,hi);i[j]=int(std::floor(clipped));w[j]=clipped-i[j];chain[j]=(raw<0||raw>hi)?0.:((raw==0||raw==hi)?.5:1.)/g.spacing;}
  HandSurfaceSample out;
  for(int dx=0;dx<2;++dx)for(int dy=0;dy<2;++dy)for(int dz=0;dz<2;++dz){double v=g.values[index(g,i[0]+dx,i[1]+dy,i[2]+dz)],wx=dx?w[0]:1-w[0],wy=dy?w[1]:1-w[1],wz=dz?w[2]:1-w[2];// XLA contracts the final multiply with the running corner sum.
    out.distance=std::fma((v*wx)*wy,wz,out.distance);
  }
  // Reverse-mode order of the original JAX sampler: corners 111 -> 000.
  // d/dx multiplies the yz weights before the corner value; d/dy and d/dz
  // reuse value*wx. XLA contracts accumulated products, except the final
  // padded contributions (x: 001/000, y/z: 000), which are separate adds.
  for(int corner=7;corner>=0;--corner){int dx=corner>>2,dy=(corner>>1)&1,dz=corner&1;
    double v=g.values[index(g,i[0]+dx,i[1]+dy,i[2]+dz)];
    double wx=dx?w[0]:1-w[0],wy=dy?w[1]:1-w[1],wz=dz?w[2]:1-w[2];
    double ax=dx?v:-v, bx=(wz*scale)*wy;
    double ay=v*wx, by=dy?wz*scale:-(wz*scale), bz=dz?wy:-wy;
    out.gradient[0]=(fused_tail||corner>1)?std::fma(ax,bx,out.gradient[0]):out.gradient[0]+ax*bx;
    out.gradient[1]=(fused_tail||corner)?std::fma(ay,by,out.gradient[1]):out.gradient[1]+ay*by;
    if(scale==1.)out.gradient[2]=(fused_tail||corner)?std::fma(ay,bz,out.gradient[2]):out.gradient[2]+ay*bz;
    else {double az=ay*wy,cz=dz?scale:-scale;out.gradient[2]=(fused_tail||corner)?std::fma(az,cz,out.gradient[2]):out.gradient[2]+az*cz;}
    // The zero padding in the transpose adds +0 between coordinate rows.
    out.gradient.array()+=0.;
  }
  if(runtime_spacing){for(int j=0;j<3;++j){double raw=(p[j]-g.origin[j])/g.spacing,hi=g.shape[j]-1.0001;double factor=(raw<0||raw>hi)?0.:((raw==0||raw==hi)?.5:1.);out.gradient[j]=(out.gradient[j]*factor)/g.spacing;}}else out.gradient=out.gradient.cwiseProduct(chain);out.distance_m=out.distance;return out;
}
HandSurfaceSample sample_hand_surface_grid(const HandSurfaceGrid&g,const V&p){return sample_grid_adjoint(g,p,1.);}
HandSurfaceSample sample_hand_surface_grid_mm(const HandSurfaceGrid&g,const V&p){auto out=sample_grid_adjoint(g,p,1000.);out.distance*=1000.;return out;}
double nearest_hand_surface_grid(const HandSurfaceGrid&g,const V&p){need(p.allFinite(),"surface grid: nonfinite query");Eigen::Vector3i i;for(int j=0;j<3;++j)i[j]=int(std::clamp(std::nearbyint((p[j]-g.origin[j])*(1./g.spacing)),0.,double(g.shape[j]-1)));return g.values[index(g,i[0],i[1],i[2])];}
HandSurfaceScene prepare_hand_surface_scene(const std::vector<HandObjectBody>&bodies,size_t T,const HandSurfaceGridOptions&o){
  need(!bodies.empty(),"surface scene: no bodies");HandSurfaceScene scene;scene.frames=T;
  for(const auto&b:bodies){need(b.poses.empty()||b.poses.size()==1||b.poses.size()==T,"surface scene: pose frame count");for(const auto&P:b.poses)need(P.allFinite(),"surface scene: nonfinite pose");scene.grids.push_back(build_hand_surface_grid(b.mesh,o));scene.poses.push_back(b.poses.empty()?std::vector<Eigen::Matrix4d>{Eigen::Matrix4d::Identity()}:b.poses);}
  return scene;
}
HandSurfaceSample sample_hand_surface_scene(const HandSurfaceScene&s,size_t t,const V&p){
  need(t<s.frames&&!s.grids.empty(),"surface scene: frame index");HandSurfaceSample out;out.distance=INFINITY;
  for(size_t k=0;k<s.grids.size();++k){const auto&P=s.poses[k][s.poses[k].size()==1?0:t];auto v=sample_hand_surface_grid(s.grids[k],local(P,p));V grad;for(int j=0;j<3;++j){double val=0;for(int c=0;c<3;++c)val=std::fma(P(j,c),v.gradient[c],val);grad[j]=val;}v.gradient=grad;
    if(v.distance<out.distance)out=v;else if(v.distance==out.distance)out.gradient=.5*(out.gradient+v.gradient);
  }return out;
}
static HandSurfaceSample scene_mm(const HandSurfaceScene&s,size_t t,const V&p,bool runtime_spacing,bool vector_lane,bool fused_tail=false){
  need(t<s.frames&&!s.grids.empty(),"surface scene: frame index");
  const size_t n=s.grids.size();std::vector<V> points(n);std::vector<double> distances(n),prefix(n),adjoint(n);
  for(size_t k=0;k<n;++k){const auto&P=s.poses[k][s.poses[k].size()==1?0:t];points[k]=local(P,p);
    if(runtime_spacing&&vector_lane){V d=p-P.topRightCorner<3,1>();for(int a=0;a<2;++a){double value=0.;for(int c=0;c<3;++c)value+=P(c,a)*d[c];points[k][a]=value;}}
    distances[k]=sample_grid_adjoint(s.grids[k],points[k],1.,runtime_spacing).distance;prefix[k]=k?std::min(prefix[k-1],distances[k]):distances[k];}
  // Reverse the original nested minimum before differentiating the sampler.
  // A tied body's factor belongs upstream of interpolation, not afterwards.
  double upstream=1000.;
  for(size_t k=n-1;k>0;--k){if(prefix[k-1]<distances[k])adjoint[k]=0.;else if(prefix[k-1]>distances[k]){adjoint[k]=upstream;upstream=0.;}else {upstream*=.5;adjoint[k]=upstream;}}
  adjoint[0]=upstream;HandSurfaceSample out;out.distance_m=prefix.back();out.distance=out.distance_m*1000.;
  for(size_t j=n;j>0;--j){size_t k=j-1;const auto&P=s.poses[k][s.poses[k].size()==1?0:t];auto v=sample_grid_adjoint(s.grids[k],points[k],adjoint[k],runtime_spacing,fused_tail);V grad;
    for(int a=0;a<3;++a){double value=0.;for(int c=0;c<3;++c){if(!runtime_spacing&&vector_lane&&a<2)value+=P(a,c)*v.gradient[c];else value=std::fma(P(a,c),v.gradient[c],value);}grad[a]=value;}
    if(j==n)out.gradient=grad;else out.gradient+=grad;
  }return out;
}
HandSurfaceSample sample_hand_surface_scene_mm(const HandSurfaceScene&s,size_t t,const V&p,bool runtime_spacing){return scene_mm(s,t,p,runtime_spacing,false);}
std::vector<HandSurfaceSample> sample_hand_surface_scene_mm(const HandSurfaceScene&s,size_t t,const HandPoints&points,bool runtime_spacing){
  std::vector<HandSurfaceSample> out;out.reserve(points.size());
  // Pinned LLVM's row-major three-column dot emits eight rows per vector
  // iteration. SLP packs output coordinates 0/1 into separate multiply/add
  // operations; coordinate 2 and the scalar remainder retain FMA.
  const size_t vector_end=points.size()/8*8;
  // Closed-over identical three-body expressions are CSE'd into two adjoint
  // kernels by the pinned original compiler. Their padded tail multiplies
  // remain inside the fusion (all corners contract); ordinary/runtime grids
  // retain the separate final padded contributions. Compare complete inputs,
  // never distances alone: coincident values need not be identical expressions.
  bool fused_tail=!runtime_spacing&&s.grids.size()==3;
  for(size_t k=1;fused_tail&&k<s.grids.size();++k){
    const auto&a=s.grids[0];const auto&b=s.grids[k];
    const auto&A=s.poses[0][s.poses[0].size()==1?0:t];
    const auto&B=s.poses[k][s.poses[k].size()==1?0:t];
    fused_tail=a.spacing==b.spacing&&a.shape==b.shape&&a.origin==b.origin
      &&a.values==b.values&&A==B;
  }
  for(size_t i=0;i<points.size();++i)out.push_back(scene_mm(s,t,points[i],runtime_spacing,i<vector_end,fused_tail));
  return out;
}
double nearest_hand_surface_scene(const HandSurfaceScene&s,size_t t,const V&p){double out=INFINITY;need(t<s.frames&&!s.grids.empty(),"surface scene: frame index");for(size_t k=0;k<s.grids.size();++k){const auto&P=s.poses[k][s.poses[k].size()==1?0:t];out=std::min(out,nearest_hand_surface_grid(s.grids[k],local(P,p)));}return out;}
} // namespace htmr::emr
