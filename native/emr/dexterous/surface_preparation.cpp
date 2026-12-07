#include "surface_preparation.hpp"
#include "common/runtime_library.hpp"
#include <ATen/ATen.h>
#include <ATen/TensorIndexing.h>
#include <torch/csrc/autograd/autograd.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <dlfcn.h>
#include <link.h>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V=Eigen::Vector3d;using I=Eigen::Vector3i;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
size_t at(const I&n,int x,int y,int z){return (size_t(x)*n[1]+y)*n[2]+z;}
size_t count(const I&n){size_t c=1;for(int i=0;i<3;++i){need(n[i]>0&&c<=SIZE_MAX/size_t(n[i]),"cavity grid dimensions");c*=n[i];}return c;}
double squared(const V&p){return (p[0]*p[0]+p[1]*p[1])+p[2]*p[2];}
// Exact separable squared Euclidean distance transform; integer voxel distances
// remain exact doubles. A line with no finite site propagates infinity.
std::vector<double> edt(const std::vector<uint8_t>&mask,const I&shape){
 std::vector<double>d(mask.size());bool zero=false;for(size_t i=0;i<d.size();++i){d[i]=mask[i]?INFINITY:0;zero|=!mask[i];}
 if(!zero){for(int x=0;x<shape[0];++x)for(int y=0;y<shape[1];++y)for(int z=0;z<shape[2];++z)d[at(shape,x,y,z)]=std::sqrt(double(x+1)*(x+1)+double(y)*y+double(z)*z);return d;}
 for(int axis=0;axis<3;++axis){int n=shape[axis],a=(axis+1)%3,b=(axis+2)%3;std::vector<int>v(n);std::vector<double>z(n+1),f(n),out(n);
  for(int ia=0;ia<shape[a];++ia)for(int ib=0;ib<shape[b];++ib){I p;p[a]=ia;p[b]=ib;for(int j=0;j<n;++j){p[axis]=j;f[j]=d[at(shape,p[0],p[1],p[2])];}
   int k=-1;for(int q=0;q<n;++q)if(std::isfinite(f[q])){double s=-INFINITY;while(k>=0){s=((f[q]+double(q)*q)-(f[v[k]]+double(v[k])*v[k]))/(2.*(q-v[k]));if(s>z[k])break;--k;}++k;v[k]=q;z[k]=k?s:-INFINITY;z[k+1]=INFINITY;}
   if(k<0)std::fill(out.begin(),out.end(),INFINITY);else{int t=0;for(int q=0;q<n;++q){while(z[t+1]<q)++t;out[q]=double(q-v[t])*(q-v[t])+f[v[t]];}}
   for(int j=0;j<n;++j){p[axis]=j;d[at(shape,p[0],p[1],p[2])]=out[j];}
  }
 }
 for(double&v:d)v=std::sqrt(v);return d;
}
void depth(HandCavitySolid&s){auto d=edt(s.filled,s.shape);s.depth.resize(d.size());for(size_t i=0;i<d.size();++i)s.depth[i]=float(std::max(0.,(d[i]-1.)*s.pitch));}
void mark(HandCavitySolid&s,const V&p){I idx;for(int j=0;j<3;++j)idx[j]=int(std::clamp(std::nearbyint((p[j]-s.origin[j])/s.pitch),0.,double(s.shape[j]-1)));s.shell[at(s.shape,idx[0],idx[1],idx[2])]=1;}
void subdivide(HandCavitySolid&s,const std::array<V,3>&v,double edge,int iteration){
 std::array<bool,3> split;int n=0;for(int j=0;j<3;++j){split[j]=std::sqrt(squared(v[j]-v[(j+1)%3]))>edge;n+=split[j];}
 if(!n)return;need(iteration<10,"original cavity subdivision max_iter exceeded");std::array<V,3>mid;
 for(int j=0;j<3;++j)if(split[j]){mid[j]=(v[j]+v[(j+1)%3])*.5;mark(s,mid[j]);}
 auto next=[&](const V&a,const V&b,const V&c){subdivide(s,{a,b,c},edge,iteration+1);};
 if(n==1){int j=0;while(!split[j])++j;next(v[j],mid[j],v[(j+2)%3]);next(mid[j],v[(j+1)%3],v[(j+2)%3]);}
 else if(n==2){int j=0;while(split[j])++j;j=(j+1)%3;const V&a=v[j],&b=v[(j+1)%3],&c=v[(j+2)%3],&p=mid[j],&q=mid[(j+1)%3];next(p,b,q);if(squared(a-q)<=squared(p-c)){next(a,p,q);next(a,q,c);}else{next(a,p,c);next(p,q,c);}}
 else{next(v[0],mid[0],mid[2]);next(mid[0],v[1],mid[1]);next(mid[2],mid[1],v[2]);next(mid[0],mid[1],mid[2]);}
}
void right_grid(HandCavitySolid&s,const V&a,const V&f,const V&c,double step){int nu=std::max(1,int(std::ceil(std::sqrt(squared(c-a))/step))),nv=std::max(1,int(std::ceil(std::sqrt(squared(c-f))/step)));mark(s,a);for(int i=1;i<=nu;++i)for(int j=0;j<=nv;++j){double u=double(i)/nu,v=double(j)/nv;mark(s,(a+u*(f-a))+(u*v)*(c-f));}}
float interpolate(const std::vector<float>&values,const I&n,V p){I lo;V w;for(int j=0;j<3;++j){p[j]=std::clamp(p[j],0.,double(n[j]-1));lo[j]=std::min(int(std::floor(p[j])),n[j]-2);w[j]=p[j]-lo[j];}double out=0;for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z){double c=values[at(n,lo[0]+x,lo[1]+y,lo[2]+z)];c*=x?w[0]:1-w[0];c*=y?w[1]:1-w[1];c*=z?w[2]:1-w[2];out+=c;}return float(out);}
Eigen::Matrix4d inverse(Eigen::Matrix4d a){
 using Fn=void(*)(const int*,const int*,double*,const int*,int*,double*,const int*,int*);
 static auto fn=[](){auto path=htmr::runtime::library("emr-scipy","HTMR_EMR_SCIPY_BLAS_LIBRARY");void*h=dlmopen(LM_ID_NEWLM,path.c_str(),RTLD_NOW|RTLD_LOCAL);need(h,"anchor band: LAPACK load");auto f=reinterpret_cast<Fn>(dlsym(h,"scipy_dgesv_"));need(f,"anchor band: LAPACK gesv");return f;}();
 Eigen::Matrix4d b=Eigen::Matrix4d::Identity();int n=4,info,pivot[4];fn(&n,&n,a.data(),&n,pivot,b.data(),&n,&info);need(info==0,"anchor band: singular object pose");return b;
}
using at::indexing::Slice;
at::Tensor poses(const HandSurfaceScene&s,int body,bool inv){auto out=at::empty({int64_t(s.frames),4,4},at::kDouble);double*p=out.data_ptr<double>();for(size_t t=0;t<s.frames;++t){Eigen::Matrix4d P=s.poses[body][s.poses[body].size()==1?0:t];if(inv)P=inverse(P);for(int i=0;i<4;++i)for(int j=0;j<4;++j)*p++=P(i,j);}return out;}
at::Tensor transform(const at::Tensor&P,const at::Tensor&x){return at::einsum("tij,trj->tri",{P.index({Slice(),Slice(0,3),Slice(0,3)}),x})+P.index({Slice(),Slice(0,3),3}).unsqueeze(1);}
at::Tensor sample(const HandSurfaceGrid&g,const at::Tensor&p){
 auto opt=at::TensorOptions().dtype(at::kDouble);auto origin=at::tensor({g.origin[0],g.origin[1],g.origin[2]},opt),n=at::tensor({double(g.shape[0]),double(g.shape[1]),double(g.shape[2])},opt);
 auto values=at::from_blob(const_cast<float*>(g.values.data()),{int64_t(g.values.size())},at::kFloat).to(at::kDouble);
 auto v=at::minimum(at::clamp_min((p-origin)/g.spacing,0.),n-1.0001);auto i=at::floor(v).to(at::kLong);auto w=v-i.to(at::kDouble);auto base=(i.select(-1,0)*g.shape[1]+i.select(-1,1))*g.shape[2]+i.select(-1,2);auto out=at::zeros_like(base,opt);
 for(int dx=0;dx<2;++dx)for(int dy=0;dy<2;++dy)for(int dz=0;dz<2;++dz){auto c=values.index({base+(dx*g.shape[1]+dy)*g.shape[2]+dz});auto wx=dx?w.select(-1,0):1-w.select(-1,0),wy=dy?w.select(-1,1):1-w.select(-1,1),wz=dz?w.select(-1,2):1-w.select(-1,2);out=out+c*wx*wy*wz;}return out;
}
}
HandCavitySolid build_hand_cavity_solid(const HandMesh&m,double pitch){
 need(!m.vertices.empty()&&!m.faces.empty()&&std::isfinite(pitch)&&pitch>0,"cavity mesh/pitch");HandCavitySolid s;s.pitch=pitch;V lo=m.vertices[0],hi=lo;for(const auto&v:m.vertices){need(v.allFinite(),"cavity finite vertices");lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);}s.origin=lo.array()-2*pitch;hi.array()+=2*pitch;
 for(int j=0;j<3;++j){double n=std::ceil((hi[j]-s.origin[j])/pitch)+1;need(n>=2&&n<INT_MAX,"cavity shape overflow");s.shape[j]=int(n);}s.shell.assign(count(s.shape),0);double edge=.5*pitch,budget=0;
 for(auto f:m.faces){double longest=0;for(int j=0;j<3;++j){need(f[j]>=0&&size_t(f[j])<m.vertices.size(),"cavity face index");}for(int j=0;j<3;++j)longest=std::max(longest,std::sqrt(squared(m.vertices[f[j]]-m.vertices[f[(j+1)%3]])));budget+=std::pow(4.,std::ceil(std::log2(std::max(longest/edge,1.))));}
 if(budget<=50000000.)for(const auto&v:m.vertices)mark(s,v);
 for(auto f:m.faces){std::array<V,3>v{m.vertices[f[0]],m.vertices[f[1]],m.vertices[f[2]]};if(budget<=50000000.)subdivide(s,v,edge,0);else{int k=0;for(int j=1;j<3;++j)if(squared(v[(j+1)%3]-v[j])>squared(v[(k+1)%3]-v[k]))k=j;V d=v[(k+1)%3]-v[k];double dd=squared(d),t=dd>0?std::clamp((v[(k+2)%3]-v[k]).dot(d)/dd,0.,1.):0.;V foot=v[k]+t*d;right_grid(s,v[k],foot,v[(k+2)%3],edge/std::sqrt(3.));right_grid(s,v[(k+1)%3],foot,v[(k+2)%3],edge/std::sqrt(3.));}}
 // scipy binary_fill_holes, default rank-one (six-neighbour) structure.
 std::vector<uint8_t>outside(s.shell.size());std::deque<I>todo;auto add=[&](I p){size_t i=at(s.shape,p[0],p[1],p[2]);if(!s.shell[i]&&!outside[i]){outside[i]=1;todo.push_back(p);}};
 for(int x=0;x<s.shape[0];++x)for(int y=0;y<s.shape[1];++y)for(int z=0;z<s.shape[2];++z)if(x==0||y==0||z==0||x==s.shape[0]-1||y==s.shape[1]-1||z==s.shape[2]-1)add(I(x,y,z));
 while(!todo.empty()){I p=todo.front();todo.pop_front();for(int j=0;j<3;++j)for(int sign:{-1,1}){I n=p;n[j]+=sign;if(n[j]>=0&&n[j]<s.shape[j])add(n);}}
 for(size_t i=0;i<s.shell.size();++i)s.shell[i]=!outside[i];s.solid_voxels=std::count(s.shell.begin(),s.shell.end(),uint8_t(1));std::vector<uint8_t>hits(s.shell.size());
 for(int axis=0;axis<3;++axis){int a=(axis+1)%3,b=(axis+2)%3;for(int ia=0;ia<s.shape[a];++ia)for(int ib=0;ib<s.shape[b];++ib)for(int sign:{1,-1}){bool hit=false;I p;p[a]=ia;p[b]=ib;for(int t=0;t<s.shape[axis];++t){p[axis]=sign>0?t:s.shape[axis]-1-t;size_t i=at(s.shape,p[0],p[1],p[2]);hit|=s.shell[i];hits[i]+=hit;}}}
 s.filled=s.shell;for(size_t i=0;i<s.filled.size();++i)if(!s.shell[i]&&hits[i]>=5){s.filled[i]=1;++s.cavity_voxels;}depth(s);return s;
}
HandCavityReport carve_hand_cavity_pocket(HandCavitySolid&s,const HandPoints&points,double seed,double radius){
 HandCavityReport out;out.cavity=true;std::vector<size_t>ids;for(const auto&p:points){need(p.allFinite(),"cavity finite hand points");I idx;bool valid=true;for(int j=0;j<3;++j){double a=std::nearbyint((p[j]-s.origin[j])/s.pitch);if(a<0||a>=s.shape[j]){valid=false;break;}idx[j]=int(a);}if(valid){size_t i=at(s.shape,idx[0],idx[1],idx[2]);if(s.filled[i]&&!s.shell[i])ids.push_back(i);}}
 out.hand_points_in_air=ids.size();if(ids.empty())return out;std::vector<uint8_t>air(s.shell.size());for(size_t i=0;i<air.size();++i)air[i]=!s.shell[i];auto wall=edt(air,s.shape);std::vector<uint8_t>seeds(air.size(),1);bool any=false;
 for(size_t i:ids){double w=wall[i]*s.pitch;out.wall_distance_mm_max=std::max(out.wall_distance_mm_max,1000*w);if(w>=seed){seeds[i]=0;any=true;}}if(!any)return out;auto near=edt(seeds,s.shape);size_t removed=0;for(size_t i=0;i<air.size();++i)if(s.filled[i]&&!s.shell[i]&&near[i]*s.pitch<=radius){s.filled[i]=0;++removed;}s.cavity_voxels-=removed;out.pocket_cm3=double(removed)*std::pow(s.pitch,3)*1e6;depth(s);return out;
}
std::vector<double> hand_plug_signed_distance(const HandCavitySolid&s,double minimum,const HandPoints&pts){std::vector<uint8_t>region(s.depth.size()),opposite(region.size());bool any=false;for(size_t i=0;i<region.size();++i){region[i]=s.depth[i]>minimum;opposite[i]=!region[i];any|=region[i];}std::vector<double>out(pts.size(),1);if(!any)return out;auto d0=edt(opposite,s.shape),d1=edt(region,s.shape);std::vector<float>sd(region.size());for(size_t i=0;i<sd.size();++i)sd[i]=float((d0[i]-d1[i])*s.pitch);
 for(size_t i=0;i<pts.size();++i){V idx=(pts[i]-s.origin)/s.pitch,diff;for(int j=0;j<3;++j)diff[j]=idx[j]-std::clamp(idx[j],0.,double(s.shape[j]-1));out[i]=double(interpolate(sd,s.shape,idx))+std::sqrt(squared(diff))*s.pitch;}return out;}
void unite_hand_surface_grid(HandSurfaceGrid&g,const HandCavitySolid&s,double minimum){HandPoints pts;pts.reserve(g.values.size());for(int x=0;x<g.shape[0];++x)for(int y=0;y<g.shape[1];++y)for(int z=0;z<g.shape[2];++z)pts.push_back(g.origin+g.spacing*V(x,y,z));auto other=hand_plug_signed_distance(s,minimum,pts);for(size_t i=0;i<other.size();++i)g.values[i]=std::min(g.values[i],float(other[i]));}
std::pair<HandAnchors,HandAnchorBandReport> clamp_hand_anchor_depth(const HandAnchors&anchors,const HandSurfaceScene&scene,double maximum,std::optional<double>minimum,double pull,int iterations,bool articulated){
 need(anchors.size()==scene.frames&&!scene.grids.empty()&&iterations>=0,"anchor band dimensions");need(std::isfinite(maximum)&&std::isfinite(pull)&&(!minimum||std::isfinite(*minimum)),"anchor band settings");
 int T=anchors.size();auto c=at::empty({T,18,3},at::kDouble),act=at::empty({T,18},at::kBool);double*cp=c.data_ptr<double>();bool*ap=act.data_ptr<bool>();for(const auto&frame:anchors)for(const auto&a:frame){need(a.point.allFinite(),"anchor band finite anchor");for(int j=0;j<3;++j)*cp++=a.point[j];*ap++=a.active;}
 std::vector<at::Tensor>inv;for(size_t b=0;b<scene.grids.size();++b)inv.push_back(poses(scene,b,true));auto x=articulated?c.clone():transform(inv[0],c);auto x0=x.clone(),pulled=at::zeros({T,18},at::kDouble),bound=at::full({T,18},maximum,at::kDouble);
 for(int iteration=0;iteration<iterations;++iteration){auto xg=x.clone().set_requires_grad(true);at::Tensor sd;if(articulated){std::vector<at::Tensor>vals;for(size_t b=0;b<scene.grids.size();++b)vals.push_back(sample(scene.grids[b],transform(inv[b],xg)));sd=std::get<0>(at::stack(vals).min(0));}else sd=sample(scene.grids[0],xg);
 auto grad=torch::autograd::grad({sd.sum()},{xg})[0];sd=sd.detach();grad=grad/at::clamp_min(at::norm(grad,2,{-1},true),1e-9);auto outward=at::clamp_min(-sd-bound,0)*act,inward=at::zeros_like(outward);if(minimum&&pull>0){inward=at::minimum(at::clamp_min(sd+*minimum,0),pull-pulled)*act;pulled=pulled+inward;}x=x+(outward-inward).unsqueeze(-1)*grad;}
 auto cn=articulated?x:transform(poses(scene,0,false),x);cn=at::where(act.unsqueeze(-1),cn,c).contiguous();auto moved=at::norm(x-x0,2,{-1},false).contiguous();pulled=pulled.contiguous();auto out=anchors;cp=cn.data_ptr<double>();auto*mp=moved.data_ptr<double>();auto*pp=pulled.data_ptr<double>();size_t active=0,moved_count=0,pulled_count=0;HandAnchorBandReport report;report.applied=true;report.max_depth_mm=maximum*1000;report.min_depth_mm=minimum?*minimum*1000:-1;report.pull_mm=pull*1000;
 for(auto&frame:out)for(auto&a:frame){for(int j=0;j<3;++j)a.point[j]=*cp++;if(a.active){++active;moved_count+=*mp>1e-6;pulled_count+=*pp>1e-6;report.moved_mm_max=std::max(report.moved_mm_max,*mp*1000);}++mp;++pp;}if(active){report.moved_frac=double(moved_count)/active;report.pulled_in_frac=double(pulled_count)/active;}return {std::move(out),report};
}
HandSurfacePreparation prepare_hand_surface(const PreparedHumanHand&human,const HandAnchors&anchors,const std::vector<HandObjectBody>&bodies,const HandSurfaceSettings&s,const HandSurfaceGridOptions&g){
 need(human.frames.size()==anchors.size(),"surface preparation frame count");
 for(double x:{s.anchor_max_depth_mm,s.anchor_min_depth_mm,s.anchor_pull_mm,s.cavity_plug_mm,s.cavity_pitch,s.min_cavity_ratio})need(std::isfinite(x),"surface preparation finite settings");
 need(s.cavity_pitch>0&&s.min_cavity_ratio>=0,"surface preparation cavity settings");HandSurfacePreparation out;out.anchors=anchors;if(bodies.empty())return out;bool articulated=s.articulated||bodies.size()>1;bool band=s.anchor_max_depth_mm>=0&&(!articulated||s.anchor_band_bodies);
 // Convex plugs consume the hand-free solids even when anchor projection and
 // final surface optimization are disabled (including the fast preset).
 if(!band&&s.surface_iters<=0&&s.cavity_plug_mm<0)return out;
 out.scene=prepare_hand_surface_scene(bodies,anchors.size(),g);out.solids.resize(bodies.size());out.cavity_reports.resize(bodies.size());
 if(s.cavity_plug_mm>=0){need(human.surface.vertices.size()==anchors.size(),"cavity requires original human surface frame count");for(size_t b=0;b<bodies.size();++b){auto solid=build_hand_cavity_solid(bodies[b].mesh,s.cavity_pitch);if(double(solid.cavity_voxels)/std::max(size_t(1),solid.solid_voxels)<s.min_cavity_ratio)continue;HandPoints local;
   for(size_t t=0;t<anchors.size();++t){const auto&P=out.scene.poses[b][out.scene.poses[b].size()==1?0:t];for(const auto&p:human.surface.vertices[t]){V d=p-P.topRightCorner<3,1>(),v;for(int j=0;j<3;++j)v[j]=(P(0,j)*d[0]+P(1,j)*d[1])+P(2,j)*d[2];local.push_back(v);}}
   out.cavity_reports[b]=carve_hand_cavity_pocket(solid,local);unite_hand_surface_grid(out.scene.grids[b],solid,.001*s.cavity_plug_mm);out.solids[b]=std::move(solid);
 }}if(band){auto [a,r]=clamp_hand_anchor_depth(anchors,out.scene,.001*s.anchor_max_depth_mm,s.anchor_min_depth_mm>=0?std::optional<double>(.001*s.anchor_min_depth_mm):std::nullopt,.001*s.anchor_pull_mm,4,articulated);out.anchors=std::move(a);out.band_report=r;}return out;
}
} // namespace htmr::emr
