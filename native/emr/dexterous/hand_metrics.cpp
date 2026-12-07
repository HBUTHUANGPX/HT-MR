// Original EMR eval/metrics.py CPU profile; no Python and no grid distance surrogate.
#include "hand_metrics.hpp"
#include "geometry_accelerators.hpp"
#include "numpy_profile.hpp"
#include "emr/human/scipy_math.hpp"
#include "geometry_backend.hpp"
#include "ckdtree_decl.h"
#include <libqhull_r/qhull_ra.h>
#include <ATen/ATen.h>
#include <ATen/TensorIndexing.h>
#include <algorithm>
#include <numeric>
#include <numbers>
#include <map>
#include <fstream>
#include <sstream>
#include <cstring>
#include <boost/property_tree/xml_parser.hpp>
namespace htmr::emr {
namespace {
using V=Eigen::Vector3d;using M=Eigen::Matrix4d;using J=umr::Value;using at::indexing::Slice;
void need(bool b,const std::string&s){if(!b)throw std::invalid_argument("hand metrics: "+s);}
constexpr double nan=std::numeric_limits<double>::quiet_NaN();
const std::array<std::string,18> regions={"thumb_proximal","thumb_middle","thumb_distal","index_proximal","index_middle","index_distal","middle_proximal","middle_middle","middle_distal","ring_proximal","ring_middle","ring_distal","pinky_proximal","pinky_middle","pinky_distal","palm","upper_palm","pinky_base"};
double dot(const V&a,const V&b){return (a[0]*b[0]+a[1]*b[1])+a[2]*b[2];}
V local(const M&P,const V&p,bool translate=true){V d=translate?V(p-P.topRightCorner<3,1>()):p,v;for(int j=0;j<3;++j)v[j]=(P(0,j)*d[0]+P(1,j)*d[1])+P(2,j)*d[2];return v;}
J count(size_t n){return J::integer(std::to_string(n));}
J arr(const std::vector<double>&v){J a=J::array();for(double x:v)a.items.push_back(J::floating(x));return a;}
J arr(const std::vector<bool>&v){J a=J::array();for(bool x:v)a.items.push_back(J::logical(x));return a;}
J opt(const std::optional<std::vector<double>>&v){return v?arr(*v):J{};}
double median(std::vector<double> v){if(v.empty())return nan;for(double x:v)if(std::isnan(x))return nan;std::sort(v.begin(),v.end());size_t n=v.size();return n%2?v[n/2]:(v[n/2-1]+v[n/2])/2.;}
// NumPy pairwise summation order for contiguous float64 vectors.
double sum(const double*p,size_t n){if(n<8){double s=-0.;for(size_t i=0;i<n;++i)s+=p[i];return s;}if(n<=128){double r[8];std::copy(p,p+8,r);size_t i=8;for(;i+8<=n;i+=8)for(int j=0;j<8;++j)r[j]+=p[i+j];double s=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));for(;i<n;++i)s+=p[i];return s;}size_t m=(n/2)&~size_t(7);return sum(p,m)+sum(p+m,n-m);}
double mean(const std::vector<double>&v){return v.empty()?nan:sum(v.data(),v.size())/v.size();}
double ratio(size_t a,size_t b){return b?double(a)/double(b):nan;}
struct MetricTree {
 ckdtree tree{};std::vector<double> data;std::vector<intptr_t> indices;std::vector<ckdtreenode> nodes;double lo[3]{},hi[3]{};
 explicit MetricTree(const HandPoints&p):indices(p.size()) {need(!p.empty(),"empty sample tree");std::iota(indices.begin(),indices.end(),0);for(auto&v:p)for(int j=0;j<3;++j)data.push_back(v[j]);for(int j=0;j<3;++j){lo[j]=hi[j]=p[0][j];for(auto&v:p){lo[j]=std::min(lo[j],v[j]);hi[j]=std::max(hi[j],v[j]);}}tree.tree_buffer=&nodes;tree.raw_data=data.data();tree.n=p.size();tree.m=3;tree.leafsize=16;tree.raw_maxes=hi;tree.raw_mins=lo;tree.raw_indices=indices.data();tree.raw_boxsize_data=nullptr;double a[3],b[3];std::copy(lo,lo+3,a);std::copy(hi,hi+3,b);build_ckdtree(&tree,0,tree.n,b,a,1,1);tree.ctree=nodes.data();tree.size=nodes.size();for(auto&node:nodes){node.less=node.split_dim<0?nullptr:nodes.data()+node._less;node.greater=node.split_dim<0?nullptr:nodes.data()+node._greater;}}
 std::pair<std::vector<double>,std::vector<intptr_t>> query(const HandPoints&p,size_t k=1)const{std::vector<double> x;for(auto&v:p)for(int j=0;j<3;++j)x.push_back(v[j]);std::vector<double>d(p.size()*k);std::vector<intptr_t>idx(d.size()),ks(k);std::iota(ks.begin(),ks.end(),1);query_knn(&tree,d.data(),idx.data(),x.data(),p.size(),ks.data(),k,k,0.,2.,INFINITY);return {d,idx};}
};
at::TensorOptions opts(){return at::TensorOptions().dtype(at::kDouble).device(at::kCPU);}
at::Tensor tensor(const Eigen::MatrixXd&a){auto t=at::empty({a.rows(),a.cols()},opts());auto*p=t.data_ptr<double>();for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j)*p++=a(i,j);return t;}
at::Tensor points(const HandPoints&p){auto t=at::empty({int64_t(p.size()),3},opts());double*d=t.data_ptr<double>();for(auto&v:p)for(int j=0;j<3;++j)*d++=v[j];return t;}
at::Tensor rotation(const at::Tensor&w){auto x=w.select(-1,0),y=w.select(-1,1),z=w.select(-1,2),zero=at::zeros_like(x);auto shape=w.sizes().vec();shape.pop_back();shape.push_back(3);shape.push_back(3);auto k=at::stack({zero,-z,y,z,zero,-x,-y,x,zero},-1).reshape(shape);auto s=(w*w).sum(-1),small=s<1e-6,ss=at::where(small,at::ones_like(s),s),t=ss.sqrt();auto a=at::where(small,1.-s/6.+s.square()/120.,t.sin()/t),b=at::where(small,.5-s/24.+s.square()/720.,(1.-t.cos())/ss);return at::eye(3,w.options()).expand_as(k)+a.unsqueeze(-1).unsqueeze(-1)*k+b.unsqueeze(-1).unsqueeze(-1)*at::matmul(k,k);}
struct Poses {at::Tensor all;std::vector<std::string> names;};
Poses poses(const HandMetricsModel&m,const Eigen::MatrixXd&q){
 const auto&js=m.robot.joints();int64_t T=q.rows(),N=js.size();auto qt=tensor(q);std::vector<int> order;std::vector<std::string> names{m.robot.root_link()};for(size_t p=0;p<names.size();++p)for(int j=0;j<N;++j)if(js[j].parent==names[p]){order.push_back(j);names.push_back(js[j].child);}need(int64_t(order.size())==N,"joint tree");
 auto axes=at::empty({N,3},opts()),orig=at::empty({N,4,4},opts()),vals=at::empty({T,N},opts()),rev=at::zeros({N},opts()),pris=at::zeros({N},opts());
 for(int i=0;i<N;++i){auto&j=js[order[i]];for(int k=0;k<3;++k)axes.data_ptr<double>()[3*i+k]=j.axis[k];for(int a=0;a<4;++a)for(int b=0;b<4;++b)orig.data_ptr<double>()[16*i+4*a+b]=j.origin(a,b);if(j.type==RobotJoint::Revolute)rev.data_ptr<double>()[i]=1;if(j.type==RobotJoint::Prismatic)pris.data_ptr<double>()[i]=1;for(int t=0;t<T;++t)vals.data_ptr<double>()[t*N+i]=j.type==RobotJoint::Fixed?0.:q(t,6+j.actuator)*j.multiplier+j.offset;}
 // Match RobotHand(dtype=float32): round q and kinematic buffers before
 // joint motion/FK, not the completed double-precision world transforms.
 if(m.precision==HandMetricsPrecision::CheckerFloat32){
  qt=qt.to(at::kFloat);axes=axes.to(at::kFloat);orig=orig.to(at::kFloat);
  rev=rev.to(at::kFloat);pris=pris.to(at::kFloat);vals=vals.to(at::kFloat);
  for(int i=0;i<N;++i){const auto&j=js[order[i]];
   if(j.type==RobotJoint::Fixed)vals.select(1,i).zero_();
   else vals.select(1,i).copy_(qt.select(1,6+j.actuator)*float(j.multiplier)+float(j.offset));
  }
 }
 auto motion=at::zeros({T,N,4,4},qt.options());motion.index_put_({Slice(),Slice(),Slice(0,3),Slice(0,3)},rotation(axes*(vals*rev).unsqueeze(-1)));motion.index_put_({Slice(),Slice(),Slice(0,3),3},axes*(vals*pris).unsqueeze(-1));motion.index_put_({Slice(),Slice(),3,3},1.);
 auto loc=at::matmul(orig,motion);std::vector<at::Tensor> p{at::eye(4,qt.options()).expand({T,4,4})};for(int i=0;i<N;++i){auto&j=js[order[i]];int parent=std::find(names.begin(),names.end(),j.parent)-names.begin();p.push_back(at::matmul(p.at(parent),loc.select(1,i)));}
 auto base=at::zeros({T,4,4},qt.options());base.index_put_({Slice(),Slice(0,3),Slice(0,3)},rotation(qt.slice(1,3,6)));base.index_put_({Slice(),Slice(0,3),3},qt.slice(1,0,3));base.index_put_({Slice(),3,3},1.);
 return {at::matmul(base.unsqueeze(1),at::stack(p,1)).contiguous(),names};
}
M matrix(const Poses&p,size_t t,const std::string&name){size_t i=std::find(p.names.begin(),p.names.end(),name)-p.names.begin();need(i<p.names.size(),"unknown evaluation link");M out;auto storage=p.all.select(0,t).select(0,i).to(at::kDouble).contiguous();const double*d=storage.data_ptr<double>();for(int a=0;a<4;++a)for(int b=0;b<4;++b)out(a,b)=d[a*4+b];return out;}
std::vector<HandPoints> surface_world(const DexterousHandGeometry&g,const Poses&pp){
  size_t T=pp.all.size(0);std::vector<HandPoints> surface(T);size_t start=0;while(start<g.surface.size()){size_t end=start+1;int link=g.surface[start].link;while(end<g.surface.size()&&g.surface[end].link==link)++end;HandPoints pts;for(size_t i=start;i<end;++i)pts.push_back(g.surface[i].point);auto li=std::find(pp.names.begin(),pp.names.end(),g.link_names.at(link))-pp.names.begin();auto P=pp.all.select(1,li);auto X=(at::matmul(points(pts).to(P.scalar_type()),P.slice(1,0,3).slice(2,0,3).transpose(-1,-2))+P.index({Slice(),Slice(0,3),3}).unsqueeze(1)).to(at::kDouble).contiguous();auto*d=X.data_ptr<double>();for(size_t t=0;t<T;++t)for(size_t j=0;j<pts.size();++j){surface[t].push_back(V(d[0],d[1],d[2]));d+=3;}start=end;}
return surface;}
at::Tensor closest(const at::Tensor&p,const at::Tensor&a,const at::Tensor&b,const at::Tensor&c){auto dp=[](auto&a,auto&b){return(a*b).sum(-1);};auto div=[](const at::Tensor&a,const at::Tensor&b){return a/at::where(b.abs()>1e-30,b,at::full_like(b,1e-30));};auto ab=b-a,ac=c-a,ap=p-a,bp=p-b,cp=p-c;auto d1=dp(ab,ap),d2=dp(ac,ap),d3=dp(ab,bp),d4=dp(ac,bp),d5=dp(ab,cp),d6=dp(ac,cp);auto va=d3*d6-d5*d4,vb=d5*d2-d1*d6,vc=d1*d4-d3*d2,den=va+vb+vc;auto out=a+ab*div(vb,den).unsqueeze(-1)+ac*div(vc,den).unsqueeze(-1);auto select=[&](auto mask,auto value){out=at::where(mask.unsqueeze(-1),value,out);};select((va<=0)&(d4-d3>=0)&(d5-d6>=0),b+(c-b)*div(d4-d3,(d4-d3)+(d5-d6)).unsqueeze(-1));select((vb<=0)&(d2>=0)&(d6<=0),a+ac*div(d2,d2-d6).unsqueeze(-1));select((d6>=0)&(d5<=d6),c);select((vc<=0)&(d1>=0)&(d3<=0),a+ab*div(d1,d1-d3).unsqueeze(-1));select((d3>=0)&(d4<=d3),b);select((d1<=0)&(d2<=0),a);return out;}
void append(HandMesh&a,const HandMesh&b){int n=a.vertices.size();a.vertices.insert(a.vertices.end(),b.vertices.begin(),b.vertices.end());for(auto f:b.faces)a.faces.push_back((f.array()+n).matrix());}
}
std::vector<double> hand_metrics_mesh_distance(const HandMesh&m,const HandPoints&p){
 need(!m.faces.empty()&&!m.vertices.empty(),"empty distance mesh");for(auto&v:m.vertices)need(v.allFinite(),"nonfinite mesh");auto v=points(m.vertices);auto tri=at::empty({int64_t(m.faces.size()),3,3},opts());double*d=tri.data_ptr<double>();for(auto f:m.faces)for(int j=0;j<3;++j){need(f[j]>=0&&size_t(f[j])<m.vertices.size(),"face index");for(int k=0;k<3;++k)*d++=m.vertices[f[j]][k];}
 auto ar=at::norm(at::linalg_cross(tri.select(1,1)-tri.select(1,0),tri.select(1,2)-tri.select(1,0),-1),2,{-1},false);auto scale=(v.amax({0})-v.amin({0})).square().sum();tri=tri.index({ar>1e-12*scale});need(tri.size(0)>0,"mesh has no non-degenerate triangle");auto a=tri.select(1,0),b=tri.select(1,1),c=tri.select(1,2),cent=tri.mean({1});HandPoints centres;auto centre_data=cent.contiguous();auto*cd=centre_data.data_ptr<double>();for(int64_t i=0;i<cent.size(0);++i)centres.emplace_back(cd[3*i],cd[3*i+1],cd[3*i+2]);MetricTree tree(centres);auto pt=points(p);std::vector<double> out(p.size());int64_t step=std::max<int64_t>(1,(1<<18)/tri.size(0));
 for(int64_t s=0;s<pt.size(0);s+=step){auto x=pt.slice(0,s,std::min(pt.size(0),s+step)).unsqueeze(1);auto dif=closest(x,a,b,c)-x;auto best=dif.square().sum(-1).amin({1}).sqrt();auto norm=at::norm(dif,2,{-1},false);auto ids=tree.query(HandPoints(p.begin()+s,p.begin()+std::min(pt.size(0),s+step)),std::min<int64_t>(8,tri.size(0))).second;auto nn=at::from_blob(ids.data(),{x.size(0),std::min<int64_t>(8,tri.size(0))},at::TensorOptions().dtype(at::kLong)).clone();auto upper=norm.gather(1,nn).amin({1});auto res=at::minimum(best,upper).contiguous();std::copy(res.data_ptr<double>(),res.data_ptr<double>()+res.numel(),out.begin()+s);}
 return out;
}
std::vector<double> hand_metrics_penetration(const std::vector<HandPoints>&surface,const HandObjectBody&body,std::optional<uint64_t>seed){
 if(auto hooks=certified::active_accelerators;hooks&&hooks->penetration)return hooks->penetration(surface,body,seed);
 need(body.poses.empty()||body.poses.size()==1||body.poses.size()==surface.size(),"object pose frame count");auto m=hand_contact_solid_union(body.mesh);HandPoints p;std::vector<size_t> frames;V lo=V::Constant(INFINITY),hi=V::Constant(-INFINITY);for(auto&v:m.vertices){lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);}for(size_t t=0;t<surface.size();++t){M P=body.poses.empty()?M::Identity():body.poses[std::min(t,body.poses.size()-1)];for(auto&v:surface[t]){V x=local(P,v);if((x.array()>=lo.array()).all()&&(x.array()<=hi.array()).all()){p.push_back(x);frames.push_back(t);}}}
 std::vector<double> result(surface.size());if(p.empty())return result;auto in=hand_surface_mesh_inside(m,p,seed);HandPoints hit;std::vector<size_t> f;for(size_t i=0;i<p.size();++i)if(in[i]){hit.push_back(p[i]);f.push_back(frames[i]);}if(hit.empty())return result;auto dist=hand_metrics_mesh_distance(m,hit);for(size_t i=0;i<f.size();++i)result[f[i]]=std::max(result[f[i]],dist[i]);return result;
}
std::vector<double> hand_metrics_cavity_penetration(const std::vector<HandPoints>&surface,const HandCavitySolid&s,const std::vector<M>&poses){
 need(poses.empty()||poses.size()==1||poses.size()==surface.size(),"cavity pose frame count");need(s.pitch>0&&s.shape.minCoeff()>0&&s.depth.size()==size_t(s.shape[0])*s.shape[1]*s.shape[2],"cavity grid dimensions");std::vector<double> out(surface.size());for(size_t t=0;t<surface.size();++t){M P=poses.empty()?M::Identity():poses[std::min(t,poses.size()-1)];for(auto&v:surface[t]){V x=(local(P,v)-s.origin)/s.pitch;if((x.array()<0).any()||(x.array()>(s.shape.cast<double>().array()-1)).any())continue;Eigen::Vector3i a=x.array().floor().cast<int>();V f=x-a.cast<double>();double value=0;for(int dx=0;dx<2;++dx)for(int dy=0;dy<2;++dy)for(int dz=0;dz<2;++dz){int ix=std::min(a[0]+dx,s.shape[0]-1),iy=std::min(a[1]+dy,s.shape[1]-1),iz=std::min(a[2]+dz,s.shape[2]-1);double z=s.depth[(size_t(ix)*s.shape[1]+iy)*s.shape[2]+iz];z*=dx?f[0]:1-f[0];z*=dy?f[1]:1-f[1];z*=dz?f[2]:1-f[2];value+=z;}out[t]=std::max(out[t],double(float(value)));}}return out;
}
HandClipMetrics evaluate_hand_clip(const HandMetricsModel&m,const Eigen::MatrixXd&q,const HandAnchors&anchors,const std::vector<HandObjectBody>&bodies,const std::vector<std::optional<HandCavitySolid>>&solids,const HandMetricsOptions&o){
 need(o.eq15=="grouped"||o.eq15=="sentence","eq15 must be sentence or grouped");need(q.cols()==m.robot.nv()&&q.allFinite(),"q dimension/nonfinite");need(size_t(q.rows())==anchors.size(),"anchor frame count");need(solids.empty()||solids.size()==bodies.size(),"solids/body count");const auto&g=m.geometry.solver;size_t T=q.rows(),F=g.pads.size();need(m.pad_components.size()==F&&m.pad_finger.size()==F&&m.geometry.palmar_masks.size()==F,"model pad dimensions");HandClipMetrics out;out.num_frames=T;out.options=o;out.frame_has_anchor.resize(T);auto pp=poses(m,q);
 Eigen::MatrixXd onehot=Eigen::MatrixXd::Zero(18,F),fa=Eigen::MatrixXd::Zero(T,18),act=fa;for(int r=0;r<18;++r){int p=m.geometry.region_pad[r];need(p>=-1&&p<int(F),"region pad index");if(p>=0)onehot(r,p)=1;for(size_t t=0;t<T;++t){const auto&a=anchors[t][r];need(a.point.allFinite()&&a.direction.allFinite()&&std::isfinite(a.force),"nonfinite anchor");if(a.active&&p>=0){act(t,r)=1;fa(t,r)=a.force;}}}
 Eigen::MatrixXd force=hand_numpy::matmul(fa,onehot),activity=hand_numpy::matmul(act,onehot),back=hand_numpy::matmul(force,onehot.transpose()),w(T,18);for(size_t t=0;t<T;++t)for(int r=0;r<18;++r)w(t,r)=back(t,r)>0?fa(t,r):act(t,r);Eigen::MatrixXd weights=hand_numpy::matmul(w,onehot);
 std::vector<V> cw,dw;for(size_t t=0;t<T;++t)for(size_t f=0;f<F;++f)if(activity(t,f)>0){HandAnchorMetric row;row.frame=t;row.pad=f;row.pad_link=g.link_names.at(g.pads[f].link);row.finger=m.pad_finger[f];row.force=force(t,f);V c=V::Zero(),d=V::Zero();for(int r=0;r<18;++r){double wf=w(t,r)*onehot(r,f);for(int j=0;j<3;++j){c[j]+=wf*anchors[t][r].point[j];d[j]+=wf*anchors[t][r].direction[j];}if(onehot(r,f)&&anchors[t][r].active)row.regions.push_back(regions[r]);}c/=weights(t,f);double dn=std::sqrt(dot(d,d));d/=dn>0?dn:1.;cw.push_back(c);dw.push_back(d);out.records.push_back(row);out.frame_has_anchor[t]=true;}
 for(size_t f=0;f<F;++f){HandPoints p,dirs;std::vector<size_t> rows;auto&pad=g.pads[f];for(size_t i=0;i<out.records.size();++i)if(out.records[i].pad==f){auto P=matrix(pp,out.records[i].frame,g.link_names.at(pad.link));p.push_back(local(P,cw[i]));dirs.push_back(local(P,dw[i],false));rows.push_back(i);}if(rows.empty())continue;HandMesh all;for(auto&part:m.pad_components[f])append(all,part);auto gap=hand_metrics_mesh_distance(all,p);std::vector<bool> inside(p.size());for(auto&part:m.pad_components[f]){auto in=hand_surface_mesh_inside(part,p,o.ray_retry_seed);for(size_t i=0;i<p.size();++i)inside[i]=inside[i]||in[i];}
 HandPoints valid;std::vector<size_t> ids;for(size_t k=0;k<pad.samples.size();++k)if(pad.samples[k].valid){valid.push_back(pad.samples[k].point);ids.push_back(k);}need(!valid.empty(),"pad has no samples");auto nearest=MetricTree(valid).query(p);for(size_t j=0;j<p.size();++j){auto&r=out.records[rows[j]];size_t id=ids[nearest.second[j]];double best=nearest.first[j];r.inside=inside[j];r.gap_mm=gap[j]*1000.;r.within_delta=gap[j]<=o.delta_c;r.nearest_sample=id;r.nearest_sample_dist_mm=best*1000.;r.nearest_sample_palmar=m.geometry.palmar_masks.at(f).at(id);r.cos_normal=detail::numpy_einsum3(pad.samples[id].normal[0],pad.samples[id].normal[1],pad.samples[id].normal[2],dirs[j][0],dirs[j][1],dirs[j][2]);r.established_sentence=r.inside||(r.within_delta&&r.nearest_sample_palmar);r.established_grouped=(r.inside||r.within_delta)&&r.nearest_sample_palmar;r.established=o.eq15=="sentence"?r.established_sentence:r.established_grouped;r.in_cone=r.established&&r.cos_normal>=std::cos(o.cone_deg*(std::numbers::pi/180.));}
 }
 std::vector<double> best(out.records.size(),INFINITY);std::vector<size_t> near(out.records.size());for(size_t f=0;f<F;++f){auto&pad=g.pads[f];HandPoints samples,queries;for(size_t k=0;k<pad.samples.size();++k)if(pad.samples[k].valid&&m.geometry.palmar_masks[f][k])samples.push_back(pad.samples[k].point);if(samples.empty()||out.records.empty())continue;for(size_t i=0;i<out.records.size();++i)queries.push_back(local(matrix(pp,out.records[i].frame,g.link_names.at(pad.link)),cw[i]));auto nn=MetricTree(samples).query(queries);for(size_t i=0;i<out.records.size();++i)if(nn.first[i]<best[i]){best[i]=nn.first[i];near[i]=f;}}for(size_t i=0;i<out.records.size();++i){auto&r=out.records[i];r.nearest_palmar_pad=near[i];r.nearest_palmar_dist_mm=best[i]*1000.;r.correct_region=r.established&&m.pad_finger[near[i]]==r.finger;r.correct_pad=r.established&&near[i]==r.pad;}
 if(!bodies.empty()){
  auto surface=surface_world(g,pp);
  std::vector<double> shell(T),cavity(T);bool has_cavity=false;for(size_t b=0;b<bodies.size();++b){auto p=hand_metrics_penetration(surface,bodies[b],o.ray_retry_seed);for(size_t t=0;t<T;++t)shell[t]=std::max(shell[t],p[t]);if(!solids.empty()&&solids[b]){has_cavity=true;auto c=hand_metrics_cavity_penetration(surface,*solids[b],bodies[b].poses);for(size_t t=0;t<T;++t)cavity[t]=std::max(cavity[t],c[t]);}}
  std::vector<double> pen(T);for(size_t t=0;t<T;++t){pen[t]=std::max(shell[t],cavity[t])*1000.;shell[t]*=1000.;cavity[t]*=1000.;}out.penetration_mm=pen;out.penetration_shell_mm=shell;if(has_cavity)out.penetration_cavity_mm=cavity;out.penetration_source=has_cavity?"mesh+cavity_fill":"mesh";
 }
 return out;
}
J HandAnchorMetric::to_value()const{J out=J::object();
#define I(k) out.set(#k,count(k))
#define D(k) out.set(#k,J::floating(k))
#define B(k) out.set(#k,J::logical(k))
 I(frame);I(pad);out.set("pad_link",J::string(pad_link));J rs=J::array();for(auto&r:regions)rs.items.push_back(J::string(r));out.set("regions",rs);out.set("finger",J::string(finger));D(force);B(inside);D(gap_mm);B(within_delta);I(nearest_sample);D(nearest_sample_dist_mm);B(nearest_sample_palmar);B(established);B(established_sentence);B(established_grouped);D(cos_normal);B(in_cone);I(nearest_palmar_pad);D(nearest_palmar_dist_mm);B(correct_region);B(correct_pad);
#undef I
#undef D
#undef B
 return out;}
J HandClipMetrics::summary()const{
 size_t n=records.size(),est=0,rr=0,rp=0,ic=0;std::vector<double> gap;for(auto&r:records){est+=r.established;rr+=r.correct_region;rp+=r.correct_pad;ic+=r.in_cone;gap.push_back(r.gap_mm);}J s=J::object();s.set("name",options.name?J::string(*options.name):J{});s.set("n_frames",count(num_frames));s.set("n_anchor_frames",count(n));s.set("n_established",count(est));s.set("n_correct_region",count(rr));s.set("n_correct_pad",count(rp));s.set("n_in_cone",count(ic));s.set("contact_rate",J::floating(ratio(est,n)));s.set("correct_region_rate",J::floating(ratio(rr,n)));s.set("correct_pad_rate",J::floating(ratio(rp,n)));s.set("in_cone_rate",J::floating(ratio(ic,n)));s.set("region_given_contact",J::floating(ratio(rr,est)));s.set("pad_given_contact",J::floating(ratio(rp,est)));s.set("in_cone_given_contact",J::floating(ratio(ic,est)));s.set("gap_mm_median",J::floating(median(gap)));s.set("gap_mm_mean",J::floating(mean(gap)));
 auto med=[&](const std::optional<std::vector<double>>&v,bool active){if(!v)return J{};need(v->size()==num_frames&&frame_has_anchor.size()==num_frames,"penetration/frame dimensions");std::vector<double>x;for(size_t i=0;i<v->size();++i)if(!active||frame_has_anchor[i])x.push_back((*v)[i]);return J::floating(median(x));};s.set("pen_mm_median",med(penetration_mm,true));s.set("pen_mm_median_all_frames",med(penetration_mm,false));s.set("pen_mm_max",penetration_mm?J::floating(penetration_mm->empty()?nan:*std::max_element(penetration_mm->begin(),penetration_mm->end())):J{});s.set("pen_mm_median_shell",med(penetration_shell_mm,true));s.set("pen_mm_median_cavity",med(penetration_cavity_mm,true));return s;
}
J HandClipMetrics::to_value()const{J o=J::object(),r=J::array();for(auto&x:records)r.items.push_back(x.to_value());o.set("records",r);o.set("summary",summary());o.set("frame_has_anchor",arr(frame_has_anchor));o.set("penetration_mm",opt(penetration_mm));o.set("penetration_shell_mm",opt(penetration_shell_mm));o.set("penetration_cavity_mm",opt(penetration_cavity_mm));return o;}
HandClipMetrics HandClipMetrics::with_delta_c(double delta,const std::vector<std::string>&finger)const{auto out=*this;out.options.delta_c=delta;bool sentence=!records.empty(),diff=false;for(auto&r:records){sentence&=r.established==r.established_sentence;diff|=r.established!=r.established_grouped;}sentence&=diff;for(auto&r:out.records){r.within_delta=r.gap_mm<=delta*1000.;r.established_sentence=r.inside||(r.within_delta&&r.nearest_sample_palmar);r.established_grouped=(r.inside||r.within_delta)&&r.nearest_sample_palmar;r.established=sentence?r.established_sentence:r.established_grouped;r.in_cone=r.established&&r.cos_normal>=std::cos(options.cone_deg*(std::numbers::pi/180.));r.correct_region=r.established&&finger.at(r.nearest_palmar_pad)==r.finger;r.correct_pad=r.established&&r.nearest_palmar_pad==r.pad;}return out;}
} // namespace htmr::emr
namespace htmr::emr {
namespace {
double numeric(const J&x){return x.kind==J::Kind::Integer?std::stod(x.text):x.real;}
const J& field(const J&x,const std::string&k){auto*p=x.find(k);need(p,"missing report key "+k);return *p;}
const std::array<const char*,8> count_keys={"n_clips","n_anchor_frames","n_established","n_correct_region","n_correct_pad","n_in_cone","n_pen_clips","n_pen_frames"};
void rates(J&o){size_t n=numeric(field(o,"n_anchor_frames")),e=numeric(field(o,"n_established"));o.set("contact_rate",J::floating(ratio(e,n)));for(auto item:{std::pair{"correct_region","region"},std::pair{"correct_pad","pad"},std::pair{"in_cone","in_cone"}}){size_t c=numeric(field(o,std::string("n_")+item.first));o.set(std::string(item.first)+"_rate",J::floating(ratio(c,n)));o.set(std::string(item.second)+"_given_contact",J::floating(ratio(c,e)));}}
void clip_stats(J&o,const J&clips){
 auto stat=[&](const char*key,bool avg,bool nullable){std::vector<double> v;bool any=false,finite=false;for(auto&s:clips.items){auto*p=s.find(key);if(!p||p->kind==J::Kind::Null)continue;any=true;double x=numeric(*p);finite|=std::isfinite(x);if(!std::isnan(x))v.push_back(x);}return !any&&nullable?J{}:J::floating(!finite?nan:avg?mean(v):median(v));};
 o.set("gap_mm_clip_median_mean",stat("gap_mm_median",true,false));o.set("pen_mm_clip_max_mean",stat("pen_mm_max",true,true));auto g=stat("gap_mm_median",false,false),p=stat("pen_mm_median",false,true);o.set("gap_mm_clip_median_median",g);o.set("pen_mm_clip_median_median",p);o.set("gap_mm_tab1",g);o.set("pen_mm_tab1",p);o.set("pen_mm_tab1_shell",stat("pen_mm_median_shell",false,true));o.set("pen_mm_tab1_cavity",stat("pen_mm_median_cavity",false,true));
}
}
J aggregate_hand_metrics(const std::vector<HandClipMetrics>&clips){J o=J::object(),per=J::array();size_t n=0,e=0,rr=0,rp=0,ic=0,np=0;std::vector<double> gaps,pa,pall;for(auto&c:clips){per.items.push_back(c.summary());for(auto&r:c.records){++n;e+=r.established;rr+=r.correct_region;rp+=r.correct_pad;ic+=r.in_cone;gaps.push_back(r.gap_mm);}if(c.penetration_mm){++np;for(size_t t=0;t<c.penetration_mm->size();++t){pall.push_back((*c.penetration_mm)[t]);if(c.frame_has_anchor.at(t))pa.push_back((*c.penetration_mm)[t]);}}}size_t counts[]={clips.size(),n,e,rr,rp,ic,np,pa.size()};for(int i=0;i<8;++i)o.set(count_keys[i],count(counts[i]));rates(o);o.set("gap_mm_pooled_median",J::floating(median(gaps)));o.set("pen_mm_pooled_median",np?J::floating(median(pa)):J{});o.set("pen_mm_pooled_median_all_frames",np?J::floating(median(pall)):J{});clip_stats(o,per);o.set("per_clip",per);return o;}
J combine_hand_metric_beds(const std::vector<J>&beds){J o=J::object(),per=J::array();for(auto k:count_keys){size_t n=0;for(auto&b:beds)n+=size_t(numeric(field(b,k)));o.set(k,count(n));}for(auto&b:beds)if(auto*p=b.find("per_clip"))per.items.insert(per.items.end(),p->items.begin(),p->items.end());rates(o);for(auto k:{"gap_mm_pooled_median","pen_mm_pooled_median","pen_mm_pooled_median_all_frames"})o.set(k,J{});clip_stats(o,per);for(auto pair:{std::pair{"gap_mm_tab1","n_anchor_frames"},std::pair{"pen_mm_tab1","n_pen_frames"}}){std::vector<double> w,v;for(auto&b:beds){auto*x=b.find(pair.first);double weight=numeric(field(b,pair.second));if(x&&x->kind!=J::Kind::Null&&weight>0&&std::isfinite(numeric(*x))){v.push_back(numeric(*x)*weight);w.push_back(weight);}}o.set(pair.first,v.empty()?J{}:J::floating(sum(v.data(),v.size())/sum(w.data(),w.size())));}o.set("per_clip",per);return o;}
} // namespace htmr::emr

namespace htmr::emr { namespace {
std::string contents(const std::filesystem::path&p){std::ifstream f(p,std::ios::binary);need(bool(f),"cannot open "+p.string());return {std::istreambuf_iterator<char>(f),{}};}
HandMesh read_mesh(const std::filesystem::path &path) {
  auto data = contents(path);
  HandMesh m;
  auto ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  if (ext == ".stl") {
    uint32_t nf = 0;
    if (data.size() >= 84)
      std::memcpy(&nf, data.data() + 80, 4);
    if (data.size() == 84 + size_t(nf) * 50) {
      for (uint32_t i = 0; i < nf; ++i) {
        Eigen::Vector3i f;
        for (int j = 0; j < 3; ++j) {
          V p;
          for (int k = 0; k < 3; ++k) {
            float x;
            std::memcpy(&x, data.data() + 84 + i * 50 + 12 + j * 12 + k * 4, 4);
            p[k] = x;
          }
          f[j] = m.vertices.size();
          m.vertices.push_back(p);
        }
        m.faces.push_back(f);
      }
    } else {
      std::istringstream in(data);
      std::string word;
      Eigen::Vector3i f;
      int j = 0;
      while (in >> word)
        if (word == "vertex") {
          V p;
          need(bool(in >> p[0] >> p[1] >> p[2]), "bad ASCII STL");
          f[j++] = m.vertices.size();
          m.vertices.push_back(p);
          if (j == 3) {
            m.faces.push_back(f);
            j = 0;
          }
        }
      need(j == 0, "incomplete STL facet");
    }
  } else if (ext == ".obj") {
    std::istringstream in(data);
    std::string line;
    while (std::getline(in, line)) {
      std::istringstream f(line);
      std::string tag;
      f >> tag;
      if (tag == "v") {
        V p;
        need(bool(f >> p[0] >> p[1] >> p[2]), "bad OBJ vertex");
        m.vertices.push_back(p);
      } else if (tag == "f") {
        std::vector<int> idx;
        std::string s;
        while (f >> s) {
          int n = std::stoi(s.substr(0, s.find('/')));
          idx.push_back(n > 0 ? n - 1 : int(m.vertices.size()) + n);
        }
        need(idx.size() == 3, "production OBJ requires triangular faces");
        m.faces.push_back({idx[0], idx[1], idx[2]});
      }
    }
  } else
    throw std::invalid_argument("unsupported production mesh extension " + ext);
  need(!m.faces.empty(), "empty mesh " + path.string());
  // Trimesh process: merge vertices at 1e-8, retaining first-appearance order.
  std::map<std::array<int64_t, 3>, int> unique;
  HandPoints v;
  std::vector<int> map;
  for (auto &p : m.vertices) {
    std::array<int64_t, 3> key;
    for (int k = 0; k < 3; ++k)
      key[k] = int64_t(std::nearbyint(p[k] * 1e8));
    auto [it, added] = unique.emplace(key, v.size());
    if (added)
      v.push_back(p);
    map.push_back(it->second);
  }
  for (auto &f : m.faces)
    for (int k = 0; k < 3; ++k)
      f[k] = map.at(f[k]);
  m.vertices = std::move(v);
  return m;
}
V xyz(const std::string&s){V v;std::istringstream f(s);need(bool(f>>v[0]>>v[1]>>v[2]),"invalid xyz");return v;}
M transform(const boost::property_tree::ptree&n){V r=xyz(n.get<std::string>("origin.<xmlattr>.rpy","0 0 0"));double si=std::sin(r[0]),sj=std::sin(r[1]),sk=std::sin(r[2]),ci=std::cos(r[0]),cj=std::cos(r[1]),ck=std::cos(r[2]),cc=ci*ck,cs=ci*sk,sc=si*ck,ss=si*sk;M p=M::Identity();p.topLeftCorner<3,3>()<<cj*ck,sj*sc-cs,sj*cc+ss,cj*sk,sj*ss+cc,sj*cs-sc,-sj,cj*si,cj*ci;p.topRightCorner<3,1>()=xyz(n.get<std::string>("origin.<xmlattr>.xyz","0 0 0"));return p;}
void apply(HandMesh&m,const M&p){if((p-M::Identity()).cwiseAbs().maxCoeff()<1e-8)return;Eigen::MatrixXd v(4,m.vertices.size());for(size_t i=0;i<m.vertices.size();++i){v.col(i).head<3>()=m.vertices[i];v(3,i)=1.;}auto out=hand_numpy::matmul(p,v);for(size_t i=0;i<m.vertices.size();++i)m.vertices[i]=out.col(i).head<3>();if(p.topLeftCorner<3,3>().determinant()<0)for(auto&f:m.faces)std::swap(f[0],f[2]);}
HandMesh box(const V&size){HandMesh m;for(int x=0;x<2;++x)for(int y=0;y<2;++y)for(int z=0;z<2;++z)m.vertices.emplace_back((x-.5)*size[0],(y-.5)*size[1],(z-.5)*size[2]);m.faces={{1,3,0},{4,1,0},{0,3,2},{2,4,0},{1,7,3},{5,1,4},{5,7,1},{3,7,2},{6,4,2},{2,7,6},{6,5,4},{7,5,6}};return m;}
HandMesh sphere(double radius){HandMesh m; m.vertices={{-0.5257311121191336,0.85065080835204,0.0},{0.5257311121191336,0.85065080835204,0.0},{-0.5257311121191336,-0.85065080835204,0.0},{0.5257311121191336,-0.85065080835204,0.0},{0.0,-0.5257311121191336,0.85065080835204},{0.0,0.5257311121191336,0.85065080835204},{0.0,-0.5257311121191336,-0.85065080835204},{0.0,0.5257311121191336,-0.85065080835204},{0.85065080835204,0.0,-0.5257311121191336},{0.85065080835204,0.0,0.5257311121191336},{-0.85065080835204,0.0,-0.5257311121191336},{-0.85065080835204,0.0,0.5257311121191336}};m.faces={{0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},{1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},{3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},{4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1}};
 for(int iteration=0;iteration<3;++iteration){std::map<std::pair<int,int>,int> edges;for(auto f:m.faces)for(int j=0;j<3;++j)edges.emplace(std::minmax(f[j],f[(j+1)%3]),0);for(auto&[edge,id]:edges){id=m.vertices.size();m.vertices.push_back((m.vertices[edge.first]+m.vertices[edge.second])/2.);}std::vector<Eigen::Vector3i> fs;for(auto f:m.faces){int a=edges.at(std::minmax(f[0],f[1])),b=edges.at(std::minmax(f[1],f[2])),c=edges.at(std::minmax(f[2],f[0]));fs.insert(fs.end(),{{f[0],a,c},{a,f[1],b},{c,b,f[2]},{a,b,c}});}m.faces=std::move(fs);for(auto&v:m.vertices){double n=std::sqrt(dot(v,v));v+=(v/n)*(radius-n);}}return m;}
HandMesh cylinder(double radius,double height){HandMesh m;double half=std::abs(height)/2.;for(int i=0;i<32;++i){double theta=i*((2.*std::numbers::pi)/32.);m.vertices.emplace_back(0,0,-half);m.vertices.emplace_back(std::cos(theta)*radius,std::sin(theta)*radius,-half);m.vertices.emplace_back(std::cos(theta)*radius,std::sin(theta)*radius,half);m.vertices.emplace_back(0,0,half);}std::vector<Eigen::Vector3i> one;for(int j=0;j<3;++j)for(auto f:{Eigen::Vector3i(j,4+j,j+1),Eigen::Vector3i(j+1,4+j,5+j)}){V cross=(m.vertices[f[1]]-m.vertices[f[0]]).cross(m.vertices[f[2]]-m.vertices[f[0]]);if(.5*std::sqrt(dot(cross,cross))>1e-8)one.push_back(f);}for(int i=0;i<32;++i)for(auto f:one){for(int j=0;j<3;++j)f[j]=(f[j]+4*i)%128;m.faces.push_back(f);}std::map<std::array<int64_t,3>,int> ids;HandPoints verts;std::vector<int> remap;for(auto&v:m.vertices){std::array<int64_t,3> key;for(int j=0;j<3;++j)key[j]=int64_t(std::nearbyint(v[j]*1e8));auto[it,added]=ids.emplace(key,verts.size());if(added)verts.push_back(v);remap.push_back(it->second);}for(auto&f:m.faces)for(int j=0;j<3;++j)f[j]=remap[f[j]];m.vertices=std::move(verts);return m;}
}
HandMetricsModel prepare_hand_metrics_model(const HandRobotSpec&s,HandMetricsPrecision precision){return prepare_hand_metrics_model(derive_hand_production_geometry(s),precision);}
HandMetricsModel prepare_hand_metrics_model(const HandProductionGeometry&g,HandMetricsPrecision precision){
 HandMetricsModel m;m.precision=precision;m.geometry=g;
 // _eval_data promotes robot buffers only after RobotHand.to(dtype) rounded
 // them. Visual triangle meshes remain double precision.
 if(precision==HandMetricsPrecision::CheckerFloat32){
  for(auto&pad:m.geometry.solver.pads)for(auto&sample:pad.samples){
   sample.point=sample.point.cast<float>().cast<double>().eval();
   sample.normal=sample.normal.cast<float>().cast<double>().eval();
  }
  for(auto&sample:m.geometry.solver.surface)sample.point=sample.point.cast<float>().cast<double>().eval();
 }
 const auto&s=g.spec;m.robot=RobotKinematics::from_urdf(s.urdf.string(),g.solver.joint_names);boost::property_tree::ptree doc;read_xml(s.urdf.string(),doc);std::map<std::string,boost::property_tree::ptree> links;for(auto&[tag,n]:doc.get_child("robot"))if(tag=="link")links[n.get<std::string>("<xmlattr>.name")]=n;
 Eigen::MatrixXd q=Eigen::MatrixXd::Zero(2,m.robot.nv());
 Eigen::VectorXd lo=m.robot.lower_limits(),hi=m.robot.upper_limits();
 if(precision==HandMetricsPrecision::CheckerFloat32){lo=lo.cast<float>().cast<double>().eval();hi=hi.cast<float>().cast<double>().eval();}
 q.row(1).tail(m.robot.nv()-6)=(.3*lo.tail(m.robot.nv()-6)+.7*hi.tail(m.robot.nv()-6)).transpose();auto rest=poses(m,q);
 auto load=[&](const std::string&link){HandMesh all;auto&node=links.at(link);bool visual=false;for(auto&[tag,n]:node)visual|=tag=="visual";for(auto&[tag,n]:node)if(tag==(visual?"visual":"collision")){HandMesh part;auto&geom=n.get_child("geometry");if(auto mn=geom.get_child_optional("mesh")){std::string name=mn->get<std::string>("<xmlattr>.filename");if(name.starts_with("package://")){name=name.substr(10);auto slash=name.find('/');need(slash!=std::string::npos,"bad package URI");name=name.substr(slash+1);}part=read_mesh(s.urdf.parent_path()/name);V scale=xyz(mn->get<std::string>("<xmlattr>.scale","1 1 1"));M S=M::Identity();S.diagonal().head<3>()=scale;apply(part,S);}else if(auto b=geom.get_child_optional("box"))part=box(xyz(b->get<std::string>("<xmlattr>.size")));else if(auto b=geom.get_child_optional("sphere"))part=sphere(b->get<double>("<xmlattr>.radius"));else if(auto b=geom.get_child_optional("cylinder"))part=cylinder(b->get<double>("<xmlattr>.radius"),b->get<double>("<xmlattr>.length"));else throw std::invalid_argument("hand metrics: unsupported visual geometry");apply(part,transform(n));append(all,part);}return all;};
 const std::array<std::string,5> fn{"thumb","index","middle","ring","pinky"};for(auto&pad:g.solver.pads){const auto&link=g.solver.link_names.at(pad.link);std::vector<std::string> comps;for(auto&[owner,parts]:s.components)if(owner==link)comps=parts;if(std::find(comps.begin(),comps.end(),link)==comps.end())comps.insert(comps.begin(),link);std::vector<HandMesh> parts;for(auto&comp:comps){auto part=load(comp);if(part.faces.empty())continue;if(comp!=link){auto rel0=hand_numpy::matmul(geometry_backend::inverse4(matrix(rest,0,link)),matrix(rest,0,comp));auto rel1=hand_numpy::matmul(geometry_backend::inverse4(matrix(rest,1,link)),matrix(rest,1,comp));for(int i=0;i<4;++i)for(int j=0;j<4;++j)need(std::abs(rel0(i,j)-rel1(i,j))<=(precision==HandMetricsPrecision::CheckerFloat32?1e-5:1e-9)+1e-5*std::abs(rel1(i,j)),"pad component not rigidly attached");apply(part,rel0);}parts.push_back(std::move(part));}need(!parts.empty(),"link has no visual or collision geometry "+link);m.pad_components.push_back(std::move(parts));std::string finger="palm";for(int i=0;i<5;++i)for(auto&seg:s.fingers[i].segments)if(seg==link)finger=fn[i];m.pad_finger.push_back(finger);}return m;
}
} // namespace htmr::emr
namespace htmr::emr {
HandClipMetrics evaluate_hand_field_clip(const HandMetricsModel&m,const Eigen::MatrixXd&q,const HandAnchors&a,const HandMetricConvexField&field,const HandMetricsOptions&o){
 need(!field.points.empty(),"field needs at least one cloud");need(field.poses.empty()||field.points.size()==1||field.points.size()==field.poses.size(),"field cloud/pose dimensions");auto out=evaluate_hand_clip(m,q,a,{}, {},o);auto surface=surface_world(m.geometry.solver,poses(m,q));std::vector<std::pair<at::Tensor,at::Tensor>> equations;
 for(auto&pts:field.points){std::vector<double>x,ns,bs;bool finite=true;for(auto&p:pts)for(int j=0;j<3;++j){x.push_back(p[j]);finite&=std::isfinite(p[j]);}if(pts.size()>=4&&finite){FILE*errors=std::tmpfile();need(errors,"Qhull diagnostic stream");qhT ctx;qhT*qh=&ctx;qh_zero(qh,errors);char flags[]="qhull Qt";int status=qh_new_qhull(qh,3,pts.size(),x.data(),False,flags,nullptr,errors);if(!status){facetT*facet;FORALLfacets{for(int j=0;j<3;++j)ns.push_back(facet->normal[j]);bs.push_back(facet->offset);}}qh_freeqhull(qh,!qh_ALL);int n,b;qh_memfreeshort(qh,&n,&b);std::fclose(errors);}auto normals=at::empty({3,int64_t(bs.size())},opts()),offsets=at::empty({int64_t(bs.size())},opts());for(size_t h=0;h<bs.size();++h){offsets.data_ptr<double>()[h]=bs[h];for(int j=0;j<3;++j)normals.data_ptr<double>()[j*bs.size()+h]=ns[h*3+j];}equations.push_back({normals,offsets});}
 std::vector<double> pen(q.rows());for(size_t t=0;t<surface.size();++t){size_t tf=field.poses.empty()?std::min(t,field.points.size()-1):std::min(t,field.poses.size()-1),h=field.points.size()==1?0:tf;auto&[normals,offsets]=equations.at(h);if(offsets.numel()==0||surface[t].empty())continue;M P=field.poses.empty()?M::Identity():field.poses[tf];auto pt=points(surface[t]);auto R=tensor(P.topLeftCorner<3,3>()),origin=at::tensor({P(0,3),P(1,3),P(2,3)},opts());auto loc=at::matmul(pt-origin,R);double best=0;int64_t step=std::max<int64_t>(1,(1<<24)/offsets.numel());for(int64_t i=0;i<loc.size(0);i+=step){auto dist=at::addmm(offsets,loc.slice(0,i,std::min(loc.size(0),i+step)),normals).amax({-1});best=std::max(best,(-dist).clamp_min(0).max().item<double>());}pen[t]=best*1000.;}out.penetration_mm=pen;out.penetration_source=field.kind;return out;
}
}
