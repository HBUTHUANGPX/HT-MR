#include <bit>
#include "surface_polish.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
#include <iostream>
#include <map>
using namespace htmr::emr;
struct Reader{std::ifstream f;Reader(const char*p):f(p,std::ios::binary){}template<class T>T get(){T v;f.read((char*)&v,sizeof(v));if(!f)throw std::runtime_error("surface fixture truncated");return v;}int u(){return get<uint32_t>();}double d(){return get<double>();}std::string text(int n){std::string s(n,'\0');f.read(s.data(),n);return s;}std::string text(){return text(u());}Eigen::MatrixXd mat(int a,int b){Eigen::MatrixXd m(a,b);for(int i=0;i<a;++i)for(int j=0;j<b;++j)m(i,j)=d();return m;}};
int main(int argc,char**argv){try{if(argc!=4&&argc!=5)throw std::runtime_error("usage: surface-test fixture geometry urdf [--byte-exact]");bool exact=argc==5&&std::string(argv[4])=="--byte-exact";if(argc==5&&!exact)throw std::runtime_error("unknown surface test option");surface_test::NumericEvidence bits;Reader r(argv[1]);std::ifstream gf(argv[2]);auto m=DexterousHandModel::load(gf,argv[3]);if(r.text(8)!="HTSP0001")throw std::runtime_error("surface magic");int C=r.u(),nv=r.u(),F=r.u();size_t failures=0,values=0;std::map<std::string,double> errors;std::map<double,int> step_counts;
auto compare=[&](const std::string&name,const auto&a,const auto&b,double atol,double rtol=0.){if(a.rows()!=b.rows()||a.cols()!=b.cols())throw std::runtime_error("comparison shape "+name);double worst=0;size_t bad=0;for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j){bits.add(name,a(i,j),b(i,j));double e=std::abs(a(i,j)-b(i,j));worst=std::max(worst,e);++values;if(!std::isfinite(e)||e>atol+rtol*std::abs(b(i,j)))++bad;}errors[name]=std::max(errors[name],worst);if(bad)std::cerr<<name<<" failures="<<bad<<" max="<<worst<<'\n';failures+=bad;};
for(int c=0;c<C;++c){auto name=r.text();int T=r.u();HandSurfaceSettings s;for(int*p:{&s.surface_iters,&s.surface_k,&s.surface_passes,&s.surface_sg_window,&s.surface_nonzero_size})*p=r.u();for(double*p:{&s.surface_tol_mm,&s.surface_w_pen,&s.surface_w_gap,&s.surface_wt,&s.surface_wt_bodies,&s.surface_wr,&s.surface_wj,&s.surface_reach_mm,&s.surface_w_self,&s.surface_skip_far_mm,&s.surface_sample_frac,&s.surface_info_lambda,&s.anchor_max_depth_mm})*p=r.d();s.surface_monotone=r.u();s.articulated=r.u();s.surface_smooth=r.text();s.surface_smooth_bodies=r.text();HandSurfaceGridOptions go;go.spacing=r.d();go.margin=r.d();go.surface_samples=r.u();go.ray_retry_seed=0;
std::vector<HandObjectBody>bodies(r.u());for(auto&b:bodies){b.mesh.vertices.resize(r.u());for(auto&v:b.mesh.vertices)for(int j=0;j<3;++j)v[j]=r.d();b.mesh.faces.resize(r.u());for(auto&f:b.mesh.faces)for(int j=0;j<3;++j)f[j]=r.get<int32_t>();b.poses.resize(T);for(auto&p:b.poses)p=r.mat(4,4);}
auto q=r.mat(T,nv);HandPreparedClip prepared;prepared.inputs.resize(T);for(auto&in:prepared.inputs){in.frame.targets.pads.resize(F);in.frame.psi.resize(F);}for(auto&in:prepared.inputs)for(auto&p:in.frame.targets.pads)p.active=r.d();for(auto&in:prepared.inputs)for(auto&p:in.frame.targets.pads)for(int j=0;j<3;++j)p.anchor[j]=r.d();for(auto&in:prepared.inputs)for(auto&p:in.frame.targets.pads)p.alpha=r.d();for(auto&in:prepared.inputs)for(auto&p:in.frame.psi)for(int j=0;j<3;++j)p[j]=r.d();for(auto&in:prepared.inputs)for(auto&p:in.frame.targets.pads)p.rho=r.d();
auto lb=r.mat(T,1);std::vector<int>selected(r.u());for(int&v:selected)v=r.get<int32_t>();std::vector<HandSurfacePass>expected(r.u());for(auto&p:expected){p.q=r.mat(T,nv);p.delta=r.mat(T,nv);for(int t=0;t<T;++t)p.hessians.push_back(r.mat(nv,nv));for(int t=0;t<T;++t)p.polished.push_back(r.get<uint8_t>());p.depth_before=Eigen::VectorXd::Zero(T);p.depth_after=Eigen::VectorXd::Zero(T);for(int t:selected)p.depth_before[t]=r.d();for(int t:selected)p.depth_after[t]=r.d();}auto final=r.mat(T,nv);
PreparedHumanHand human;human.frames.resize(T);HandAnchors anchors(T);auto out=polish_hand_surface(m,human,prepared,anchors,bodies,q,s,go);auto scene=prepare_hand_surface_scene(bodies,T,go);compare("far",hand_surface_far_bound(m,scene,q),lb,1e-9);if(out.selected_frames!=selected)++failures;if(out.passes.size()!=expected.size())throw std::runtime_error("passes");for(size_t i=0;i<expected.size();++i){const auto&a=out.passes[i];for(int t=0;t<T;++t)if(a.polished[t])for(int k=0;k<a.step_scale.cols();++k)++step_counts[a.step_scale(t,k)];const auto&b=expected[i];compare("raw-q",a.q,b.q,1e-8);compare("delta",a.delta,b.delta,1e-8);compare("depth-before",a.depth_before,b.depth_before,1e-7);compare("depth-after",a.depth_after,b.depth_after,1e-7);if(a.polished!=b.polished)++failures;for(int t=0;t<T;++t)compare("H",a.hessians[t],b.hessians[t],1e-5,1e-9);}compare("final-q",out.q,final,1e-8);if(c==0){
 auto disabled=s;disabled.surface_iters=0;auto unchanged=polish_hand_surface(m,human,prepared,anchors,bodies,q,disabled,go);compare("disabled",unchanged.q,q,0);if(!unchanged.passes.empty())++failures;
 auto empty=polish_hand_surface_pass(m,prepared.inputs,scene,q,s,std::vector<int>{});compare("empty-selection",empty.q,q,0);if(empty.delta.norm()!=0)++failures;
 auto farq=q;farq.col(0).array()+=10;auto far_settings=s;far_settings.surface_skip_far_mm=5;far_settings.surface_smooth="info";auto allfar=polish_hand_surface(m,human,prepared,anchors,bodies,farq,far_settings,go);compare("all-far",allfar.q,farq,0);if(!allfar.selected_frames.empty()||allfar.stats.skipped_far_frac!=1)++failures;
 // No solve is selected: isolate the per-pass output boundary from QP arithmetic.
 auto limitq=farq;const auto lower=m.robot().lower_limits(),upper=m.robot().upper_limits();
 for(int t=0;t<T;++t)for(int j=0;j<upper.size();++j)limitq(t,6+j)=t%2?lower[j]-1.:upper[j]+1.;
 auto default_limits=polish_hand_surface(m,human,prepared,anchors,bodies,limitq,far_settings,go);
 auto production_settings=far_settings;production_settings.float32_limits=true;
 auto production_limits=polish_hand_surface(m,human,prepared,anchors,bodies,limitq,production_settings,go);
 if(!default_limits.selected_frames.empty()||!production_limits.selected_frames.empty())throw std::runtime_error("limit boundary unexpectedly selected solver frames");
 for(int t=0;t<T;++t)for(int j=0;j<upper.size();++j){
  const double expected=t%2?lower[j]:upper[j],rounded=double(float(expected));
  if(std::bit_cast<uint64_t>(default_limits.q(t,6+j))!=std::bit_cast<uint64_t>(expected)||
     std::bit_cast<uint64_t>(production_limits.q(t,6+j))!=std::bit_cast<uint64_t>(rounded))
   throw std::runtime_error("surface output joint-limit profile is not byte exact");
 }
 auto invalid=go;invalid.spacing=0;bool threw=false;try{prepare_hand_surface_scene(bodies,T,invalid);}catch(const std::invalid_argument&){threw=true;}if(!threw)++failures;
 }
std::cout<<name<<" frames="<<T<<" selected="<<selected.size()<<" passes="<<expected.size()<<" cumulative_failures="<<failures<<std::endl;
}
for(auto&[k,v]:step_counts)std::cout<<"accepted_scale="<<k<<" count="<<v<<'\n';
for(auto&[k,v]:errors)std::cout<<k<<" max_abs="<<v<<'\n';std::cout<<"values="<<values<<" failures="<<failures<<'\n';bits.print();return failures||(exact&&bits.mismatches())?1:0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
