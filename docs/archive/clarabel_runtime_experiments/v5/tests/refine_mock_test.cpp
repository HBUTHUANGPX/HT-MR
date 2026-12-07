#include "refine_api.h"
#include "qdldl_callback.h"
#include <vector>
#include <bit>
#include <cmath>
#include <limits>
#include <algorithm>
#include <stdexcept>
#include <iostream>
#include <future>
#include <barrier>
#include <cstdlib>
using V=std::vector<double>;using W=std::vector<uint64_t>;
// Independent host transcription of the upstream Rust methods; not a call into
// kernel helpers. Whole-solver Rust shadow is the required stronger oracle.
double norm(const V &a){double r=0.;for(auto x:a){if(std::isnan(x))return std::numeric_limits<double>::quiet_NaN();r=std::max(r,std::abs(x));}return r;}
V solve_cpu(const UmrRefineJob &j,const V &b){V t(j.n),x(j.n);for(size_t i=0;i<j.n;++i)t[i]=b[j.perm[i]];
 for(size_t i=0;i<j.n;++i){const double xi=t[i];for(size_t k=j.lp[i];k<j.lp[i+1];++k)t[j.li[k]]-=j.lx[k]*xi;}
 for(size_t i=j.n;i-->0;){double sum=0.;for(size_t k=j.lp[i];k<j.lp[i+1];++k)sum+=j.lx[k]*t[j.li[k]];t[i]=t[i]*j.dinv[i]-sum;}
 for(size_t i=0;i<j.n;++i)x[j.perm[i]]=t[i];return x;}
void residual_cpu(const UmrRefineJob &j,const V &x,V &e){e.assign(j.rhs,j.rhs+j.n);
 for(size_t col=0;col<j.n;++col){const double xj=x[col];for(size_t k=j.kp[col];k<j.kp[col+1];++k){size_t row=j.ki[k];double a=-j.kx[k];e[row]+=a*xj;if(row!=col)e[col]+=a*x[row];}}}
W oracle(const UmrRefineJob &j){V b(j.rhs,j.rhs+j.n),e(j.initial_e,j.initial_e+j.n),dx(j.initial_dx,j.initial_dx+j.n),x=solve_cpu(j,b);W trace;bool success=true;size_t swaps=0;
 auto append=[&](W &out,const V &v){for(auto a:v)out.push_back(std::bit_cast<uint64_t>(a));};
 auto record=[&](uint64_t ev,double err,double ratio){if(!j.trace)return;trace.insert(trace.end(),{ev,std::bit_cast<uint64_t>(err),std::bit_cast<uint64_t>(ratio)});append(trace,x);append(trace,e);append(trace,dx);};record(0,0.,0.);
 if(!j.enabled){success=std::all_of(x.begin(),x.end(),[](double a){return std::isfinite(a);});}
 else {double nb=norm(b);residual_cpu(j,x,e);double ne=norm(e);record(1,ne,nb);
 if(!std::isfinite(ne))success=false;
 else for(size_t it=0;it<j.maxiter;++it){if(ne<=j.abstol+j.reltol*nb){record(2,ne,0.);break;}
 double last=ne;dx=solve_cpu(j,e);for(size_t k=0;k<j.n;++k)dx[k]=1.*x[k]+1.*dx[k];residual_cpu(j,dx,e);ne=norm(e);
 if(!std::isfinite(ne)){success=false;record(3,ne,0.);break;}
 double ratio=last/ne;if(ratio<j.stopratio){if(ratio>1.){x.swap(dx);++swaps;}record(ratio>1.?4:5,ne,ratio);break;}
 x.swap(dx);++swaps;record(6,ne,ratio);}}
 W out{uint64_t(success),trace.size()/(3+3*j.n),swaps%2};append(out,x);append(out,e);append(out,dx);out.insert(out.end(),trace.begin(),trace.end());return out;}
int main(int argc,char **argv){const char *cubin=argc>1?argv[1]:"mock.cubin";auto *ctx=umr_gpu_qdldl_batch_create(cubin);if(!ctx)throw std::runtime_error("context");
 size_t lp[]{0,0,0},perm[]{1,0},kp[]{0,1,3},ki[]{0,0,1};double rhs[]{1.,-2.},e[]{8.,-0.},dx[]{11.,12.};
 std::vector<V> factors{{.9,.9},{.5,.5},{-1.,-1.},{1.,1.},{.9,.9},{.9,.9},{1.,1.},{1.,1.}};
 std::vector<V> matrices{{1.,0.,1.},{1.,0.,1.},{1.,0.,1.},{0.,0.,0.},{1.,.1,1.},{1.,0.,1.},{std::numeric_limits<double>::infinity(),0.,1.},{1.,0.,1.}};
 std::vector<UmrRefineJob> jobs;std::vector<W> outputs(8),expected;
 for(size_t i=0;i<8;++i){outputs[i].resize(3+6+13*9);
 UmrRefineJob j{2,lp,nullptr,nullptr,perm,factors[i].data(),kp,ki,matrices[i].data(),rhs,e,dx,i+1,0.,0.,5.,i==4?size_t(0):size_t(10),i!=5,1,outputs[i].data(),outputs[i].size()};
 expected.push_back(oracle(j));jobs.push_back(j);}
 for(int repeat=0;repeat<2;++repeat){if(umr_gpu_refine_batch_v4(ctx,jobs.data(),jobs.size()))throw std::runtime_error("submission");
 for(size_t i=0;i<jobs.size();++i)for(size_t k=0;k<expected[i].size();++k)if(outputs[i][k]!=expected[i][k]){
 std::cerr<<"job="<<i<<" word="<<k<<" expected="<<std::hex<<expected[i][k]<<" actual="<<outputs[i][k]<<'\n';throw std::runtime_error("bit mismatch");}}

 // Exercise cross-warp columns, the shared-memory limit, and explicit rejection.
 for(size_t n: {size_t(3),size_t(129),size_t(512)}) {
  std::vector<size_t> p(n+1),rows,permutation(n),kptr(n+1),krows(n);
  V values,diag(n),b(n),initial_e(n),initial_dx(n),kvalues(n,1.);
  for(size_t col=0;col<n;++col) {
   p[col]=rows.size();
   for(size_t row=col+1;row<n;++row) if(n==129 || row==col+1 || row+1==n) {
    rows.push_back(row);values.push_back((double((row+col)%7)-3.)*.001);
   }
   permutation[col]=n-1-col;kptr[col]=col;krows[col]=col;
   diag[col]=0.8+double(col%7)*.01;b[col]=double(col%11)-5.;
   initial_e[col]=double(col%3);initial_dx[col]=-double(col%5);
  }
  p[n]=rows.size();kptr[n]=n;
  W out(3+3*n+4*(3+3*n));
  UmrRefineJob j{n,p.data(),rows.data(),values.data(),permutation.data(),diag.data(),
   kptr.data(),krows.data(),kvalues.data(),b.data(),initial_e.data(),initial_dx.data(),
   100+n,0.,0.,5.,1,1,1,out.data(),out.size()};
  auto expect=oracle(j);
  if(umr_gpu_refine_batch_v4(ctx,&j,1)||!std::equal(expect.begin(),expect.end(),out.begin()))
   throw std::runtime_error("cross-warp/limit mismatch");
 }
 auto reject=[&](UmrRefineJob j){auto *bad=umr_gpu_qdldl_batch_create(cubin);
  if(!umr_gpu_refine_batch_v4(bad,&j,1))throw std::runtime_error("unsupported accepted");
  umr_gpu_qdldl_batch_destroy(bad);};
 auto bad=jobs[0];bad.n=513;reject(bad);
 size_t badperm[]{0,0};bad=jobs[0];bad.perm=badperm;reject(bad);
 size_t badlp[]{0,1,1},badli[]{0};double badlx[]{.1};
 bad=jobs[0];bad.lp=badlp;bad.li=badli;bad.lx=badlx;reject(bad);
 umr_gpu_qdldl_batch_destroy(ctx);
 setenv("UMR_GPU_REFINE_CUBIN",cubin,1);
 if(umr_refine_initialize_v4())throw std::runtime_error("initializer");
 UmrRefineStatsV4 before{},after{};
 if(umr_refine_get_stats_v4(&before,sizeof(before))||before.abi_version!=4)throw std::runtime_error("counter ABI");
 if(!umr_refine_get_stats_v4(&before,sizeof(before)-1))throw std::runtime_error("bad ABI size accepted");
 std::barrier start(8);std::vector<std::future<void>> futures;
 for(size_t i=0;i<8;++i)futures.push_back(std::async(std::launch::async,[&,i]{start.arrive_and_wait();
   if(umr_refine_call_v4(&jobs[i]))throw std::runtime_error("coordinator");
   if(!std::equal(expected[i].begin(),expected[i].end(),outputs[i].begin()))throw std::runtime_error("coordinator result");}));
 for(auto &f:futures)f.get();
 if(umr_refine_get_stats_v4(&after,sizeof(after))||after.requests-before.requests!=8||after.shadow_requests-before.shadow_requests!=8||after.replace_requests)throw std::runtime_error("per-wave counters");
 before=after;futures.clear();
 for(size_t i=0;i<8;++i)futures.push_back(std::async(std::launch::async,[&,i]{start.arrive_and_wait();if(umr_refine_call_v4(&jobs[i]))throw std::runtime_error("second wave");}));
 for(auto &f:futures)f.get();
 if(umr_refine_get_stats_v4(&after,sizeof(after))||after.requests-before.requests!=8||after.shadow_requests-before.shadow_requests!=8||after.cache_hits-before.cache_hits<8)throw std::runtime_error("second-wave cache counters");
 auto invalid=jobs[0];invalid.n=0;
 if(!umr_refine_call_v4(&invalid))throw std::runtime_error("invalid request accepted");
 if(!umr_refine_call_v4(&jobs[0]))throw std::runtime_error("failed coordinator silently recovered");
 std::cout<<"8 fused refinement cases, trace/state bits exact over two batches\n";
}
