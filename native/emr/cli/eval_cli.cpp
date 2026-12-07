#include "emr/io/result.hpp"
#include "umr/array.hpp"
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>

namespace {
struct Stats { std::size_t compared=0, exact=0, nonfinite=0; double sum=0, max=0; };
Stats compare(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b, std::size_t limit) {
  if (a.rows()!=b.rows() || a.cols()!=b.cols()) throw std::invalid_argument("q shape mismatch");
  const std::size_t n=std::min<std::size_t>(a.size(), limit ? limit : a.size()); Stats s;
  for (std::size_t k=0;k<n;++k) { const double x=a.data()[k], y=b.data()[k]; ++s.compared;
    if (std::memcmp(&x,&y,sizeof(double))==0) ++s.exact;
    if (!std::isfinite(x)||!std::isfinite(y)) { ++s.nonfinite; continue; }
    const double e=std::abs(x-y); s.sum+=e; s.max=std::max(s.max,e);
  } return s;
}
const umr::Array& field(const umr::Cache& c, const std::string& name) {
  for (const auto& [n,a] : c) if (n==name) return a;
  throw std::invalid_argument("missing field: "+name);
}
double value(const umr::Array& a, std::size_t i) {
  if (a.dtype=="<f8" || a.dtype=="=f8") { double x; std::memcpy(&x,a.data+i*8,8); return x; }
  if (a.dtype=="<f4" || a.dtype=="=f4") { float x; std::memcpy(&x,a.data+i*4,4); return x; }
  throw std::invalid_argument("q must be float32 or float64");
}
int compare_cache(int argc, char** argv, const char* label) {
  if (argc<4) { std::cerr<<"Usage: htmr-emr-eval dexterous REFERENCE.npz NATIVE.npz [--max-frames N]\n"; return 2; }
  std::size_t max_frames=0; for(int i=4;i<argc;++i) { if(std::string(argv[i])=="--max-frames"&&i+1<argc) max_frames=std::stoull(argv[++i]); else return 2; }
  const auto ca=umr::load_cache(argv[2]); const auto cb=umr::load_cache(argv[3]);
  const auto& a=field(ca,"q"); const auto& b=field(cb,"q");
  if(a.shape!=b.shape||a.shape.empty()) throw std::invalid_argument("q shape mismatch");
  const std::size_t frames=std::min<std::size_t>(a.shape[0],max_frames?max_frames:a.shape[0]), width=a.nbytes/a.itemsize/a.shape[0];
  Stats s; for(std::size_t i=0;i<frames*width;++i){const double x=value(a,i),y=value(b,i);++s.compared; if(std::memcmp(a.data+i*a.itemsize,b.data+i*b.itemsize,std::min(a.itemsize,b.itemsize))==0)++s.exact; if(!std::isfinite(x)||!std::isfinite(y)){++s.nonfinite;continue;}const double e=std::abs(x-y);s.sum+=e;s.max=std::max(s.max,e);}
  const double mean=s.compared?s.sum/s.compared:0; std::cout<<std::setprecision(17)<<"{\"command\":\""<<label<<"\",\"shape\":["<<frames<<","<<width<<"],\"finite\":"<<(s.nonfinite?"false":"true")<<",\"compared\":"<<s.compared<<",\"bit_exact_ratio\":"<<(s.compared?double(s.exact)/s.compared:1)<<",\"mean_abs\":"<<mean<<",\"max_abs\":"<<s.max<<",\"status\":\""<<((!s.nonfinite&&s.max<=1e-5)?"pass":"fail")<<"\"}\n"; return (!s.nonfinite&&s.max<=1e-5)?0:1;
}
}
int main(int argc,char**argv) {
  try {
    if (argc>=2 && std::string(argv[1])=="dexterous") return compare_cache(argc,argv,"eval compare-dexterous");
    if (argc>=2 && std::string(argv[1])=="hoi") return compare_cache(argc,argv,"eval hoi");
    if (argc<4) { std::cerr<<"Usage: htmr-emr-eval locomotion REFERENCE.npz NATIVE.npz [--max-frames N]\n"; return 2; }
    std::size_t max_frames=0;
    for(int i=4;i<argc;++i) { if(std::string(argv[i])=="--max-frames" && i+1<argc) max_frames=std::stoull(argv[++i]); else { std::cerr<<"unknown option: "<<argv[i]<<'\n'; return 2; } }
    auto ref=htmr::emr::LocomotionResult::load(argv[2]); auto got=htmr::emr::LocomotionResult::load(argv[3]);
    if (max_frames && ref.q.rows()!=0 && got.q.rows()!=0) { const auto frames=std::min<std::size_t>({max_frames,(std::size_t)ref.q.rows(),(std::size_t)got.q.rows()}); ref.q=ref.q.topRows(frames); got.q=got.q.topRows(frames); }
    auto s=compare(ref.q,got.q,0); const double mean=s.compared? s.sum/s.compared:0;
    std::cout<<std::setprecision(17)<<"{\"command\":\"eval locomotion\",\"shape\":["<<ref.q.rows()<<","<<ref.q.cols()<<"],\"dtype\":\"float64\",\"finite\":"<<(s.nonfinite==0?"true":"false")<<",\"compared\":"<<s.compared<<",\"exact\":"<<s.exact<<",\"bit_exact_ratio\":"<<(s.compared?double(s.exact)/s.compared:1)<<",\"mean_abs\":"<<mean<<",\"max_abs\":"<<s.max<<",\"status\":\""<<((s.nonfinite==0&&s.max<=1e-5)?"pass":"fail")<<"\"}\n";
    return (s.nonfinite==0 && s.max<=1e-5)?0:1;
  } catch(const std::exception& e) { std::cerr<<"htmr-emr-eval: "<<e.what()<<'\n'; return 1; }
}
