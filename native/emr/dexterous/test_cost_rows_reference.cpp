#include "cost_rows.hpp"
#include "cost_rows_fixture.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace htmr::emr;
using Vec=Eigen::VectorXd;
using Mat=Eigen::MatrixXd;
namespace {
using namespace htmr::emr::cost_rows_test;
ArithmeticProfile profile=ArithmeticProfile::Legacy;
struct Errors {double abs=0,scaled=0;size_t count=0,mismatches=0;bool byte_exact=false;};
void compare(const Mat& a,const Mat& b,double atol,double rtol,const std::string& name,Errors& e) {
  check(a.rows()==b.rows()&&a.cols()==b.cols(),name+" shape");
  const auto before=e.mismatches;
  for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j){
    double err=std::abs(a(i,j)-b(i,j)),den=std::max(1.,std::abs(b(i,j)));
    e.abs=std::max(e.abs,err);e.scaled=std::max(e.scaled,err/den);++e.count;
    if(e.byte_exact) {
      const auto got=std::bit_cast<std::uint64_t>(a(i,j)),want=std::bit_cast<std::uint64_t>(b(i,j));
      if(got!=want){
        if(e.mismatches==before || std::getenv("HTMR_COST_ROWS_DIAGNOSTICS")) std::cerr<<name<<" byte mismatch ["<<i<<","<<j<<"] got=0x"<<std::hex<<got<<" expected=0x"<<want<<std::dec<<'\n';
        ++e.mismatches;
      }
      continue;
    }
    if(!std::isfinite(a(i,j))||err>atol+rtol*std::abs(b(i,j)))
      throw std::runtime_error(name+" ["+std::to_string(i)+","+std::to_string(j)+"] got "+std::to_string(a(i,j))+" expected "+std::to_string(b(i,j))+" error "+std::to_string(err));
  }
  if(e.byte_exact && e.mismatches!=before) std::cerr<<name<<" mismatched_doubles="<<(e.mismatches-before)<<" / "<<a.size()<<'\n';
}
Eigen::Matrix3d rotation(const Eigen::Vector3d& w){
  double t=w.norm();return t==0?Eigen::Matrix3d::Identity():Eigen::AngleAxisd(t,w/t).toRotationMatrix();
}
// A local pose curve whose derivative is the supplied world spatial Jacobian.
// Contact sample and normal follow the SOURCE's frozen-aim sliding model, not
// re-selection or finite differences of the piecewise-constant discrete sample.
DexterousRowInput perturb(const DexterousRowInput& a,int col,double h) {
  auto b=a;Vec v=Vec::Zero(a.x.size()-1);v[col]=h;
  for(size_t i=0;i<a.links.size();++i){const auto& l=a.links[i];auto& n=b.links[i];
    const Eigen::Matrix3d dr=rotation(l.angular*v);
    n.rotation=dr*l.rotation;n.position=l.origin+l.linear*v+dr*(l.position-l.origin);
  }
  b.x.head<3>()+=v.head<3>();b.x.tail(v.size()-6)+=v.tail(v.size()-6);
  const Eigen::Quaterniond q(a.x[3],a.x[4],a.x[5],a.x[6]);
  const Eigen::Quaterniond out=q*Eigen::Quaterniond(rotation(v.segment<3>(3)));
  b.x.segment<4>(3)<<out.w(),out.x(),out.y(),out.z();
  for(size_t i=0;i<a.pads.size();++i){const auto& p=a.pads[i];auto& n=b.pads[i];const auto& l=a.links[p.link];const auto& nl=b.links[p.link];
    const Eigen::Vector3d da=(nl.rotation.transpose()*(p.anchor-nl.position)-l.rotation.transpose()*(p.anchor-l.position))/(1+p.alpha);
    const Eigen::Vector3d ds=da-p.normal*p.normal.dot(da);
    n.point=p.point+ds;n.normal=(p.normal+p.shape*ds).normalized();
  }
  return b;
}
void finite_difference(const Case& a,Errors& e) {
  const auto& x=a.in;const auto base=dexterous_cost_rows(x,a.cfg,a.margin,profile);
  for(int j=0;j<x.x.size()-1;++j){
    constexpr double h=1e-7;
    const auto p=dexterous_cost_rows(perturb(x,j,h),a.cfg,a.margin,profile);
    const auto n=dexterous_cost_rows(perturb(x,j,-h),a.cfg,a.margin,profile);
    compare((p.main-n.main)/(2*h),base.main_jacobian.col(j),2e-5,5e-7,"finite difference main",e);
    compare((p.object-n.object)/(2*h),base.object_jacobian.col(j),2e-5,5e-7,"finite difference object",e);
    compare((p.hard-n.hard)/(2*h),base.hard_jacobian.col(j),2e-5,5e-7,"finite difference hard",e);
  }
}
}
int main(int argc,char** argv){try{
  check(argc>=2,"usage: cost-rows-reference fixture [--byte-exact] [--eager-reference]");
  bool exact=false;
  for(int i=2;i<argc;++i) {
    if(std::string(argv[i])=="--byte-exact")exact=true;
    else if(std::string(argv[i])=="--eager-reference")profile=ArithmeticProfile::EagerReference;
    else throw std::runtime_error("unknown reference option");
  }
  std::cout<<"arithmetic profile: "<<(profile==ArithmeticProfile::Legacy?"Legacy (production default)":"EagerReference (strict parity OPEN)")<<'\n';std::ifstream f(argv[1]);check(bool(f),"fixture open");
  int magic,n;read(f,magic);read(f,n);check(magic==670041&&n==12,"fixture version/count");
  Errors ref,fd,regression;regression.byte_exact=true;ref.byte_exact=exact;int fd_cases=0;
  for(int i=0;i<n;++i){auto a=load(f);auto o=dexterous_cost_rows(a.in,a.cfg,a.margin,profile);
    // These independently frozen blocks exercise the repaired fused normal,
    // dot contractions in the explicit eager profile, even when
    // the full reference executable is run in numerical/finite-difference mode.
    const int F=static_cast<int>(a.in.pads.size());
    if(profile==ArithmeticProfile::EagerReference) compare(o.main.segment(3*F,3*F).eval(),a.expected.main.segment(3*F,3*F).eval(),0,0,
            "cone regression "+std::to_string(i),regression);
    int block=0;
    const char* names[]={"main","object","hard","main_jacobian","object_jacobian","hard_jacobian"};
    for(auto pair:{std::pair<const Mat, const Mat>{o.main,a.expected.main},{o.object,a.expected.object},{o.hard,a.expected.hard},
                  {o.main_jacobian,a.expected.main_jacobian},{o.object_jacobian,a.expected.object_jacobian},{o.hard_jacobian,a.expected.hard_jacobian}})
      compare(pair.first,pair.second,2e-10,3e-13,"fixture "+std::to_string(i)+" "+names[block++],ref);
    const auto c=dexterous_card_costs(a.in,a.cfg,a.depths,profile);Vec costs(10);
    costs<<c.reach,c.cone,c.anti_slip,c.style_tip,c.style_normal,c.style_bone,c.smooth,c.collision_self,c.collision_object,c.total();
    compare(costs,a.cost,2e-10,3e-13,"CARD costs "+std::to_string(i),ref);
    if(a.fd&&!ref.byte_exact){finite_difference(a,fd);++fd_cases;}
  }
  std::string trailing;check(!(f>>trailing),"unexpected fixture trailing data");
  std::cout<<n<<" reference cases, "<<ref.count<<" values; max abs="<<ref.abs<<", scaled="<<ref.scaled<<'\n';
  std::cout<<fd_cases<<" finite difference cases, "<<fd.count<<" derivatives; max abs="<<fd.abs<<", scaled="<<fd.scaled<<'\n';
  std::cout<<"focused byte regressions: "<<regression.mismatches<<" / "<<regression.count<<'\n';
  if(ref.byte_exact) {
    std::cout<<"byte-exact mode: mismatched_doubles="<<ref.mismatches<<" / "<<ref.count<<'\n';
    return (ref.mismatches||regression.mismatches)?1:0;
  }
  return regression.mismatches?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
