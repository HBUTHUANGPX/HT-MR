#include "reference_comparison.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using htmr::emr::hoi::test::Comparison;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main(){try{
  Comparison s;
  check(s.observe(1.,1.),"equal doubles rejected");
  check(!s.observe(-0.,0.),"signed zero must differ bytewise");
  check(!s.observe(std::nextafter(1.,2.),1.),"one ULP must differ bytewise");
  check(s.compared==3 && s.differing_values==2 && s.differing_bytes==2,"byte/value counts incorrect");
  check(s.max_abs==std::numeric_limits<double>::epsilon(),"maximum absolute error incorrect");
  check(s.nonfinite==0,"finite comparison mislabeled");
  s.observe(std::numeric_limits<double>::infinity(),0.);
  check(s.nonfinite==1 && std::isinf(s.max_abs),"nonfinite output not rejected");
  Comparison distances;
  const double inf=std::numeric_limits<double>::infinity();
  check(distances.observe(inf,inf,true) && distances.nonfinite==0 && distances.max_abs==0,"matching distance sentinel rejected");
  check(!distances.observe(-inf,inf,true) && distances.nonfinite==1,"wrong infinity sentinel accepted");
  const double nan=std::numeric_limits<double>::quiet_NaN();
  distances.observe(nan,nan,true);
  check(distances.nonfinite==2,"NaN accepted as distance sentinel");
  std::cout<<"HOI exact comparator signed-zero, ULP and count checks passed\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
