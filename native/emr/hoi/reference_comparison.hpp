#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <limits>
namespace htmr::emr::hoi::test {
struct Comparison {
  std::size_t compared=0,differing_values=0,differing_bytes=0,nonfinite=0;
  double max_abs=0;
  bool observe(double actual,double expected,bool allow_matching_infinity=false){
    static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
    const auto a=std::bit_cast<std::array<unsigned char,8>>(actual);
    const auto e=std::bit_cast<std::array<unsigned char,8>>(expected);
    std::size_t bytes=0;
    for(std::size_t i=0;i<a.size();++i)bytes+=a[i]!=e[i];
    ++compared;differing_values+=bytes!=0;differing_bytes+=bytes;
    if(allow_matching_infinity && std::isinf(actual) && bytes==0)return true;
    if(!std::isfinite(actual) || !std::isfinite(expected)){
      ++nonfinite;max_abs=std::numeric_limits<double>::infinity();
    }else max_abs=std::max(max_abs,std::abs(actual-expected));
    return bytes==0;
  }
};
}
