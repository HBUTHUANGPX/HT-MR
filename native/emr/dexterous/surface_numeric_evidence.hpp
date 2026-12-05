#pragma once
// Test-only bit diagnostics. Never substitutes for the existing tolerance gate.
#include <bit>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
namespace htmr::emr::surface_test {
struct NumericEvidence {
  struct Entry { uint64_t count=0, different=0, signed_zero=0, max_ulp=0; double max_abs=0; };
  std::map<std::string,Entry> entries;
  static uint64_t ordered(double x) { auto u=std::bit_cast<uint64_t>(x); return u>>63 ? ~u : u|(uint64_t(1)<<63); }
  void add(const std::string& name,double actual,double expected) {
    auto& e=entries[name];++e.count;
    if(std::bit_cast<uint64_t>(actual)==std::bit_cast<uint64_t>(expected))return;
    ++e.different;if(actual==0&&expected==0)++e.signed_zero;
    if(std::isfinite(actual)&&std::isfinite(expected)) {
      auto a=ordered(actual),b=ordered(expected);e.max_ulp=std::max(e.max_ulp,a>b?a-b:b-a);
      e.max_abs=std::max(e.max_abs,std::abs(actual-expected));
    } else e.max_abs=INFINITY;
  }
  uint64_t mismatches()const {uint64_t n=0;for(const auto&[k,e]:entries)n+=e.different;return n;}
  void print()const {for(const auto&[k,e]:entries)std::cout<<std::setprecision(17)
    <<"bits "<<k<<" values="<<e.count<<" mismatches="<<e.different
    <<" signed_zero="<<e.signed_zero<<" max_ulp="<<e.max_ulp<<" max_abs="<<e.max_abs<<'\n';}
};
}
