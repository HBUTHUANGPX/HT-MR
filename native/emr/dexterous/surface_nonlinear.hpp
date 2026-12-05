#pragma once
#include "htmr/emr/math.hpp"
#include <algorithm>
#include <cmath>
#include <bit>
#include <cstdint>
#include <limits>
namespace htmr::emr::surface_detail {
// OpenXLA CPU log1p rational lowering, reconstructed from the pinned original
// optimized IR. Coefficient bit patterns and FMA grouping are significant.
inline double log1p_nonnegative(double x){
 auto c=[](uint64_t bits){return std::bit_cast<double>(bits);};
 if(x>=c(0x3FDA827999FCEF32))return std::log(1.+x);
 double den=1.;for(uint64_t bits:{0x402E20359E903E37ULL,0x4054C30B52213498ULL,0x406BB86590FCFB56ULL,0x407351945DC908A5ULL,0x406B0DB13E48E066ULL,0x404E0F304466448EULL})den=std::fma(den,x,c(bits));
 double num=c(0x3F07BC0962B395CA);for(uint64_t bits:{0x3FDFE818A0FE1A83ULL,0x401A509F46F4FA53ULL,0x403DE9738B8CB9C9ULL,0x404E798EB86C3351ULL,0x404C8E7597479A10ULL,0x40340A202D99830AULL})num=std::fma(num,x,c(bits));
 double x2=x*x;return x+std::fma(-.5,x2,(x*x2)*(num/den));
}
inline double softplus(double x){return std::max(x,0.)+log1p_nonnegative(xla_exp(-std::abs(x)));}
inline double sigmoid(double x){double out=1./(1.+xla_exp(-x));
 // Match the original CPU result underflow locally; do not change MXCSR or
 // process-wide floating-point/thread settings.
 return out<std::numeric_limits<double>::min()?0.:out;}
}
