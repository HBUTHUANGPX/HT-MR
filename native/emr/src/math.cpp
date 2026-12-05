#include "htmr/emr/math.hpp"
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#if defined(__aarch64__)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif
#include <sleef.h>
namespace htmr::emr {
// Scalar port of OpenXLA's xla/codegen/intrinsic/exp.cc (Apache-2.0), revision
// 3cc8846c10052cc1c32c4db87866eac4e4cdbccd. Explicit FMA follows its emitted
// Linux x86-64 instructions; four exact power-of-two factors follow ldexp.cc.
double xla_exp(double x){
 if(std::isnan(x))return x+x;
 if(x < -708.3964185322641)return 0.;
 if(x > 709.782712893384)return std::numeric_limits<double>::infinity();
 const double n=std::floor(std::fma(x,1.4426950408889634073599,.5));
 double g=std::fma(-n,.693145751953125,x);
 g=std::fma(-n,1.42860682030941723212e-6,g);
 const double g2=g*g;
 double p=std::fma(1.26177193074810590878e-4,g2,3.02994407707441961300e-2);
 p=std::fma(p,g2,9.99999999999999999910e-1)*g;
 double q=std::fma(3.00198505138664455042e-6,g2,2.52448340349684104192e-3);
 q=std::fma(q,g2,2.27265548208155028766e-1);q=std::fma(q,g2,2.00000000000000000009e0);
 const double approx=std::fma(2.,p/(q-p),1.);
 const int exponent=static_cast<int>(n),quarter=exponent>>2;
 auto pow2=[](int k){return std::bit_cast<double>(static_cast<std::uint64_t>(k+1023)<<52);};
 const double scale=pow2(quarter);return ((approx*scale)*scale)*scale*pow2(exponent-3*quarter);
}
double sleef_sin(double x) {
#if defined(__aarch64__)
 return vgetq_lane_f64(Sleef_sind2_u10(vdupq_n_f64(x)),0);
#elif defined(__SSE2__)
 return _mm_cvtsd_f64(Sleef_sind2_u10(_mm_set1_pd(x)));
#else
 return Sleef_sin_u10(x);
#endif
}
double sleef_cos(double x) {
#if defined(__aarch64__)
 return vgetq_lane_f64(Sleef_cosd2_u10(vdupq_n_f64(x)),0);
#elif defined(__SSE2__)
 return _mm_cvtsd_f64(Sleef_cosd2_u10(_mm_set1_pd(x)));
#else
 return Sleef_cos_u10(x);
#endif
}
}
