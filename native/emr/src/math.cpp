#include "htmr/emr/math.hpp"
#if defined(__aarch64__)
#include <arm_neon.h>
#elif defined(__SSE2__)
#include <emmintrin.h>
#endif
#include <sleef.h>
namespace htmr::emr {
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
