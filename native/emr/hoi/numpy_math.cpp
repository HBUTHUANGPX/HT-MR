#include "numpy_math.hpp"
#include <algorithm>
#include <cmath>
#if HTMR_HOI_SVML
#include <immintrin.h>
extern "C" __m512d htmr_hoi_svml_exp8_ha(__m512d);
extern "C" __m512d htmr_hoi_svml_acos8_ha(__m512d);
#endif
namespace htmr::emr::hoi {
bool numpy_exp_uses_svml(){
#if HTMR_HOI_SVML
 return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") && __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512vl");
#else
 return false;
#endif
}
#if HTMR_HOI_SVML
__attribute__((target("avx512f"))) static void vector_exp(std::span<double>x){
 for(size_t i=0;i<x.size();i+=8){const auto n=std::min<size_t>(8,x.size()-i);const __mmask8 mask=static_cast<__mmask8>((1u<<n)-1);auto v=_mm512_maskz_loadu_pd(mask,x.data()+i);v=htmr_hoi_svml_exp8_ha(v);_mm512_mask_storeu_pd(x.data()+i,mask,v);}
}
__attribute__((target("avx512f"))) static double vector_acos(double x){
 alignas(64)double values[8]{};values[0]=x;
 return _mm_cvtsd_f64(_mm512_castpd512_pd128(htmr_hoi_svml_acos8_ha(_mm512_load_pd(values))));
}
#endif
void numpy_exp_inplace(std::span<double>x){
#if HTMR_HOI_SVML
 if(numpy_exp_uses_svml()){vector_exp(x);return;}
#endif
 for(auto&v:x)v=std::exp(v);
}
double numpy_acos(double x){
#if HTMR_HOI_SVML
 if(numpy_exp_uses_svml())return vector_acos(x);
#endif
 return std::acos(x);
}
}
