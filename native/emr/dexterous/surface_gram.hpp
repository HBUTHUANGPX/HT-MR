#pragma once
#include <cstddef>
namespace htmr::emr::surface_detail {
void surface_avx_gram(const double*,double*,std::ptrdiff_t,std::ptrdiff_t);
}
