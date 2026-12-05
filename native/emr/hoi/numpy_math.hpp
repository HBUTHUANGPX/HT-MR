#pragma once
#include <span>
namespace htmr::emr::hoi {
// NumPy 2.5.5 x86_64 AVX512/SVML dispatch, or scalar libm on other CPUs.
// The latter retains formula semantics but is not the frozen Linux exact profile.
void numpy_exp_inplace(std::span<double>);
double numpy_acos(double);
bool numpy_exp_uses_svml();
}
