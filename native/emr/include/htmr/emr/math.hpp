#pragma once
namespace htmr::emr {
// Pinned SLEEF u10 implementation, matching the local Torch CPU reference.
// A single input is duplicated into vector lanes so an odd number of calls has
// identical transcendental behavior (there is no scalar-libm tail fallback).
double sleef_sin(double);
double sleef_cos(double);
// Rodrigues coefficients: explicit Linux Torch/MKL profile when configured,
// otherwise the existing SLEEF profile. No Torch or Python runtime is used.
#ifdef HTMR_EMR_PRIMITIVES_MKL_PROFILE
double primitive_sin(double);
double primitive_cos(double);
#else
inline double primitive_sin(double x){return sleef_sin(x);}
inline double primitive_cos(double x){return sleef_cos(x);}
#endif
// OpenXLA 3cc8846c CPU f64 exponential, including its normal-range cutoff.
// This is deliberately separate from Torch/SciPy/libm transcendental profiles.
double xla_exp(double);
}
