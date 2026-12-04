#pragma once
namespace htmr::emr {
// Pinned SLEEF u10 implementation, matching the local Torch CPU reference.
// A single input is duplicated into vector lanes so an odd number of calls has
// identical transcendental behavior (there is no scalar-libm tail fallback).
double sleef_sin(double);
double sleef_cos(double);
}
