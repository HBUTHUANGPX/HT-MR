#pragma once
namespace htmr::emr::dexterous::detail {
// Pinned Linux Torch MKL VML scalar tensor sqrt; no libm fallback.
double torch_scalar_sqrt(double);
} // namespace htmr::emr::dexterous::detail
