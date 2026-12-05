// Same x86-simd-sort submodule as NumPy
// afcbc6d21a88a7b59c5bfe115198e24ed51b3dae:
// fa944efbea1a33426b3f8a9a21e23794ab8aa300. Compile this TU only for x86-64-v4;
// geometry_kernels dispatches after checking the CPU. No Python/NumPy runtime.
#include "x86simdsort-static-incl.h"
#include <cstddef>
#include <numeric>
#include <vector>
namespace htmr::emr {
std::vector<size_t> hand_argsort_avx512(const std::vector<double> &d) {
  std::vector<size_t> idx(d.size());
  std::iota(idx.begin(), idx.end(), 0);
  x86simdsortStatic::argsort(d.data(), idx.data(), d.size(), true);
  return idx;
}
} // namespace htmr::emr
