// Frozen NumPy 1.26.4 / SciPy 1.17.1 CPU oracle, OpenBLAS Haswell.
// A nonorthogonal float32 rotation expanded to f64 exposes internal BLAS
// symbol interposition only when both pinned libraries share a process.
#include "umr/scipy_rotation.hpp"
#include "umr/sparse_solve.hpp"
#include <ATen/ATen.h>
#include "umr/test_thread_profile.hpp"
#include <array>
#include <cstring>
#include <iostream>
int main() {
  umr::test::require_ambient16(__FILE__);
  auto tensor=at::zeros({1},at::kDouble);
  if(tensor.item<double>()!=0.) return 2;
  double matrix[]{-0x1.74ab960000000p-5,0x1.ff74560000000p-1,0x1.fdab6c0000000p-8,-0x1.cf646e0000000p-2,-0x1.c357500000000p-6,0x1.c85b760000000p-1,0x1.c7fb0e0000000p-1,0x1.2f56dc0000000p-5,0x1.d02e8a0000000p-2};
  std::array<double,4> expected{-0x1.2cc2b37373b00p-1,0x1.744d8c88e5801p-2,0x1.80baf8ef5190ep-2,0x1.3c4698b9ea251p-1};
  auto check_rotation=[&] {
    auto q=umr::scipy_matrix_quaternion_wxyz(matrix);
    if(std::memcmp(q.data(),expected.data(),sizeof(expected))) {
      std::cerr << "NumPy rotation changed with SciPy BLAS in the process\n";
      return false;
    }
    return true;
  };
  bool exact=check_rotation();
  umr::SparseSystem a{3,{0,3,6,9},{0,1,2,0,1,2,0,1,2},
    {3.2,.7,-.2,.1,5.1,.6,-.4,.3,4.4}};
  auto x=umr::sparse_solve(a,{.8,-.3,.9},1);
  std::array<double,3> solution{0x1.21544b7eb3644p-2,-0x1.c7d2a39500b4bp-4,0x1.dc4a6378962cap-3};
  if(std::memcmp(x.data(),solution.data(),sizeof(solution))) {
    std::cerr << "SciPy sparse solution changed with NumPy BLAS in the process\n";
    exact=false;
  }
  return check_rotation() && exact ? 0 : 1;
}
