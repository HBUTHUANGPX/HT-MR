#include "umr/body_reductions.hpp"
#include <ATen/ATen.h>
#include <ATen/Parallel.h>
#include <array>
#include <cstring>
#include <dlfcn.h>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
using SetLocal = int (*)(int);
using GetThreads = int (*)();
SetLocal set_local;
GetThreads get_threads;
std::size_t values = 0;
void exact(const at::Tensor& actual, const at::Tensor& expected) {
  if (actual.sizes() != expected.sizes() || actual.strides() != expected.strides())
    throw std::runtime_error("body reduction changed original output shape/strides");
  auto a = actual.contiguous(), e = expected.contiguous();
  if (std::memcmp(a.const_data_ptr(), e.const_data_ptr(), a.nbytes()) != 0)
    throw std::runtime_error("body reduction differs from original Torch local profile");
}
// Original library API is the reference; this never calls the new wrapper.
// It is supplementary layout/batch coverage, not a replacement for frozen
// SMPL-X/MANO fixtures. No process-global thread setting is changed.
at::Tensor original(const char* equation, const at::Tensor& a, const at::Tensor& b) {
  int previous = set_local(1);
  try {
    auto result = at::einsum(equation, {a, b});
    set_local(previous);
    return result;
  } catch (...) { set_local(previous); throw; }
}
void unchanged(int expected = 16, int aten_expected = 16) {
  if (at::get_num_threads() != aten_expected || get_threads() != expected)
    throw std::runtime_error("body reduction thread setting: ATen="+std::to_string(at::get_num_threads())+" MKL="+std::to_string(get_threads())+" expected="+std::to_string(expected));
}
}
int main() {
  try {
    set_local = reinterpret_cast<SetLocal>(dlsym(RTLD_DEFAULT, "MKL_Set_Num_Threads_Local"));
    get_threads = reinterpret_cast<GetThreads>(dlsym(RTLD_DEFAULT, "MKL_Get_Max_Threads"));
    if (!set_local || !get_threads) throw std::runtime_error("Torch MKL profile required");
    unchanged();
    const int interop = at::get_num_interop_threads();
    for (auto dtype : {at::kFloat, at::kDouble}) {
      for (auto dims : {std::array<int, 2>{778, 16}, {6890, 52}, {10475, 55}}) {
        const auto V = dims[0], J = dims[1];
        auto options = at::TensorOptions().dtype(dtype);
        auto reg = (at::arange(J * V, options).reshape({J, V}) / 933.).cos();
        for (bool fortran : {false, true}) {
          auto r = fortran ? reg.t().contiguous().t() : reg;
          for (int batch : {1, 2, 5, 17}) {
            auto v = (at::arange(batch * V * 3, options).reshape({batch, V, 3}) / 719.).sin();
            auto expected = original("bik,ji->bjk", v, r);
            exact(umr::body_joint_regression(v, r), expected);
            values += expected.numel();
            unchanged();
          }
          // Sliced expression components preserve the original noncontiguous
          // model view, in both dense-C and sparse-CSC/Fortran regressor cases.
          auto dirs = (at::arange(V * 3 * 20, options).reshape({V, 3, 20}) / 577.).sin();
          for (int count : {1, 10}) {
            auto d = dirs.slice(2, 0, count);
            auto expected = original("jv,vck->jck", r, d);
            exact(umr::body_expression_joint_regression(r, d), expected);
            values += expected.numel();
            unchanged();
          }
        }
      }
    }
    // Independent clips share read-only data; their prior MKL local choices
    // must be restored individually, including an exception from einsum.
    auto v = (at::arange(2 * 10475 * 3, at::kDouble).reshape({2, 10475, 3}) / 719.).sin();
    auto r = (at::arange(55 * 10475, at::kDouble).reshape({55, 10475}) / 933.).cos();
    auto expected = original("bik,ji->bjk", v, r);
    std::array<std::exception_ptr, 8> errors{};
    std::vector<std::thread> workers;
    for (int i = 0; i < 8; ++i) workers.emplace_back([&, i] {
      const int aten_before = at::get_num_threads();
      const int previous = set_local(i + 2);
      try {
        for (int repeat = 0; repeat < 3; ++repeat) {
          exact(umr::body_joint_regression(v, r), expected);
          unchanged(i + 2, aten_before);
        }
        bool threw = false;
        try { (void)umr::body_joint_regression(v, r.slice(1, 0, 2)); }
        catch (const c10::Error&) { threw = true; }
        if (!threw) throw std::runtime_error("invalid contraction did not fail");
        unchanged(i + 2, aten_before);
      } catch (...) { errors[i] = std::current_exception(); }
      set_local(previous);
    });
    for (auto& worker : workers) worker.join();
    for (auto& error : errors) if (error) std::rethrow_exception(error);
    unchanged();
    if (at::get_num_interop_threads() != interop) throw std::runtime_error("interop changed");
    std::cout << values << " original-profile values exact; float/double, C/F, batches 1/2/5/17,"
              << " expression 1/10; 8 concurrent callers and exception restoration; ATen/MKL=16/16\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
