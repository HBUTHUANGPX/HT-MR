#include "umr/aten_runtime.hpp"
#include <ATen/ATen.h>
#include <ATen/Parallel.h>
#include <array>
#include <barrier>
#include <bit>
#include <cerrno>
#include <cfenv>
#include <dlfcn.h>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

int main() {
  try {
    // Querying thread settings creates no tensor and does not initialize VML.
    const int threads = at::get_num_threads();
    const int interop = at::get_num_interop_threads();
    if (threads != 16) throw std::runtime_error("requires 16 ATen threads");
    using GetMode = unsigned int (*)();
    auto get_mode = reinterpret_cast<GetMode>(dlsym(RTLD_DEFAULT, "vmlGetMode"));
    if (!get_mode) throw std::runtime_error("missing host VML mode query");
    std::barrier start(8);
    std::barrier checked(8);
    std::array<std::exception_ptr, 8> errors{};
    std::array<std::array<at::Tensor, 2>, 8> results;
    std::vector<std::thread> workers;
    for (int i = 0; i < 8; ++i) workers.emplace_back([&, i] {
      try {
        const auto worker_mode = get_mode();
        start.arrive_and_wait();
        const int rounding = fegetround();
        feclearexcept(FE_ALL_EXCEPT);
        feraiseexcept(FE_DIVBYZERO);
        const int flags = fetestexcept(FE_ALL_EXCEPT);
        errno = EDOM;
        umr::initialize_aten_runtime();
        if (errno != EDOM || get_mode() != worker_mode || fegetround() != rounding ||
            fetestexcept(FE_ALL_EXCEPT) != flags)
          throw std::runtime_error("initialization changed caller state: errno=" +
            std::to_string(errno) + " mode=" + std::to_string(get_mode()) +
            " expected_mode=" + std::to_string(worker_mode) + " flags=" +
            std::to_string(fetestexcept(FE_ALL_EXCEPT)) + " expected_flags=" + std::to_string(flags));
      } catch (...) { errors[i] = std::current_exception(); }
      // No worker may run ATen (which itself updates VML flags) until every
      // caller has independently checked initialization's state preservation.
      checked.arrive_and_wait();
      try {
        if (errors[i]) return;
        auto x = at::arange(12002, at::kDouble) / 319.;
        results[i] = {at::sin(x), at::cos(x)};
      } catch (...) { errors[i] = std::current_exception(); }
    });
    for (auto& worker : workers) worker.join();
    for (auto& error : errors) if (error) std::rethrow_exception(error);
    using Vml = void (*)(int, const double*, double*, long long);
    const auto input = at::arange(12002, at::kDouble) / 319.;
    std::size_t compared = 0;
    for (int op = 0; op < 2; ++op) {
      auto fn = reinterpret_cast<Vml>(dlsym(RTLD_DEFAULT, op ? "vmdCos" : "vmdSin"));
      for (int j = 0; j < 12002; ++j) {
        double expected;
        fn(1, input.data_ptr<double>() + j, &expected, 0x140102);
        for (int i = 0; i < 8; ++i) {
          ++compared;
          if (std::bit_cast<std::uint64_t>(results[i][op].data_ptr<double>()[j]) !=
              std::bit_cast<std::uint64_t>(expected))
            throw std::runtime_error("concurrent initial output differs from host HA");
        }
      }
    }
    if (at::get_num_threads() != threads || at::get_num_interop_threads() != interop)
      throw std::runtime_error("initialization changed threading");
    std::cout << "concurrent initialization: " << compared
              << " exact values; threads=" << threads << " interop=" << interop
              << "; VML mode and caller floating point state preserved\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
