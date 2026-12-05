#include "umr/smplx.hpp"
#include "umr/body_reductions.hpp"
#include <ATen/Parallel.h>
#include <cstring>
#include <dlfcn.h>
#include <iostream>
#include <map>
#include <stdexcept>

namespace {
using Arrays = std::map<std::string, umr::Array>;
Arrays load(const std::filesystem::path& path) {
  Arrays result;
  for (auto& [key, value] : umr::load_cache(path)) result.emplace(key, value);
  return result;
}
void threads16() {
  auto get = reinterpret_cast<int (*)()>(dlsym(RTLD_DEFAULT, "MKL_Get_Max_Threads"));
  if (!get || at::get_num_threads() != 16 || get() != 16)
    throw std::runtime_error("requires ambient ATen=16 and MKL=16; no test-local thread override");
}
std::size_t exact(const at::Tensor& value, const umr::Array& reference,
                  int batch, int points, const std::string& label) {
  auto expected = umr::array_tensor(reference).contiguous();
  auto actual = value.contiguous();
  if (actual.scalar_type() != at::kFloat || expected.scalar_type() != at::kFloat ||
      actual.sizes() != expected.sizes() || actual.dim() != 3 ||
      actual.size(0) != batch || actual.size(1) != points || actual.size(2) != 3)
    throw std::runtime_error(label + ": unexpected dtype/shape");
  if (!at::isfinite(actual).all().item<bool>() || !at::isfinite(expected).all().item<bool>())
    throw std::runtime_error(label + ": nonfinite value");
  if (std::memcmp(actual.const_data_ptr(), expected.const_data_ptr(), actual.nbytes())) {
    const auto* a = actual.const_data_ptr<float>();
    const auto* e = expected.const_data_ptr<float>();
    std::size_t different = 0, first = 0;
    for (int64_t i = 0; i < actual.numel(); ++i) {
      if (std::memcmp(a + i, e + i, sizeof(float))) {
        if (!different) first = i;
        ++different;
      }
    }
    throw std::runtime_error(label + ": " + std::to_string(different) +
                             " bit differences; first=" + std::to_string(first));
  }
  return actual.numel();
}
void exercise_local_profile() {
  auto vertices = at::arange(2 * 10475 * 3, at::kFloat).reshape({2, 10475, 3});
  auto regressor = at::ones({55, 10475}, at::kFloat);
  (void)umr::body_joint_regression(vertices, regressor);
  (void)umr::body_expression_joint_regression(regressor, vertices[0].unsqueeze(-1));
  (void)umr::body_pose_blend_local(at::ones({2, 486}, at::kFloat),
                                 at::ones({486, 3}, at::kFloat));
  threads16();
}
}
int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("usage: umr-test-smplx-ambient16 MODEL_PATH FIXTURE_DIR");
  threads16();
  const int interop = at::get_num_interop_threads();
  std::size_t values = 0;
  for (int batch : {1, 4, 120}) {
    umr::SmplxModel model(argv[1], at::kCPU, "neutral");
    threads16();
    for (int zero : {1, 0}) {
      const auto name = "b" + std::to_string(batch) + "-zero" + std::to_string(zero);
      auto input = load(std::filesystem::path(argv[2]) / (name + "-input.npz"));
      auto reference = load(std::filesystem::path(argv[2]) / (name + "-original.npz"));
      for (int phase = 0; phase < 2; ++phase) {
        if (phase) exercise_local_profile();
        auto output = model.forward(umr::array_tensor(input.at("betas")),
                                    umr::array_tensor(input.at("pose")),
                                    umr::array_tensor(input.at("trans")));
        threads16();
        values += exact(output.vertices, reference.at("vertices"), batch, 10475, name + " vertices");
        values += exact(output.joints, reference.at("joints"), batch, 127, name + " joints");
        if (at::get_num_interop_threads() != interop)
          throw std::runtime_error("interop thread count changed");
        std::cout << name << " phase=" << phase << " vertices/joints bit exact; ATen/MKL=16/16\n";
      }
    }
  }
  std::cout << values << " float32 values bit exact, before/after local hand reductions\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
