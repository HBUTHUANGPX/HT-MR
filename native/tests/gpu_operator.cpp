#include "umr/gpu_batch.hpp"

#include <bit>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

extern "C" void cblas_dgemm64_(int, int, int, int64_t, int64_t, int64_t, double,
                             const double *, int64_t, const double *, int64_t,
                             double, double *, int64_t);
extern "C" char *openblas_get_corename64_();

namespace {
struct Inputs {
  std::vector<umr::GpuNormalJacobianProblem> problems;
  std::vector<double> normals;
  std::vector<double> rotation;
  std::vector<double> expected;
  std::vector<std::uint32_t> frozen;

  void add(std::uint32_t nv, const double *n, const double *j, const double *ref) {
    problems.push_back({rotation.size(), nv});
    normals.insert(normals.end(), n, n + 3);
    rotation.insert(rotation.end(), j, j + 3 * nv);
    const double a[] = {-0., n[2], -n[1], -n[2], -0., n[0], n[1], -n[0], -0.};
    auto offset = expected.size();
    expected.resize(offset + 3 * nv);
    cblas_dgemm64_(101, 111, 111, 3, nv, 3, 1., a, 3, j, nv, 0.,
                  expected.data() + offset, nv);
    if (!ref)
      return;
    for (size_t i = 0; i < 3 * nv; ++i)
      if (std::bit_cast<std::uint64_t>(ref[i]) !=
          std::bit_cast<std::uint64_t>(expected[offset + i]))
        throw std::runtime_error("Frozen trajectory fixture differs from pinned BLAS");
    frozen.push_back(nv);
  }

  umr::GpuNormalJacobianBatch batch() const { return {problems, normals, rotation}; }
};

template <class T> void read(std::ifstream &stream, T *data, std::size_t count) {
  if (!stream.read(reinterpret_cast<char *>(data), sizeof(T) * count))
    throw std::runtime_error("Truncated GPU fixture");
}

void load(const char *path, Inputs &inputs) {
  // Little-endian records: uint32 nv, float64[3] normal, float64[3*nv]
  // rotation Jacobian, float64[3*nv] frozen native output.
  static_assert(std::endian::native == std::endian::little);
  std::ifstream stream(path, std::ios::binary);
  if (!stream)
    throw std::runtime_error("Cannot open GPU fixture");
  while (stream.peek() != EOF) {
    std::uint32_t nv = 0;
    read(stream, &nv, 1);
    if (nv < 2 || nv > 4096)
      throw std::runtime_error("Invalid fixture nv");
    double n[3];
    std::vector<double> j(3 * nv), ref(3 * nv);
    read(stream, n, 3);
    read(stream, j.data(), j.size());
    read(stream, ref.data(), ref.size());
    inputs.add(nv, n, j.data(), ref.data());
  }
}

void add_synthetic(Inputs &inputs) {
  std::mt19937_64 generator(599);
  auto value = [&] {
    const auto coefficient = static_cast<std::int64_t>(generator() >> 11) -
                             (std::int64_t{1} << 52);
    return std::ldexp(static_cast<double>(coefficient), -52);
  };
  for (unsigned nv : {2, 3, 4, 5, 7, 8, 15, 16, 17, 29, 35, 37, 128, 129}) {
    std::vector<double> j(3 * nv);
    for (unsigned pattern = 0; pattern < 64; ++pattern) {
      double n[3];
      for (unsigned axis = 0; axis < 3; ++axis) {
        n[axis] = pattern & (1u << axis) ? -0. : 0.;
        for (unsigned col = 0; col < nv; ++col)
          j[axis * nv + col] = pattern & (8u << axis) ? -0. : 0.;
      }
      inputs.add(nv, n, j.data(), nullptr);
    }
    for (unsigned i = 0; i < 17; ++i) {
      double n[] = {value(), value(), value()};
      for (auto &x : j)
        x = std::ldexp(value(), (static_cast<int>(i) - 8) * 125);
      inputs.add(nv, n, j.data(), nullptr);
    }
  }
}
} // namespace

int main(int argc, char **argv) try {
  if (argc < 3)
    throw std::invalid_argument("Usage: gpu_operator kernel.cubin required_mode [fixture.bin ...]");
  const auto required = std::stoul(argv[2]);
  if (required > 3)
    throw std::invalid_argument("Invalid required arithmetic mode");
  Inputs inputs;
  for (int arg = 3; arg < argc; ++arg)
    load(argv[arg], inputs);
  const auto frozen_elements = inputs.expected.size();
  add_synthetic(inputs);
  umr::GpuBatchContext gpu(argv[1]);
  const auto empty = gpu.submit_normal_jacobian({}, umr::GpuNormalJacobianArithmetic::ordered);
  if (!gpu.wait(empty).empty())
    throw std::runtime_error("Empty batch returned results");
  std::ofstream diff;
  if (const char *path = std::getenv("UMR_GPU_OPERATOR_DIFF")) {
    diff.open(path);
    if (!diff)
      throw std::runtime_error("Cannot open GPU mismatch report");
    diff << "mode,problem,element,expected_bits,actual_bits\n";
  }
  bool passed = false;
  std::cout << "openblas_core=" << openblas_get_corename64_()
            << " problems=" << inputs.problems.size()
            << " frozen_problems=" << inputs.frozen.size()
            << " elements=" << inputs.expected.size() << '\n';
  for (unsigned mode = 0; mode < 4; ++mode) {
    const auto result = gpu.wait(gpu.submit_normal_jacobian(
        inputs.batch(), static_cast<umr::GpuNormalJacobianArithmetic>(mode)));
    if (result.size() != inputs.expected.size())
      throw std::runtime_error("GPU returned incorrect output shape");
    std::size_t differences = 0, frozen_differences = 0, signed_zero = 0;
    std::size_t problem = 0;
    for (std::size_t i = 0; i < result.size(); ++i) {
      if (problem + 1 < inputs.problems.size() &&
          i == inputs.problems[problem + 1].offset)
        ++problem;
      if (std::bit_cast<std::uint64_t>(result[i]) ==
          std::bit_cast<std::uint64_t>(inputs.expected[i]))
        continue;
      ++differences;
      if (diff.is_open())
        diff << mode << ',' << problem << ',' << i - inputs.problems[problem].offset
             << ',' << std::hex << std::bit_cast<std::uint64_t>(inputs.expected[i])
             << ',' << std::bit_cast<std::uint64_t>(result[i]) << std::dec << '\n';
      frozen_differences += i < frozen_elements;
      signed_zero += result[i] == 0. && inputs.expected[i] == 0.;
    }
    std::cout << "mode=" << mode << " differences=" << differences
              << " frozen_differences=" << frozen_differences
              << " signed_zero=" << signed_zero << '\n';
    if (mode == required)
      passed = differences == 0;
  }
  if (diff.is_open()) {
    diff.close();
    if (!diff)
      throw std::runtime_error("Writing GPU mismatch report failed");
  }
  const auto &last = inputs.problems.back();
  const umr::GpuNormalJacobianProblem tail{0, last.nv};
  const umr::GpuNormalJacobianBatch tail_batch{
      std::span(&tail, 1), std::span(inputs.normals).last(3),
      std::span(inputs.rotation).subspan(last.offset)};
  auto token = gpu.submit_normal_jacobian(
      tail_batch, static_cast<umr::GpuNormalJacobianArithmetic>(required));
  try {
    (void)gpu.wait(empty);
    throw std::runtime_error("GPU accepted a stale completion token");
  } catch (const std::invalid_argument &) {
  }
  const auto tail_result = gpu.wait(token);
  if (tail_result.size() != 3 * tail.nv)
    throw std::runtime_error("GPU returned incorrect tail shape");
  for (std::size_t i = 0; i < tail_result.size(); ++i)
    passed &= std::bit_cast<std::uint64_t>(tail_result[i]) ==
              std::bit_cast<std::uint64_t>(inputs.expected[last.offset + i]);
  return passed ? 0 : 1;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 2;
}
