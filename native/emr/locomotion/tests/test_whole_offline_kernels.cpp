#include "capsules.hpp"
#include "assembly.hpp"
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

// Expected values are outputs of frozen original XLA objects, never native
// kernels. This exercises the fixed-size reduction used by capsule_rows and
// the complete assembly entry point with zero task/equality costs.
template<class T> T read(std::istream& f) {
  T v; f.read(reinterpret_cast<char*>(&v), sizeof(v));
  if (!f) throw std::runtime_error("truncated whole-Offline fixture");
  return v;
}
void exact(double actual, double expected) {
  if (!std::isfinite(actual) || !std::isfinite(expected) ||
      std::memcmp(&actual, &expected, sizeof(double)))
    throw std::runtime_error("original kernel bitwise mismatch");
}
int main(int argc, char** argv) { try {
  using namespace htmr::emr;
  if (argc != 2) return 2;
  std::ifstream f(argv[1], std::ios::binary);
  if (read<uint32_t>(f) != 1) throw std::runtime_error("fixture version");
  auto count = read<uint32_t>(f);
  if (count != 556 || read<uint32_t>(f) != 32 || read<uint32_t>(f) != 372)
    throw std::runtime_error("fixture shape");
  TaskRows t{Eigen::MatrixXd(0,2), Eigen::VectorXd(0), Eigen::VectorXd(0)};
  Eigen::VectorXd h(372), penalty(372);
  Eigen::MatrixXd G = Eigen::MatrixXd::Zero(372,2), A(0,2);
  Eigen::VectorXd reg = Eigen::VectorXd::Zero(2), b(0);
  unsigned standalone_differences = 0;
  for (unsigned c = 0; c < count; ++c) {
    detail::SelectedCapsulePoints32 pa, pb;
    for (auto* points : {&pa, &pb})
      for (auto& point : *points) for (auto& v : point) v = read<double>(f);
    for (auto* v : {&h, &penalty}) for (auto& x : *v) x = read<double>(f);
    const auto lengths = detail::whole_offline_capsule_lengths32(pa, pb);
    for (double v : lengths) exact(v, read<double>(f));
    const double expected = read<double>(f);
    const auto whole = assemble(t,reg,0.,G,h,penalty,A,b,ViolationCostContext::WholeOffline372);
    exact(whole.cost, expected);
    const auto standalone = assemble(t,reg,0.,G,h,penalty,A,b);
    const auto named = assemble(t,reg,0.,G,h,penalty,A,b,ViolationCostContext::Standalone);
    exact(standalone.cost, named.cost);
    if (std::memcmp(&standalone.cost, &expected, 8)) ++standalone_differences;
    if (whole.qp.P != standalone.qp.P || whole.qp.c != standalone.qp.c ||
        whole.qp.G != standalone.qp.G || whole.qp.h != standalone.qp.h ||
        whole.qp.penalty != standalone.qp.penalty)
      throw std::runtime_error("cost context changed QP rows");
  }
  if (f.peek()!=EOF || !standalone_differences) throw std::runtime_error("missing context discrimination");
  // The explicit profile must never silently extrapolate its vector tail.
  for (int rows : {0,1,32,368,371,373,384}) {
    bool rejected = false;
    try { assemble(t,reg,0.,Eigen::MatrixXd::Zero(rows,2),Eigen::VectorXd::Zero(rows),
                   Eigen::VectorXd::Ones(rows),A,b,ViolationCostContext::WholeOffline372); }
    catch (const std::invalid_argument&) { rejected = true; }
    if (!rejected) throw std::runtime_error("unproved violation shape accepted");
    assemble(t,reg,0.,Eigen::MatrixXd::Zero(rows,2),Eigen::VectorXd::Zero(rows),
             Eigen::VectorXd::Ones(rows),A,b); // Default still accepts these shapes.
  }
  std::cout << count << " original cases: " << count*32 << " lengths, " << count
            << " costs exact; default differs on " << standalone_differences << " costs\n";
  return 0;
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; } }
