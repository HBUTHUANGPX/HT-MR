#include "fast_backend.hpp"

// Keep all Eigen/vendor template symbols distinct from default and profile
// backends, including weak symbols emitted by differently optimized TUs.
// Compile separately: never unity-build or preinclude Eigen/vendor headers.
#if defined(EIGEN_CORE_H) || defined(Eigen) || defined(elastiqp)
#error "FAST backend must be compiled separately without preincluded Eigen"
#endif
#define Eigen htmr_fast_backend_eigen
#define elastiqp htmr_fast_backend_elastiqp
#include <elastiqp/das.hpp>
#undef elastiqp
#undef Eigen

#include <cmath>
#include <limits>
#include <stdexcept>

namespace htmr::emr::fast_backend {
namespace {
namespace eigen = htmr_fast_backend_eigen;
using Matrix = eigen::MatrixXd;
using Vector = eigen::VectorXd;
using ConstMatrix = eigen::Map<const Matrix>;
using ConstVector = eigen::Map<const Vector>;
using MatrixOutput = eigen::Map<Matrix>;
using VectorOutput = eigen::Map<Vector>;

struct State {
  htmr_fast_backend_elastiqp::das::Solver solver;
  Settings settings;
  bool ready = false;
};

State& state() {
  thread_local State cached;
  return cached;
}

bool same_settings(const Settings& a, const Settings& b) {
  return a.eps_abs == b.eps_abs && a.max_iter == b.max_iter &&
         a.ruiz == b.ruiz && a.ruiz_refresh_ratio == b.ruiz_refresh_ratio &&
         a.reuse == b.reuse;
}

void require(bool condition, const char* message) {
  if (!condition) throw std::invalid_argument(message);
}
}  // namespace

void assemble(int rows, int n, const double* weighted_J,
              const double* weighted_desired, const double* reg,
              double damping, double* P, double* c, double* error) {
  require(rows >= 0 && n >= 0, "FAST assembly: negative dimension");
  require(error && (!rows || weighted_desired) &&
              (!n || (reg && P && c)) && (!rows || !n || weighted_J),
          "FAST assembly: missing buffer");
  const double squared_error = rows ? ConstVector(weighted_desired, rows).squaredNorm() : 0.;
  *error = squared_error;
  if (!n) return;
  MatrixOutput gram(P, n, n);
  VectorOutput linear(c, n);
  gram.setZero();
  linear.setZero();
  if (rows) {
    const ConstMatrix jacobian(weighted_J, rows, n);
    gram.selfadjointView<eigen::Lower>().rankUpdate(jacobian.transpose());
    linear.noalias() = -jacobian.transpose() * ConstVector(weighted_desired, rows);
  }
  gram.diagonal().array() += ConstVector(reg, n).array() + damping * squared_error;
  // Mirror only the computed triangle; do not average with the zero triangle.
  for (int col = 0; col < n; ++col)
    for (int row = 0; row < col; ++row) gram(row, col) = gram(col, row);
}

SolveResult solve(int n, int m, int p,
                  const double* P, const double* c,
                  const double* A, const double* b,
                  const double* G, const double* h, const double* penalty,
                  const double* warm_x, const double* warm_y,
                  const double* warm_z, double* x, double* y, double* z,
                  const Settings& settings) {
  require(n > 0 && n < std::numeric_limits<int>::max() && m >= 0 && p >= 0 &&
              m <= std::numeric_limits<int>::max() - p,
          "FAST solve: invalid dimensions");
  require(P && c && x && (!m || (A && b && y)) &&
              (!p || (G && h && penalty && z)), "FAST solve: missing buffer");
  const bool warm = warm_x || warm_y || warm_z;
  require(!warm || (warm_x && (!m || warm_y) && (!p || warm_z)),
          "FAST solve: incomplete warm start");
  require(std::isfinite(settings.eps_abs) && settings.eps_abs > 0 &&
              settings.max_iter > 0 && std::isfinite(settings.ruiz_refresh_ratio) &&
              settings.ruiz_refresh_ratio >= 0, "FAST solve: invalid settings");

  auto& cached = state();
  auto& solver = cached.solver;
  const bool setup = !settings.reuse || !cached.ready || solver.n() != n ||
                     solver.m() != m || solver.p() != p ||
                     !same_settings(settings, cached.settings);
  // An exception during setup/update/solve must not leave a reusable cache.
  cached.ready = false;
  solver.settings.eps_abs = settings.eps_abs;
  solver.settings.max_iter = settings.max_iter;
  solver.settings.ruiz = settings.ruiz;
  solver.settings.ruiz_refresh_ratio = settings.ruiz_refresh_ratio;
  if (setup) {
    solver.setup(ConstMatrix(P, n, n), ConstVector(c, n),
                 ConstMatrix(A, m, n), ConstVector(b, m),
                 ConstMatrix(G, p, n), ConstVector(h, p), ConstVector(penalty, p));
  } else {
    solver.set_Q(ConstMatrix(P, n, n));
    solver.set_q(ConstVector(c, n));
    solver.set_A(ConstMatrix(A, m, n));
    solver.set_b(ConstVector(b, m));
    solver.set_G(ConstMatrix(G, p, n));
    solver.set_h(ConstVector(h, p));
    solver.set_penalty(ConstVector(penalty, p));
  }
  if (warm)
    solver.set_warm_start(ConstVector(warm_x, n), ConstVector(warm_y, m),
                          ConstVector(warm_z, p));
  const auto& solution = solver.solve(false);
  VectorOutput(x, n) = solution.x;
  if (m) VectorOutput(y, m) = solution.y;
  if (p) VectorOutput(z, p) = solution.z;
  cached.settings = settings;
  cached.ready = solution.converged != 0;
  return {solution.iters, solution.converged};
}

void reset() noexcept { state().ready = false; }

}  // namespace htmr::emr::fast_backend
