#pragma once
#include "cost_rows.hpp"
#include "converge.hpp"
#include <functional>
#include <optional>

namespace htmr::emr {
struct DexterousPreparedBounds {
  Eigen::VectorXd lower, upper; // CARD order: translation, chart rotation, joints
};
// frame_ref.feasible_box: clip joint limits by previous-frame velocity caps.
DexterousPreparedBounds dexterous_prepared_bounds(const Eigen::VectorXd& joint_lower,
    const Eigen::VectorXd& joint_upper, const Eigen::VectorXd& previous_q,
    bool has_previous, double translation_cap, double joint_cap,
    double steps=1., std::optional<double> translation_cap_override={});
struct DexterousPreparedOptions {
  DexterousRowConfig cost;
  double cost_scale=1e-4, regularization=1e-6, damping=1e-6, margin_mm=.3;
  double penalty=1e9, penalty_true=1e9;
  double trust_translation=.01, trust_rotation=.1, trust_joint=.25;
  double radius=.5, shrink=.25, minimum_radius=1./256., tolerance=1e-4, stop_relative=1e-3;
  bool lazy_merit=true;
  QpOptions qp;
  RowExecutionContext row_context=RowExecutionContext::CompiledSolver;
};
struct DexterousPreparedState {
  DexterousRowInput rows;
  Eigen::VectorXi selected; // Eq.2 indices in pad order, including inactive pads
  Eigen::VectorXd all_depths_mm; // ALL surface depths, already masked by has_object
  // Optional pre-scaling lanes for the compiled barrier consumer. Empty keeps
  // the materialized-mm callback API compatible. Same culling/padding order.
  Eigen::VectorXd all_depths_m;
};
// Geometry boundary only: exact FK + spatial Jacobians + discrete selection +
// full surface depths at the supplied x. Must be deterministic for a fixed frame.
// It does not choose QP data, costs, steps, acceptance or projection.
using DexterousPrepare = std::function<DexterousPreparedState(const Eigen::VectorXd&)>;
DexterousEvaluation dexterous_prepared_merit(const DexterousPreparedState&,
    const DexterousCostRows&, const DexterousPreparedOptions&);
DexterousLinearization dexterous_assemble_qp(const DexterousCostRows&,
    const Eigen::VectorXd& x, const DexterousPreparedBounds&,
    double internal_cost, const DexterousPreparedOptions&);
DexterousConvergeOptions dexterous_prepared_converge_options(int nv, int hard_rows,
    const DexterousPreparedOptions&);
// Frax Robot.integrate(dt=1), normalized right quaternion product, then project
// only translation/joints. Source exp threshold is 1e-8, not card_to_x's 1e-12.
Eigen::VectorXd dexterous_retract_project(const Eigen::VectorXd& x,
    const Eigen::VectorXd& velocity, const DexterousPreparedBounds&);

// One fixed prepared frame. Owns the last full selection/rows, avoiding accidental
// re-use of a rejected trial's selection when the controller accepts another x.
// Not thread-safe. Recreate for another frame or changed targets/geometry.
class DexterousPreparedSolver {
public:
  DexterousPreparedSolver(DexterousPrepare, DexterousPreparedBounds, DexterousPreparedOptions);
  DexterousEvaluation evaluate(const Eigen::VectorXd&, std::optional<double> bound={});
  DexterousLinearization linearize(const Eigen::VectorXd&, const DexterousEvaluation&);
  Eigen::VectorXd integrate_project(const Eigen::VectorXd&, const Eigen::VectorXd&) const;
  // Same boundary as solver.make_engine.converge: x0 is already prepared; this
  // does not perform frame initialization, rescue orchestration, or filtering.
  DexterousConvergeResult solve(const Eigen::VectorXd& x0, int max_iterations,
      const std::optional<WarmStart>& warm={});
private:
  struct Cache {DexterousPreparedState prepared;DexterousCostRows rows;DexterousEvaluation evaluation;};
  const Cache& prepare(const Eigen::VectorXd&);
  DexterousPrepare callback_;
  DexterousPreparedBounds bounds_;
  DexterousPreparedOptions options_;
  std::optional<Cache> cache_;
  std::optional<int> main_rows_,hard_rows_,object_rows_;
};
}
