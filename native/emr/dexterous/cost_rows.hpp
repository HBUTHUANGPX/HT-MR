#pragma once
#include <Eigen/Core>
#include <optional>
#include <vector>

namespace htmr::emr {
// Legacy is the production native arithmetic. EagerReference is retained for
// isolated materialized-row diagnostics; it cannot enter CompiledSolver.
// Whole-program parity is validated separately from the standalone row API.
enum class ArithmeticProfile { Legacy, EagerReference };
// Explicit call boundary, never inferred from robot name or row dimensions.
// CompiledSolver is standalone jit(converge); CompiledSequence preserves the
// scan consumer boundary, including the two separate capsule-radius subtractions.
enum class RowExecutionContext { Materialized, CompiledSolver, CompiledSequence };
// Prepared boundary of model.merged_rows / FastModel.jacobian, EMR 67ad41c.
// Positions in metres, angles in radians; velocity [world xyz, body omega, joints].
// Each Jacobian is world-frame, at origin (which may differ from position for a
// fixed child link). Discrete selection and FK belong to the caller.
struct DexterousRowLink {
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::MatrixXd linear, angular; // 3 x nv
};
struct DexterousRowPad {
  int link = 0;
  Eigen::Vector3d point, normal, anchor, direction, previous;
  Eigen::Vector3d palmar = Eigen::Vector3d::Zero();
  Eigen::Matrix3d shape = Eigen::Matrix3d::Zero(); // original fitted Pt K Pt
  double alpha = 0, rho = 1, active = 1, previous_valid = 0, orient_gate = 1;
};
struct DexterousRowTip {
  int link = 0;
  Eigen::Vector3d apex, belly, target_apex, target_normal;
  double weight = 1;
};
struct DexterousRowBone {
  int link = 0;
  Eigen::Vector3d axis, target;
  double weight = 1;
};
struct DexterousRowCapsule {
  int link = 0;
  Eigen::Vector3d p0, p1;
  double radius = 0;
};
struct DexterousOtherCapsule { Eigen::Vector3d p0, p1; double radius = 0; };
struct DexterousRowObject {
  int link = 0;
  Eigen::Vector3d point, normal; // local point, world binding-plane normal
  double offset = 0, valid = 1;
};
struct DexterousRowPalm {
  int link = 0;
  Eigen::Vector3d point, normal; // tested-link point, palm-local plane normal
  double plane_offset = 0, cover_radius = 0;
};
struct DexterousRowConfig {
  double w_c = 0, w_fix = 0, lam = 0, r_mm = 0;
  double w_tip = 0, w_n = 0, w_b = 0, w_t = 0, w_omega = 0, w_theta = 0;
  double w_self = 0, m_mm = 0, w_hh = 0, hh_m_mm = 0;
  double w_orient = 0, w_obj = 0, eps_mm = 0, delta_max_mm = 0;
};
struct DexterousRowInput {
  Eigen::VectorXd x; // [translation, wxyz quaternion, joints], size nv+1
  Eigen::VectorXd previous_q, prior_q, prior_joint_weight; // CARD, CARD, nv-6
  std::optional<Eigen::VectorXd> reference_step; // CARD dq_ref
  double has_previous = 0, has_object = 0, prior_translation_weight = 0, prior_rotation_weight = 0;
  std::vector<DexterousRowLink> links;
  std::vector<DexterousRowPad> pads;
  std::vector<DexterousRowTip> tips;
  std::vector<DexterousRowBone> bones;
  std::vector<DexterousRowCapsule> capsules;
  // Source invariant: uniform contiguous blocks of capsule pairs per finger pair.
  std::vector<Eigen::Vector2i> self_pairs;
  int finger_pairs = 0;
  std::optional<std::vector<DexterousOtherCapsule>> other_hand;
  std::vector<DexterousRowObject> object;
  int palm_link = 0;
  std::vector<DexterousRowPalm> palm;
};
struct DexterousCostRows {
  Eigen::VectorXd main, object, hard;
  Eigen::MatrixXd main_jacobian, object_jacobian, hard_jacobian;
};
// At the linearization point. Sliding contact is the reference derivative model;
// values retain the discrete selected samples. Strict > hinge derivatives, as
// FastModel.jacobian (not the autodiff convention at a max() tie).
DexterousCostRows dexterous_cost_rows(const DexterousRowInput&, const DexterousRowConfig&, double margin_mm, ArithmeticProfile profile=ArithmeticProfile::Legacy);
DexterousCostRows dexterous_cost_rows(const DexterousRowInput&, const DexterousRowConfig&, double margin_mm, ArithmeticProfile, RowExecutionContext);
struct DexterousCardCosts {
  double reach=0, cone=0, anti_slip=0, style_tip=0, style_normal=0, style_bone=0;
  double smooth=0, collision_self=0, collision_object=0;
  double contact() const { return reach+cone+anti_slip; }
  double style() const { return style_tip+style_normal+style_bone; }
  double collision() const { return collision_self+collision_object; }
  double total() const { return contact()+style()+smooth+collision(); }
};
// Exact scalar CARD terms. Caller MUST supply all surface depths (mm), not just
// selected near samples. Solver-only orientation/prior/two-hand terms excluded.
DexterousCardCosts dexterous_card_costs(const DexterousRowInput&, const DexterousRowConfig&, const Eigen::VectorXd& all_depths_mm, ArithmeticProfile profile=ArithmeticProfile::Legacy);
}
