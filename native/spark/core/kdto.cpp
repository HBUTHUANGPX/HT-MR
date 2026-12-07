#include "spark/core/kdto.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <coin-or/IpIpoptApplication.hpp>
#include <coin-or/IpTNLP.hpp>
#include <limits>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/spatial.hpp>
#include <span>
#include <stdexcept>

#include "spark/math/cwc.hpp"

namespace htmr::spark {
namespace {

constexpr int kStanceTangentialVelRows = 5;

double compute_robot_weight_scale(const pinocchio::Model& model) {
  double total_mass = 0.0;
  for (std::size_t i = 1; i < model.inertias.size(); ++i) {
    total_mass += model.inertias[i].mass();
  }
  return std::max(kMinCharacteristicWeightN, total_mass * kStandardGravityMps2);
}

// Reduced-coordinate dimensionless full KDTO (SPARK Eq. 21):
// - Node state variables: delta[k] (nv), v[k] (nv), w_l_bar[k] (6), w_r_bar[k] (6)
//   where physical wrench w = W0 * w_bar (W0 = m * g) so all variables & Jacobians are O(1).
// - Acceleration a[k] = (v[k+1] - v[k]) / dt (k < N-1), a[N-1] = a[N-2] (exact Eq. 11a, zero
// defect).
// - RNEA output g_rnea[k] = rnea(q[k], v[k], a[k], fext(W0 * w_bar[k])) / W0:
//   * Top 6 rows == 0 (exact 6-DoF floating-base Newton-Euler momentum balance, Eq. 16a)
//   * Bottom nj rows in [-tau_max / W0, +tau_max / W0] (exact actuated joint torque bounds, Eq. 16b
//   & 20).
struct KdtoWindowProblem final : public Ipopt::TNLP {
  const RobotSpec& robot;
  std::span<const Eigen::VectorXd> q_bar;
  std::span<const Eigen::VectorXd> delta_goal;
  std::span<const Eigen::VectorXd> v_ref;
  std::span<const Eigen::VectorXd> a_ref;
  std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wl_init;
  std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wr_init;
  std::span<const ContactPhase> left_c;
  std::span<const ContactPhase> right_c;
  double dt;
  double W0;
  KdtoOptions opts;
  bool lock_first_node;
  Eigen::VectorXd locked_delta0;
  Eigen::VectorXd locked_v0;

  int N = 0;
  int nq = 0;
  int nv = 0;
  int nj = 0;
  int stride = 0;
  int n_vars = 0;
  int m_cons = 0;

  Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim> C_left;
  Eigen::Matrix<double, kCwcRowCount, kSpatialWrenchDim> C_right;
  pinocchio::JointIndex jid_l = 0;
  pinocchio::JointIndex jid_r = 0;
  pinocchio::SE3 jMs_l;
  pinocchio::SE3 jMs_r;

  Eigen::VectorXd w_q_vec;
  Eigen::VectorXd w_v_vec;
  Eigen::VectorXd w_a_vec;
  Eigen::Matrix<double, kSpatialWrenchDim, 1> w_wbar_vec;

  std::vector<Ipopt::Index> jac_rows;
  std::vector<Ipopt::Index> jac_cols;

  struct KinBlock {
    int row = 0;
    int val_offset = 0;
  };
  struct DynBlock {
    int k = 0;
    bool l_active = false;
    bool r_active = false;
    int row = 0;
    int val_offset = 0;
  };
  struct CwcBlock {
    int k = 0;
    bool is_left = true;
    int row = 0;
    int val_offset = 0;
  };
  struct FootPoseRow {
    int k = 0;
    pinocchio::FrameIndex sole_frame = 0;
    bool is_rzz = false;
    double lb = 0.0;
    double ub = 0.0;
    int row = 0;
    int val_offset = 0;
  };
  struct FootVelBlock {
    int k = 0;
    pinocchio::FrameIndex sole_frame = 0;
    bool skip_vz = false;
    int row = 0;
    int val_offset = 0;
  };
  struct ColRow {
    int k = 0;
    pinocchio::FrameIndex fa = 0;
    pinocchio::FrameIndex fb = 0;
    double dmin_sq = 0.0;
    int row = 0;
    int val_offset = 0;
  };

  std::vector<KinBlock> kin_blocks;
  std::vector<DynBlock> dyn_blocks;
  std::vector<CwcBlock> cwc_blocks;
  std::vector<FootPoseRow> foot_pose_rows;
  std::vector<FootVelBlock> foot_vel_blocks;
  std::vector<ColRow> col_rows;

  Eigen::VectorXd x_init;
  Eigen::VectorXd x_sol;
  bool converged = false;

  // Preallocated NLP callback scratch buffers (Rule 5: zero dynamic allocations inside eval_*)
  mutable pinocchio::Data data;
  mutable std::vector<Eigen::VectorXd> qs_scratch;
  mutable std::vector<Eigen::MatrixXd> jint_scratch;
  mutable std::vector<pinocchio::Force> fext_scratch;
  mutable Eigen::VectorXd zero_a;
  mutable Eigen::VectorXd dq_scratch;
  mutable Eigen::VectorXd dv_scratch;
  mutable Eigen::VectorXd da_scratch;
  mutable Eigen::VectorXd ak_scratch;
  mutable Eigen::VectorXd ga_scratch;
  mutable Eigen::VectorXd step_scratch;
  mutable Eigen::VectorXd qpred_scratch;
  mutable Eigen::VectorXd def_scratch;
  mutable Eigen::MatrixXd D0_scratch;
  mutable Eigen::MatrixXd D1_scratch;
  mutable Eigen::MatrixXd Kq_scratch;
  mutable Eigen::MatrixXd Kv_scratch;
  mutable Eigen::MatrixXd drnea_dq_scratch;
  mutable Eigen::MatrixXd drnea_dv_scratch;
  mutable Eigen::MatrixXd drnea_da_scratch;
  mutable Eigen::MatrixXd d_delta_dyn_scratch;
  mutable Eigen::MatrixXd dvk_dyn_scratch;
  mutable Eigen::MatrixXd dvk1_dyn_scratch;
  mutable Eigen::MatrixXd Jl_loc_scratch;
  mutable Eigen::MatrixXd Jr_loc_scratch;
  mutable Eigen::MatrixXd neg_J_T_scratch;
  mutable Eigen::MatrixXd J6a_scratch;
  mutable Eigen::MatrixXd J6b_scratch;
  mutable Eigen::MatrixXd dv_dq_scratch;
  mutable Eigen::MatrixXd dv_dv_scratch;
  mutable Eigen::MatrixXd d_delta_vel_scratch;
  mutable Eigen::MatrixXd d_delta5_scratch;
  mutable Eigen::MatrixXd dv_dv5_scratch;
  mutable Eigen::RowVectorXd row_grad_scratch;

  int idx_delta(int k) const { return k * stride; }
  int idx_v(int k) const { return k * stride + nv; }
  int idx_wl(int k) const { return k * stride + 2 * nv; }
  int idx_wr(int k) const { return k * stride + 2 * nv + kSpatialWrenchDim; }

  KdtoWindowProblem(const RobotSpec& r, std::span<const Eigen::VectorXd> qb,
                    std::span<const Eigen::VectorXd> dg, std::span<const Eigen::VectorXd> vr,
                    std::span<const Eigen::VectorXd> ar,
                    std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wli,
                    std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wri,
                    std::span<const ContactPhase> lc, std::span<const ContactPhase> rc,
                    double dt_in, const KdtoOptions& o, bool lock0, const Eigen::VectorXd& d0,
                    const Eigen::VectorXd& v0)
      : robot(r),
        q_bar(qb),
        delta_goal(dg),
        v_ref(vr),
        a_ref(ar),
        wl_init(wli),
        wr_init(wri),
        left_c(lc),
        right_c(rc),
        dt(dt_in),
        W0(compute_robot_weight_scale(r.model)),
        opts(o),
        lock_first_node(lock0),
        locked_delta0(d0),
        locked_v0(v0),
        N(static_cast<int>(qb.size())),
        nq(r.model.nq),
        nv(r.model.nv),
        nj(r.model.nv - kFloatingBaseTangentDim),
        stride(2 * r.model.nv + kBipedalWrenchDim),
        n_vars(static_cast<int>(qb.size()) * (2 * r.model.nv + kBipedalWrenchDim)),
        data(r.model),
        qs_scratch(qb.size(), Eigen::VectorXd::Zero(r.model.nq)),
        jint_scratch(qb.size(), Eigen::MatrixXd::Zero(r.model.nv, r.model.nv)),
        fext_scratch(static_cast<std::size_t>(r.model.njoints), pinocchio::Force::Zero()),
        zero_a(Eigen::VectorXd::Zero(r.model.nv)),
        dq_scratch(r.model.nv),
        dv_scratch(r.model.nv),
        da_scratch(r.model.nv),
        ak_scratch(r.model.nv),
        ga_scratch(r.model.nv),
        step_scratch(r.model.nv),
        qpred_scratch(r.model.nq),
        def_scratch(r.model.nv),
        D0_scratch(r.model.nv, r.model.nv),
        D1_scratch(r.model.nv, r.model.nv),
        Kq_scratch(r.model.nv, r.model.nv),
        Kv_scratch(r.model.nv, r.model.nv),
        drnea_dq_scratch(r.model.nv, r.model.nv),
        drnea_dv_scratch(r.model.nv, r.model.nv),
        drnea_da_scratch(r.model.nv, r.model.nv),
        d_delta_dyn_scratch(r.model.nv, r.model.nv),
        dvk_dyn_scratch(r.model.nv, r.model.nv),
        dvk1_dyn_scratch(r.model.nv, r.model.nv),
        Jl_loc_scratch(kSpatialWrenchDim, r.model.nv),
        Jr_loc_scratch(kSpatialWrenchDim, r.model.nv),
        neg_J_T_scratch(r.model.nv, kSpatialWrenchDim),
        J6a_scratch(kFloatingBaseTangentDim, r.model.nv),
        J6b_scratch(kFloatingBaseTangentDim, r.model.nv),
        dv_dq_scratch(kFloatingBaseTangentDim, r.model.nv),
        dv_dv_scratch(kFloatingBaseTangentDim, r.model.nv),
        d_delta_vel_scratch(kFloatingBaseTangentDim, r.model.nv),
        d_delta5_scratch(kStanceTangentialVelRows, r.model.nv),
        dv_dv5_scratch(kStanceTangentialVelRows, r.model.nv),
        row_grad_scratch(r.model.nv) {
    C_left = build_cwc_matrix(robot.left_foot_box.half_length_x, robot.left_foot_box.half_width_y,
                              robot.friction_mu);
    C_right = build_cwc_matrix(robot.right_foot_box.half_length_x,
                               robot.right_foot_box.half_width_y, robot.friction_mu);
    jid_l = robot.model.frames[robot.left_sole_frame].parentJoint;
    jMs_l = robot.model.frames[robot.left_sole_frame].placement;
    jid_r = robot.model.frames[robot.right_sole_frame].parentJoint;
    jMs_r = robot.model.frames[robot.right_sole_frame].placement;

    w_q_vec.resize(nv);
    w_q_vec.head<3>().setConstant(opts.w_base_pos);
    w_q_vec.segment<3>(3).setConstant(opts.w_base_rot);
    w_q_vec.tail(nj).setConstant(opts.w_joint_pos);

    w_v_vec.resize(nv);
    w_v_vec.head<kFloatingBaseTangentDim>().setConstant(opts.w_base_vel);
    w_v_vec.tail(nj).setConstant(opts.w_joint_vel);

    w_a_vec.resize(nv);
    w_a_vec.head<kFloatingBaseTangentDim>().setConstant(opts.w_base_acc);
    w_a_vec.tail(nj).setConstant(opts.w_joint_acc);

    w_wbar_vec.head<3>().setConstant(opts.w_wrench_force * W0 * W0);
    w_wbar_vec.tail<3>().setConstant(opts.w_wrench_torque * W0 * W0);

    x_init = Eigen::VectorXd::Zero(n_vars);
    const double inv_W0 = 1.0 / W0;
    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      x_init.segment(idx_v(k), nv) = v_ref[ku];
      for (int j = 0; j < nj; ++j) {
        x_init[idx_v(k) + kFloatingBaseTangentDim + j] = std::clamp(
            x_init[idx_v(k) + kFloatingBaseTangentDim + j], -robot.v_limit[j], robot.v_limit[j]);
      }
      if (left_c[ku] != ContactPhase::Swing) {
        x_init.segment<kSpatialWrenchDim>(idx_wl(k)) = wl_init[ku] * inv_W0;
        x_init[idx_wl(k) + 2] =
            std::clamp(x_init[idx_wl(k) + 2], 0.0, opts.max_normal_force * inv_W0);
      }
      if (right_c[ku] != ContactPhase::Swing) {
        x_init.segment<kSpatialWrenchDim>(idx_wr(k)) = wr_init[ku] * inv_W0;
        x_init[idx_wr(k) + 2] =
            std::clamp(x_init[idx_wr(k) + 2], 0.0, opts.max_normal_force * inv_W0);
      }
    }
    if (lock_first_node) {
      x_init.segment(idx_delta(0), nv) = locked_delta0;
      x_init.segment(idx_v(0), nv) = locked_v0;
    }
    x_sol = x_init;

    build_sparsity();
  }

  void add_dense_subblock(int row0, int rows, int col0, int cols) {
    for (int r = 0; r < rows; ++r) {
      for (int c = 0; c < cols; ++c) {
        jac_rows.push_back(row0 + r);
        jac_cols.push_back(col0 + c);
      }
    }
  }

  void build_sparsity() {
    int row = 0;

    kin_blocks.resize(static_cast<std::size_t>(std::max(0, N - 1)));
    for (int k = 0; k < N - 1; ++k) {
      kin_blocks[static_cast<std::size_t>(k)] = {row, static_cast<int>(jac_rows.size())};
      add_dense_subblock(row, kFloatingBaseTangentDim, idx_delta(k), kFloatingBaseTangentDim);
      add_dense_subblock(row, kFloatingBaseTangentDim, idx_v(k + 1), kFloatingBaseTangentDim);
      add_dense_subblock(row, kFloatingBaseTangentDim, idx_delta(k + 1), kFloatingBaseTangentDim);
      for (int j = 0; j < nj; ++j) {
        const int rj = row + kFloatingBaseTangentDim + j;
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_delta(k) + kFloatingBaseTangentDim + j);
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_v(k + 1) + kFloatingBaseTangentDim + j);
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_delta(k + 1) + kFloatingBaseTangentDim + j);
      }
      row += nv;
    }

    dyn_blocks.resize(static_cast<std::size_t>(N));
    for (int k = 0; k < N; ++k) {
      const bool la = (left_c[static_cast<std::size_t>(k)] != ContactPhase::Swing);
      const bool ra = (right_c[static_cast<std::size_t>(k)] != ContactPhase::Swing);
      dyn_blocks[static_cast<std::size_t>(k)] = {k, la, ra, row, static_cast<int>(jac_rows.size())};
      add_dense_subblock(row, nv, idx_delta(k), nv);
      if (N == 1) {
        add_dense_subblock(row, nv, idx_v(0), nv);
      } else if (k < N - 1) {
        add_dense_subblock(row, nv, idx_v(k), nv);
        add_dense_subblock(row, nv, idx_v(k + 1), nv);
      } else {
        add_dense_subblock(row, nv, idx_v(N - 2), nv);
        add_dense_subblock(row, nv, idx_v(N - 1), nv);
      }
      if (la) add_dense_subblock(row, nv, idx_wl(k), kSpatialWrenchDim);
      if (ra) add_dense_subblock(row, nv, idx_wr(k), kSpatialWrenchDim);
      row += nv;
    }

    for (int k = 0; k < N; ++k) {
      if (left_c[static_cast<std::size_t>(k)] != ContactPhase::Swing) {
        cwc_blocks.push_back({k, true, row, static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, kCwcRowCount, idx_wl(k), kSpatialWrenchDim);
        row += kCwcRowCount;
      }
      if (right_c[static_cast<std::size_t>(k)] != ContactPhase::Swing) {
        cwc_blocks.push_back({k, false, row, static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, kCwcRowCount, idx_wr(k), kSpatialWrenchDim);
        row += kCwcRowCount;
      }
    }

    auto add_foot = [&](int k, ContactPhase phase, pinocchio::FrameIndex sf) {
      if (lock_first_node && k == 0) return;
      if (phase == ContactPhase::Swing) {
        foot_pose_rows.push_back({k, sf, false, opts.swing_min_z, kIpoptUnbounded, row,
                                  static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, 1, idx_delta(k), nv);
        row += 1;
      } else if (phase == ContactPhase::FirstContact) {
        foot_pose_rows.push_back({k, sf, false, 0.0, 0.0, row, static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, 1, idx_delta(k), nv);
        row += 1;
        foot_pose_rows.push_back({k, sf, true, 1.0 - opts.flat_cos_tol, kIpoptUnbounded, row,
                                  static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, 1, idx_delta(k), nv);
        row += 1;
        if (k == 0) {
          foot_vel_blocks.push_back({k, sf, false, row, static_cast<int>(jac_rows.size())});
          add_dense_subblock(row, kFloatingBaseTangentDim, idx_delta(k), nv);
          add_dense_subblock(row, kFloatingBaseTangentDim, idx_v(k), nv);
          row += kFloatingBaseTangentDim;
        }
      } else if (phase == ContactPhase::Stance) {
        foot_pose_rows.push_back({k, sf, false, 0.0, 0.0, row, static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, 1, idx_delta(k), nv);
        row += 1;
        foot_vel_blocks.push_back({k, sf, true, row, static_cast<int>(jac_rows.size())});
        add_dense_subblock(row, kStanceTangentialVelRows, idx_delta(k), nv);
        add_dense_subblock(row, kStanceTangentialVelRows, idx_v(k), nv);
        row += kStanceTangentialVelRows;
      }
    };
    for (int k = 0; k < N; ++k) {
      add_foot(k, left_c[static_cast<std::size_t>(k)], robot.left_sole_frame);
      add_foot(k, right_c[static_cast<std::size_t>(k)], robot.right_sole_frame);
    }

    if (opts.enable_self_collision && !robot.collision_pairs.empty()) {
      for (int k = 0; k < N; ++k) {
        if (lock_first_node && k == 0) continue;
        for (const auto& cp : robot.collision_pairs) {
          col_rows.push_back({k, cp.frame_a, cp.frame_b, cp.min_distance * cp.min_distance, row,
                              static_cast<int>(jac_rows.size())});
          add_dense_subblock(row, 1, idx_delta(k), nv);
          row += 1;
        }
      }
    }

    m_cons = row;
  }

  void fill_node_acc(const Eigen::Map<const Eigen::VectorXd>& xv, int k,
                     Eigen::VectorXd& dst) const {
    if (N <= 1) {
      dst.setZero();
      return;
    }
    const int ka = std::min(k, N - 2);
    dst.noalias() = (xv.segment(idx_v(ka + 1), nv) - xv.segment(idx_v(ka), nv)) / dt;
  }

  bool get_nlp_info(Ipopt::Index& n, Ipopt::Index& m, Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag, IndexStyleEnum& index_style) override {
    n = n_vars;
    m = m_cons;
    nnz_jac_g = static_cast<Ipopt::Index>(jac_rows.size());
    nnz_h_lag = 0;
    index_style = TNLP::C_STYLE;
    return true;
  }

  bool get_bounds_info(Ipopt::Index /*n*/, Ipopt::Number* x_l, Ipopt::Number* x_u,
                       Ipopt::Index /*m*/, Ipopt::Number* g_l, Ipopt::Number* g_u) override {
    const double inv_W0 = 1.0 / W0;
    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      const auto& qb = q_bar[ku];
      const int id = idx_delta(k);
      const int iv = idx_v(k);
      const int il = idx_wl(k);
      const int ir = idx_wr(k);

      for (int i = 0; i < 3; ++i) {
        x_l[id + i] = -opts.trust_region.base_pos_bound_m;
        x_u[id + i] = +opts.trust_region.base_pos_bound_m;
      }
      for (int i = 3; i < kFloatingBaseTangentDim; ++i) {
        x_l[id + i] = -opts.trust_region.base_rot_bound_rad;
        x_u[id + i] = +opts.trust_region.base_rot_bound_rad;
      }
      for (int i = 0; i < kFloatingBaseTangentDim; ++i) {
        x_l[iv + i] = -opts.trust_region.base_vel_bound;
        x_u[iv + i] = +opts.trust_region.base_vel_bound;
      }
      for (int j = 0; j < nj; ++j) {
        x_l[id + kFloatingBaseTangentDim + j] = robot.q_lower[j] - qb[kFloatingBaseConfigDim + j];
        x_u[id + kFloatingBaseTangentDim + j] = robot.q_upper[j] - qb[kFloatingBaseConfigDim + j];
        x_l[iv + kFloatingBaseTangentDim + j] = -robot.v_limit[j];
        x_u[iv + kFloatingBaseTangentDim + j] = +robot.v_limit[j];
      }

      auto set_wrench_bounds = [&](int iw, ContactPhase cp) {
        if (cp == ContactPhase::Swing) {
          for (int i = 0; i < kSpatialWrenchDim; ++i) {
            x_l[iw + i] = 0.0;
            x_u[iw + i] = 0.0;
          }
        } else {
          const double max_fz_bar = opts.max_normal_force * inv_W0;
          const double max_fxy_bar = robot.friction_mu * max_fz_bar;
          const double max_tau_bar = opts.trust_region.max_wrench_torque_nm * inv_W0;
          x_l[iw + 0] = -max_fxy_bar;
          x_u[iw + 0] = +max_fxy_bar;
          x_l[iw + 1] = -max_fxy_bar;
          x_u[iw + 1] = +max_fxy_bar;
          x_l[iw + 2] = 0.0;
          x_u[iw + 2] = max_fz_bar;
          for (int i = 3; i < kSpatialWrenchDim; ++i) {
            x_l[iw + i] = -max_tau_bar;
            x_u[iw + i] = +max_tau_bar;
          }
        }
      };
      set_wrench_bounds(il, left_c[ku]);
      set_wrench_bounds(ir, right_c[ku]);
    }

    if (lock_first_node) {
      for (int i = 0; i < nv; ++i) {
        x_l[idx_delta(0) + i] = locked_delta0[i];
        x_u[idx_delta(0) + i] = locked_delta0[i];
        x_l[idx_v(0) + i] = locked_v0[i];
        x_u[idx_v(0) + i] = locked_v0[i];
      }
    }

    for (const auto& kb : kin_blocks) {
      for (int i = 0; i < nv; ++i) {
        g_l[kb.row + i] = 0.0;
        g_u[kb.row + i] = 0.0;
      }
    }
    for (const auto& db : dyn_blocks) {
      for (int i = 0; i < kFloatingBaseTangentDim; ++i) {
        g_l[db.row + i] = 0.0;
        g_u[db.row + i] = 0.0;
      }
      for (int j = 0; j < nj; ++j) {
        const double tmax_bar = robot.tau_limit[j] * inv_W0;
        g_l[db.row + kFloatingBaseTangentDim + j] = -tmax_bar;
        g_u[db.row + kFloatingBaseTangentDim + j] = +tmax_bar;
      }
    }
    for (const auto& cb : cwc_blocks) {
      for (int i = 0; i < kCwcRowCount; ++i) {
        g_l[cb.row + i] = -kIpoptUnbounded;
        g_u[cb.row + i] = 0.0;
      }
    }
    for (const auto& pr : foot_pose_rows) {
      g_l[pr.row] = pr.lb;
      g_u[pr.row] = pr.ub;
    }
    for (const auto& vb : foot_vel_blocks) {
      const int nr = vb.skip_vz ? kStanceTangentialVelRows : kFloatingBaseTangentDim;
      for (int i = 0; i < nr; ++i) {
        g_l[vb.row + i] = 0.0;
        g_u[vb.row + i] = 0.0;
      }
    }
    for (const auto& cr : col_rows) {
      g_l[cr.row] = cr.dmin_sq;
      g_u[cr.row] = kIpoptUnbounded;
    }
    return true;
  }

  bool get_starting_point(Ipopt::Index n, bool init_x, Ipopt::Number* x, bool init_z,
                          Ipopt::Number* /*z_L*/, Ipopt::Number* /*z_U*/, Ipopt::Index /*m*/,
                          bool init_lambda, Ipopt::Number* /*lambda*/) override {
    if (init_z || init_lambda) return false;
    if (init_x) {
      Eigen::Map<Eigen::VectorXd>(x, n) = x_init;
    }
    return true;
  }

  bool eval_f(Ipopt::Index n, const Ipopt::Number* x, bool /*new_x*/,
              Ipopt::Number& obj_value) override {
    const Eigen::Map<const Eigen::VectorXd> xv(x, n);
    double cost = 0.0;
    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      dq_scratch.noalias() = xv.segment(idx_delta(k), nv) - delta_goal[ku];
      dv_scratch.noalias() = xv.segment(idx_v(k), nv) - v_ref[ku];
      fill_node_acc(xv, k, ak_scratch);
      da_scratch.noalias() = ak_scratch - a_ref[ku];
      const auto wl = xv.segment<kSpatialWrenchDim>(idx_wl(k));
      const auto wr = xv.segment<kSpatialWrenchDim>(idx_wr(k));

      cost += 0.5 * (dq_scratch.cwiseProduct(w_q_vec).dot(dq_scratch) +
                     dv_scratch.cwiseProduct(w_v_vec).dot(dv_scratch) +
                     da_scratch.cwiseProduct(w_a_vec).dot(da_scratch) +
                     wl.cwiseProduct(w_wbar_vec).dot(wl) + wr.cwiseProduct(w_wbar_vec).dot(wr));
    }
    obj_value = cost;
    return true;
  }

  bool eval_grad_f(Ipopt::Index n, const Ipopt::Number* x, bool /*new_x*/,
                   Ipopt::Number* grad_f) override {
    const Eigen::Map<const Eigen::VectorXd> xv(x, n);
    Eigen::Map<Eigen::VectorXd> grad(grad_f, n);
    grad.setZero();
    const double inv_dt = 1.0 / dt;
    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      dq_scratch.noalias() = xv.segment(idx_delta(k), nv) - delta_goal[ku];
      dv_scratch.noalias() = xv.segment(idx_v(k), nv) - v_ref[ku];
      grad.segment(idx_delta(k), nv).noalias() += w_q_vec.cwiseProduct(dq_scratch);
      grad.segment(idx_v(k), nv).noalias() += w_v_vec.cwiseProduct(dv_scratch);
      grad.segment<kSpatialWrenchDim>(idx_wl(k)).noalias() +=
          w_wbar_vec.cwiseProduct(xv.segment<kSpatialWrenchDim>(idx_wl(k)));
      grad.segment<kSpatialWrenchDim>(idx_wr(k)).noalias() +=
          w_wbar_vec.cwiseProduct(xv.segment<kSpatialWrenchDim>(idx_wr(k)));

      if (N > 1) {
        const int ka = std::min(k, N - 2);
        fill_node_acc(xv, k, ak_scratch);
        da_scratch.noalias() = ak_scratch - a_ref[ku];
        ga_scratch.noalias() = inv_dt * w_a_vec.cwiseProduct(da_scratch);
        grad.segment(idx_v(ka), nv) -= ga_scratch;
        grad.segment(idx_v(ka + 1), nv) += ga_scratch;
      }
    }
    return true;
  }

  bool eval_g(Ipopt::Index n, const Ipopt::Number* x, bool /*new_x*/, Ipopt::Index m,
              Ipopt::Number* g) override {
    const Eigen::Map<const Eigen::VectorXd> xv(x, n);
    Eigen::Map<Eigen::VectorXd> gv(g, m);
    gv.setZero();

    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      pinocchio::integrate(robot.model, q_bar[ku], xv.segment(idx_delta(k), nv), qs_scratch[ku]);
    }

    for (int k = 0; k < N - 1; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      step_scratch.noalias() = xv.segment(idx_v(k + 1), nv) * dt;
      pinocchio::integrate(robot.model, qs_scratch[ku], step_scratch, qpred_scratch);
      pinocchio::difference(robot.model, qpred_scratch, qs_scratch[ku + 1], def_scratch);
      gv.segment(kin_blocks[ku].row, nv) = def_scratch;
    }

    const double inv_W0 = 1.0 / W0;
    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      const auto& db = dyn_blocks[ku];
      fext_scratch[jid_l].setZero();
      fext_scratch[jid_r].setZero();
      if (db.l_active) {
        fext_scratch[jid_l] +=
            jMs_l.act(pinocchio::Force(W0 * xv.segment<kSpatialWrenchDim>(idx_wl(k))));
      }
      if (db.r_active) {
        fext_scratch[jid_r] +=
            jMs_r.act(pinocchio::Force(W0 * xv.segment<kSpatialWrenchDim>(idx_wr(k))));
      }
      fill_node_acc(xv, k, ak_scratch);
      pinocchio::rnea(robot.model, data, qs_scratch[ku], xv.segment(idx_v(k), nv), ak_scratch,
                      fext_scratch);
      gv.segment(db.row, nv).noalias() = inv_W0 * data.tau;
    }

    for (const auto& cb : cwc_blocks) {
      if (cb.is_left) {
        gv.segment<kCwcRowCount>(cb.row).noalias() =
            C_left * xv.segment<kSpatialWrenchDim>(idx_wl(cb.k));
      } else {
        gv.segment<kCwcRowCount>(cb.row).noalias() =
            C_right * xv.segment<kSpatialWrenchDim>(idx_wr(cb.k));
      }
    }

    std::size_t pose_idx = 0;
    std::size_t vel_idx = 0;
    std::size_t col_idx = 0;
    for (int k = 0; k < N; ++k) {
      const bool need_pose =
          (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) ||
          (col_idx < col_rows.size() && col_rows[col_idx].k == k);
      const bool need_vel = (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k);
      if (!need_pose && !need_vel) continue;

      const auto& qk = qs_scratch[static_cast<std::size_t>(k)];
      if (need_vel) {
        pinocchio::forwardKinematics(robot.model, data, qk, xv.segment(idx_v(k), nv));
      } else {
        pinocchio::forwardKinematics(robot.model, data, qk);
      }
      pinocchio::updateFramePlacements(robot.model, data);

      while (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) {
        const auto& pr = foot_pose_rows[pose_idx++];
        const auto& oMf = data.oMf[pr.sole_frame];
        gv[pr.row] = pr.is_rzz ? oMf.rotation()(2, 2) : oMf.translation().z();
      }
      while (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k) {
        const auto& vb = foot_vel_blocks[vel_idx++];
        const Eigen::Matrix<double, kFloatingBaseTangentDim, 1> nu =
            pinocchio::getFrameVelocity(robot.model, data, vb.sole_frame, pinocchio::LOCAL)
                .toVector();
        if (!vb.skip_vz) {
          gv.segment<kFloatingBaseTangentDim>(vb.row) = nu;
        } else {
          gv.segment<2>(vb.row) = nu.head<2>();
          gv.segment<3>(vb.row + 2) = nu.tail<3>();
        }
      }
      while (col_idx < col_rows.size() && col_rows[col_idx].k == k) {
        const auto& cr = col_rows[col_idx++];
        gv[cr.row] = (data.oMf[cr.fa].translation() - data.oMf[cr.fb].translation()).squaredNorm();
      }
    }
    return true;
  }

  bool eval_jac_g(Ipopt::Index n, const Ipopt::Number* x, bool /*new_x*/, Ipopt::Index /*m*/,
                  Ipopt::Index nele_jac, Ipopt::Index* iRow, Ipopt::Index* jCol,
                  Ipopt::Number* values) override {
    if (values == nullptr) {
      std::copy(jac_rows.begin(), jac_rows.end(), iRow);
      std::copy(jac_cols.begin(), jac_cols.end(), jCol);
      return true;
    }

    const Eigen::Map<const Eigen::VectorXd> xv(x, n);
    std::fill(values, values + nele_jac, 0.0);

    auto write_dense = [&](int offset, const Eigen::Ref<const Eigen::MatrixXd>& M) {
      int p = offset;
      for (Eigen::Index r = 0; r < M.rows(); ++r) {
        for (Eigen::Index c = 0; c < M.cols(); ++c) {
          values[p++] = M(r, c);
        }
      }
    };

    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      const auto dk = xv.segment(idx_delta(k), nv);
      pinocchio::integrate(robot.model, q_bar[ku], dk, qs_scratch[ku]);
      jint_scratch[ku].setZero();
      pinocchio::dIntegrate(robot.model, q_bar[ku], dk, jint_scratch[ku], pinocchio::ARG1);
    }

    for (int k = 0; k < N - 1; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      const auto& qk = qs_scratch[ku];
      const auto& qnext = qs_scratch[ku + 1];
      step_scratch.noalias() = xv.segment(idx_v(k + 1), nv) * dt;
      pinocchio::integrate(robot.model, qk, step_scratch, qpred_scratch);

      D0_scratch.setZero();
      D1_scratch.setZero();
      Kq_scratch.setZero();
      Kv_scratch.setZero();
      pinocchio::dDifference(robot.model, qpred_scratch, qnext, D0_scratch, pinocchio::ARG0);
      pinocchio::dDifference(robot.model, qpred_scratch, qnext, D1_scratch, pinocchio::ARG1);
      pinocchio::dIntegrate(robot.model, qk, step_scratch, Kq_scratch, pinocchio::ARG0);
      pinocchio::dIntegrate(robot.model, qk, step_scratch, Kv_scratch, pinocchio::ARG1);

      const Eigen::Matrix<double, kFloatingBaseTangentDim, kFloatingBaseTangentDim> J_dk =
          D0_scratch.topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>() *
          Kq_scratch.topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>() *
          jint_scratch[ku].topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>();
      const Eigen::Matrix<double, kFloatingBaseTangentDim, kFloatingBaseTangentDim> J_vk1 =
          dt * (D0_scratch.topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>() *
                Kv_scratch.topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>());
      const Eigen::Matrix<double, kFloatingBaseTangentDim, kFloatingBaseTangentDim> J_dk1 =
          D1_scratch.topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>() *
          jint_scratch[ku + 1].topLeftCorner<kFloatingBaseTangentDim, kFloatingBaseTangentDim>();

      constexpr int kBaseBlockSize = kFloatingBaseTangentDim * kFloatingBaseTangentDim;
      int off = kin_blocks[ku].val_offset;
      write_dense(off, J_dk);
      off += kBaseBlockSize;
      write_dense(off, J_vk1);
      off += kBaseBlockSize;
      write_dense(off, J_dk1);
      off += kBaseBlockSize;
      for (int j = 0; j < nj; ++j) {
        values[off++] = -1.0;
        values[off++] = -dt;
        values[off++] = +1.0;
      }
    }

    const double inv_W0 = 1.0 / W0;
    const double inv_dt = 1.0 / dt;

    for (int k = 0; k < N; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      const auto& db = dyn_blocks[ku];
      const auto& qk = qs_scratch[ku];
      const auto& Jik = jint_scratch[ku];

      fext_scratch[jid_l].setZero();
      fext_scratch[jid_r].setZero();
      if (db.l_active) {
        fext_scratch[jid_l] +=
            jMs_l.act(pinocchio::Force(W0 * xv.segment<kSpatialWrenchDim>(idx_wl(k))));
      }
      if (db.r_active) {
        fext_scratch[jid_r] +=
            jMs_r.act(pinocchio::Force(W0 * xv.segment<kSpatialWrenchDim>(idx_wr(k))));
      }

      fill_node_acc(xv, k, ak_scratch);
      drnea_dq_scratch.setZero();
      drnea_dv_scratch.setZero();
      drnea_da_scratch.setZero();
      pinocchio::computeRNEADerivatives(robot.model, data, qk, xv.segment(idx_v(k), nv), ak_scratch,
                                        fext_scratch, drnea_dq_scratch, drnea_dv_scratch,
                                        drnea_da_scratch);
      drnea_da_scratch.triangularView<Eigen::StrictlyLower>() =
          drnea_da_scratch.transpose().triangularView<Eigen::StrictlyLower>();

      d_delta_dyn_scratch.noalias() = inv_W0 * (drnea_dq_scratch * Jik);
      int off = db.val_offset;
      write_dense(off, d_delta_dyn_scratch);
      off += nv * nv;

      if (N == 1) {
        dvk_dyn_scratch.noalias() = inv_W0 * drnea_dv_scratch;
        write_dense(off, dvk_dyn_scratch);
        off += nv * nv;
      } else if (k < N - 1) {
        dvk_dyn_scratch.noalias() = inv_W0 * (drnea_dv_scratch - inv_dt * drnea_da_scratch);
        dvk1_dyn_scratch.noalias() = (inv_W0 * inv_dt) * drnea_da_scratch;
        write_dense(off, dvk_dyn_scratch);
        off += nv * nv;
        write_dense(off, dvk1_dyn_scratch);
        off += nv * nv;
      } else {
        dvk_dyn_scratch.noalias() = (-inv_W0 * inv_dt) * drnea_da_scratch;
        dvk1_dyn_scratch.noalias() = inv_W0 * (drnea_dv_scratch + inv_dt * drnea_da_scratch);
        write_dense(off, dvk_dyn_scratch);
        off += nv * nv;
        write_dense(off, dvk1_dyn_scratch);
        off += nv * nv;
      }

      if (db.l_active || db.r_active) {
        pinocchio::computeJointJacobians(robot.model, data, qk);
        if (db.l_active) {
          Jl_loc_scratch.setZero();
          pinocchio::getFrameJacobian(robot.model, data, robot.left_sole_frame, pinocchio::LOCAL,
                                      Jl_loc_scratch);
          neg_J_T_scratch.noalias() = -Jl_loc_scratch.transpose();
          write_dense(off, neg_J_T_scratch);
          off += nv * kSpatialWrenchDim;
        }
        if (db.r_active) {
          Jr_loc_scratch.setZero();
          pinocchio::getFrameJacobian(robot.model, data, robot.right_sole_frame, pinocchio::LOCAL,
                                      Jr_loc_scratch);
          neg_J_T_scratch.noalias() = -Jr_loc_scratch.transpose();
          write_dense(off, neg_J_T_scratch);
          off += nv * kSpatialWrenchDim;
        }
      }
    }

    for (const auto& cb : cwc_blocks) {
      write_dense(cb.val_offset, cb.is_left ? Eigen::Ref<const Eigen::MatrixXd>(C_left)
                                            : Eigen::Ref<const Eigen::MatrixXd>(C_right));
    }

    std::size_t pose_idx = 0;
    std::size_t vel_idx = 0;
    std::size_t col_idx = 0;
    for (int k = 0; k < N; ++k) {
      const bool need_pose =
          (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) ||
          (col_idx < col_rows.size() && col_rows[col_idx].k == k);
      const bool need_vel = (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k);
      if (!need_pose && !need_vel) continue;

      const auto ku = static_cast<std::size_t>(k);
      const auto& qk = qs_scratch[ku];
      const auto& Jik = jint_scratch[ku];
      if (need_vel) {
        pinocchio::computeForwardKinematicsDerivatives(robot.model, data, qk,
                                                       xv.segment(idx_v(k), nv), zero_a);
      }
      pinocchio::computeJointJacobians(robot.model, data, qk);
      pinocchio::updateFramePlacements(robot.model, data);

      while (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) {
        const auto& pr = foot_pose_rows[pose_idx++];
        J6a_scratch.setZero();
        pinocchio::getFrameJacobian(robot.model, data, pr.sole_frame,
                                    pinocchio::LOCAL_WORLD_ALIGNED, J6a_scratch);
        if (!pr.is_rzz) {
          row_grad_scratch.noalias() = J6a_scratch.row(2) * Jik;
        } else {
          const Eigen::Vector3d n_w = data.oMf[pr.sole_frame].rotation().col(2);
          const Eigen::RowVector3d n_cross_ez(n_w.y(), -n_w.x(), 0.0);
          row_grad_scratch.noalias() = (n_cross_ez * J6a_scratch.bottomRows<3>()) * Jik;
        }
        write_dense(pr.val_offset, row_grad_scratch);
      }

      while (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k) {
        const auto& vb = foot_vel_blocks[vel_idx++];
        dv_dq_scratch.setZero();
        dv_dv_scratch.setZero();
        pinocchio::getFrameVelocityDerivatives(robot.model, data, vb.sole_frame, pinocchio::LOCAL,
                                               dv_dq_scratch, dv_dv_scratch);
        d_delta_vel_scratch.noalias() = dv_dq_scratch * Jik;
        if (!vb.skip_vz) {
          write_dense(vb.val_offset, d_delta_vel_scratch);
          write_dense(vb.val_offset + kFloatingBaseTangentDim * nv, dv_dv_scratch);
        } else {
          d_delta5_scratch.topRows<2>() = d_delta_vel_scratch.topRows<2>();
          d_delta5_scratch.bottomRows<3>() = d_delta_vel_scratch.bottomRows<3>();
          dv_dv5_scratch.topRows<2>() = dv_dv_scratch.topRows<2>();
          dv_dv5_scratch.bottomRows<3>() = dv_dv_scratch.bottomRows<3>();
          write_dense(vb.val_offset, d_delta5_scratch);
          write_dense(vb.val_offset + kStanceTangentialVelRows * nv, dv_dv5_scratch);
        }
      }

      while (col_idx < col_rows.size() && col_rows[col_idx].k == k) {
        const auto& cr = col_rows[col_idx++];
        J6a_scratch.setZero();
        J6b_scratch.setZero();
        pinocchio::getFrameJacobian(robot.model, data, cr.fa, pinocchio::LOCAL_WORLD_ALIGNED,
                                    J6a_scratch);
        pinocchio::getFrameJacobian(robot.model, data, cr.fb, pinocchio::LOCAL_WORLD_ALIGNED,
                                    J6b_scratch);
        const Eigen::RowVector3d diff =
            2.0 * (data.oMf[cr.fa].translation() - data.oMf[cr.fb].translation()).transpose();
        row_grad_scratch.noalias() =
            (diff * (J6a_scratch.topRows<3>() - J6b_scratch.topRows<3>())) * Jik;
        write_dense(cr.val_offset, row_grad_scratch);
      }
    }
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn status, Ipopt::Index n, const Ipopt::Number* x,
                         const Ipopt::Number* /*z_L*/, const Ipopt::Number* /*z_U*/,
                         Ipopt::Index /*m*/, const Ipopt::Number* /*g*/,
                         const Ipopt::Number* /*lambda*/, Ipopt::Number /*obj_value*/,
                         const Ipopt::IpoptData* /*ip_data*/,
                         Ipopt::IpoptCalculatedQuantities* /*ip_cq*/) override {
    x_sol = Eigen::Map<const Eigen::VectorXd>(x, n);
    converged = (status == Ipopt::SUCCESS || status == Ipopt::STOP_AT_ACCEPTABLE_POINT);
  }
};

}  // namespace

double check_kdto_jacobian_fd(const RobotSpec& robot, const KtoTrajectory& kto,
                              const IdQpTrajectory& id, const FootContactSchedule& contacts,
                              const KdtoOptions& opts) {
  opts.validate();
  const std::size_t T = kto.q_pin.size();
  const double dt = 1.0 / std::max(kto.fps, kMinFpsFloor);
  const int nv = robot.model.nv;
  std::vector<Eigen::VectorXd> dg(T, Eigen::VectorXd::Zero(nv));
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(nv);

  KdtoWindowProblem prob(robot, kto.q_pin, dg, kto.v, id.a, id.w_l, id.w_r, contacts.left,
                         contacts.right, dt, opts, false, zero, zero);

  Eigen::VectorXd x = prob.x_init;
  for (Eigen::Index i = 0; i < x.size(); ++i) {
    x[i] += 0.012 * std::sin(0.29 * static_cast<double>(i + 1));
  }

  const int n = prob.n_vars;
  const int m = prob.m_cons;
  const int nnz = static_cast<int>(prob.jac_rows.size());
  std::vector<Ipopt::Index> rows(static_cast<std::size_t>(nnz));
  std::vector<Ipopt::Index> cols(static_cast<std::size_t>(nnz));
  std::vector<double> vals(static_cast<std::size_t>(nnz), 0.0);
  prob.eval_jac_g(n, nullptr, true, m, nnz, rows.data(), cols.data(), nullptr);
  prob.eval_jac_g(n, x.data(), true, m, nnz, nullptr, nullptr, vals.data());

  Eigen::MatrixXd J_ana = Eigen::MatrixXd::Zero(m, n);
  for (int idx = 0; idx < nnz; ++idx) {
    J_ana(rows[static_cast<std::size_t>(idx)], cols[static_cast<std::size_t>(idx)]) +=
        vals[static_cast<std::size_t>(idx)];
  }

  Eigen::MatrixXd J_fd = Eigen::MatrixXd::Zero(m, n);
  Eigen::VectorXd gp(m);
  Eigen::VectorXd gm(m);
  constexpr double kFdEps = 1e-6;
  for (int j = 0; j < n; ++j) {
    Eigen::VectorXd xp = x;
    Eigen::VectorXd xm = x;
    xp[j] += kFdEps;
    xm[j] -= kFdEps;
    prob.eval_g(n, xp.data(), true, m, gp.data());
    prob.eval_g(n, xm.data(), true, m, gm.data());
    J_fd.col(j) = (gp - gm) / (2.0 * kFdEps);
  }
  return (J_ana - J_fd).lpNorm<Eigen::Infinity>();
}

KdtoMetrics evaluate_kdto_metrics(const RobotSpec& robot, const KdtoTrajectory& traj,
                                  const FootContactSchedule& contacts, double solve_seconds) {
  KdtoMetrics m;
  m.solve_seconds = solve_seconds;
  const std::size_t T = traj.q_pin.size();
  if (T == 0) return m;

  const double dt = 1.0 / std::max(traj.fps, kMinFpsFloor);
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  pinocchio::Data data(robot.model);
  m.min_foot_z_m = std::numeric_limits<double>::infinity();
  m.min_collision_margin_m = std::numeric_limits<double>::infinity();

  const auto C_left = build_cwc_matrix(robot.left_foot_box.half_length_x,
                                       robot.left_foot_box.half_width_y, robot.friction_mu);
  const auto C_right = build_cwc_matrix(robot.right_foot_box.half_length_x,
                                        robot.right_foot_box.half_width_y, robot.friction_mu);
  const pinocchio::JointIndex jid_l = robot.model.frames[robot.left_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_l = robot.model.frames[robot.left_sole_frame].placement;
  const pinocchio::JointIndex jid_r = robot.model.frames[robot.right_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_r = robot.model.frames[robot.right_sole_frame].placement;
  std::vector<pinocchio::Force> fext(static_cast<std::size_t>(robot.model.njoints),
                                     pinocchio::Force::Zero());

  for (std::size_t k = 0; k < T; ++k) {
    const auto& qk = traj.q_pin[k];
    const auto& vk = traj.v[k];
    const auto& ak = traj.a[k];
    const auto& tk = traj.tau_j[k];
    const auto& wl = traj.w_l[k];
    const auto& wr = traj.w_r[k];

    if (k + 1 < T) {
      const Eigen::VectorXd dv = traj.v[k + 1] - vk - dt * ak;
      m.max_vel_defect = std::max(m.max_vel_defect, dv.lpNorm<Eigen::Infinity>());
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, traj.v[k + 1] * dt);
      const Eigen::VectorXd dq = pinocchio::difference(robot.model, qpred, traj.q_pin[k + 1]);
      m.max_kin_defect = std::max(m.max_kin_defect, dq.lpNorm<Eigen::Infinity>());
    }

    for (int j = 0; j < nj; ++j) {
      const double qj = qk[kFloatingBaseConfigDim + j];
      m.max_pos_limit_violation =
          std::max({m.max_pos_limit_violation, robot.q_lower[j] - qj, qj - robot.q_upper[j]});
      m.max_vel_limit_violation = std::max(
          m.max_vel_limit_violation, std::abs(vk[kFloatingBaseTangentDim + j]) - robot.v_limit[j]);
      const double tj = std::abs(tk[j]);
      m.max_torque_violation = std::max(m.max_torque_violation, tj - robot.tau_limit[j]);
      if (robot.tau_limit[j] > 1e-6) {
        m.max_torque_ratio = std::max(m.max_torque_ratio, tj / robot.tau_limit[j]);
      }
    }

    fext[jid_l].setZero();
    fext[jid_r].setZero();
    if (contacts.left[k] != ContactPhase::Swing) {
      fext[jid_l] += jMs_l.act(pinocchio::Force(wl));
      m.max_cwc_violation = std::max(m.max_cwc_violation, max_cwc_violation(wl, C_left));
    } else {
      m.max_swing_wrench = std::max(m.max_swing_wrench, wl.lpNorm<Eigen::Infinity>());
    }
    if (contacts.right[k] != ContactPhase::Swing) {
      fext[jid_r] += jMs_r.act(pinocchio::Force(wr));
      m.max_cwc_violation = std::max(m.max_cwc_violation, max_cwc_violation(wr, C_right));
    } else {
      m.max_swing_wrench = std::max(m.max_swing_wrench, wr.lpNorm<Eigen::Infinity>());
    }

    Eigen::VectorXd eom = pinocchio::rnea(robot.model, data, qk, vk, ak, fext);
    eom.tail(nj) -= tk;
    m.max_eom_residual = std::max(m.max_eom_residual, eom.lpNorm<Eigen::Infinity>());

    pinocchio::forwardKinematics(robot.model, data, qk, vk);
    pinocchio::updateFramePlacements(robot.model, data);

    auto check_foot = [&](ContactPhase phase, pinocchio::FrameIndex sf) {
      const auto& oMf = data.oMf[sf];
      m.min_foot_z_m = std::min(m.min_foot_z_m, oMf.translation().z());
      if (phase == ContactPhase::Stance) {
        const auto nu = pinocchio::getFrameVelocity(robot.model, data, sf, pinocchio::LOCAL);
        m.max_stance_slip_mps = std::max(m.max_stance_slip_mps, nu.linear().head<2>().norm());
        m.max_stance_omega_rps = std::max(m.max_stance_omega_rps, nu.angular().norm());
      }
    };
    check_foot(contacts.left[k], robot.left_sole_frame);
    check_foot(contacts.right[k], robot.right_sole_frame);

    for (const auto& cp : robot.collision_pairs) {
      const double dist =
          (data.oMf[cp.frame_a].translation() - data.oMf[cp.frame_b].translation()).norm();
      m.min_collision_margin_m = std::min(m.min_collision_margin_m, dist - cp.min_distance);
    }
  }
  if (!std::isfinite(m.min_collision_margin_m)) m.min_collision_margin_m = 0.0;
  return m;
}

KdtoTrajectory solve_stage2c_kdto(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_ik,
                                  const KtoTrajectory& kto, const IdQpTrajectory& id,
                                  const FootContactSchedule& contacts, const KdtoOptions& opts,
                                  StageObserver* observer) {
  opts.validate();
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = kto.q_pin.size();
  if (T == 0) throw std::invalid_argument("solve_stage2c_kdto: empty trajectory");
  if (observer) observer->on_stage_begin("kdto", T);

  const double dt = 1.0 / std::max(kto.fps, kMinFpsFloor);
  const int nv = robot.model.nv;
  const int nj = nv - kFloatingBaseTangentDim;
  const double W0 = compute_robot_weight_scale(robot.model);

  std::vector<Eigen::VectorXd> delta_goal_all(T, Eigen::VectorXd::Zero(nv));
  if (q_ik.size() == T) {
    for (std::size_t k = 0; k < T; ++k) {
      delta_goal_all[k] =
          opts.ik_goal_blend * pinocchio::difference(robot.model, kto.q_pin[k], q_ik[k]);
    }
  }

  KdtoTrajectory out;
  out.fps = kto.fps;
  out.q_pin = kto.q_pin;
  out.v = kto.v;
  out.a = id.a;
  out.tau_j = id.tau_j;
  out.w_l = id.w_l;
  out.w_r = id.w_r;

  const std::size_t W = std::max(opts.min_window_size, opts.window_size);
  const std::size_t O = std::min(opts.window_overlap, W / 2);
  const std::size_t stride = W - O;

  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  app->Options()->SetIntegerValue("print_level", 0);
  app->Options()->SetStringValue("sb", "yes");
  app->Options()->SetStringValue("linear_solver", "mumps");
  app->Options()->SetStringValue("hessian_approximation", "limited-memory");
  app->Options()->SetIntegerValue("limited_memory_max_history", opts.ipopt.lbfgs_history);
  app->Options()->SetIntegerValue("max_iter", opts.max_iter);
  app->Options()->SetNumericValue("tol", opts.ipopt_tol);
  app->Options()->SetNumericValue("acceptable_tol", opts.ipopt.acceptable_tol);
  app->Options()->SetNumericValue("acceptable_constr_viol_tol",
                                  opts.ipopt.acceptable_constr_viol_tol);
  app->Options()->SetNumericValue("acceptable_dual_inf_tol", opts.ipopt.acceptable_dual_inf_tol);
  app->Options()->SetNumericValue("acceptable_compl_inf_tol", opts.ipopt.acceptable_compl_inf_tol);
  app->Options()->SetNumericValue("acceptable_obj_change_tol",
                                  opts.ipopt.acceptable_obj_change_tol);
  app->Options()->SetIntegerValue("acceptable_iter", opts.ipopt.acceptable_iter);
  app->Options()->SetStringValue("mu_strategy", "adaptive");
  if (app->Initialize() != Ipopt::Solve_Succeeded) {
    throw std::runtime_error("Failed to initialize IPOPT for Stage 2C KDTO");
  }

  std::size_t s = 0;
  int win_count = 0;
  bool all_ok = true;
  while (s < T) {
    std::size_t e = std::min(T, s + W);
    if (T - e > 0 && T - e < O + opts.tail_merge_extra) e = T;
    const std::size_t len = e - s;

    const std::span<const Eigen::VectorXd> qb_w(kto.q_pin.data() + s, len);
    const std::span<const Eigen::VectorXd> dg_w(delta_goal_all.data() + s, len);
    const std::span<const Eigen::VectorXd> vr_w(kto.v.data() + s, len);
    const std::span<const Eigen::VectorXd> ar_w(id.a.data() + s, len);
    const std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wli_w(id.w_l.data() + s,
                                                                             len);
    const std::span<const Eigen::Matrix<double, kSpatialWrenchDim, 1>> wri_w(id.w_r.data() + s,
                                                                             len);
    const std::span<const ContactPhase> lc_w(contacts.left.data() + s, len);
    const std::span<const ContactPhase> rc_w(contacts.right.data() + s, len);

    const bool lock0 = (s > 0);
    Eigen::VectorXd d0 = Eigen::VectorXd::Zero(nv);
    Eigen::VectorXd v0 = Eigen::VectorXd::Zero(nv);
    if (lock0) {
      d0 = pinocchio::difference(robot.model, qb_w[0], out.q_pin[s]);
      v0 = out.v[s];
    }

    auto* raw_nlp = new KdtoWindowProblem(robot, qb_w, dg_w, vr_w, ar_w, wli_w, wri_w, lc_w, rc_w,
                                          dt, opts, lock0, d0, v0);
    if (s > 0) {
      const double inv_W0 = 1.0 / W0;
      for (std::size_t i = 0; i < std::min(len, O); ++i) {
        const int ii = static_cast<int>(i);
        raw_nlp->x_init.segment(raw_nlp->idx_delta(ii), nv) =
            pinocchio::difference(robot.model, qb_w[i], out.q_pin[s + i]);
        raw_nlp->x_init.segment(raw_nlp->idx_v(ii), nv) = out.v[s + i];
        raw_nlp->x_init.segment<kSpatialWrenchDim>(raw_nlp->idx_wl(ii)) = out.w_l[s + i] * inv_W0;
        raw_nlp->x_init.segment<kSpatialWrenchDim>(raw_nlp->idx_wr(ii)) = out.w_r[s + i] * inv_W0;
      }
    }

    Ipopt::SmartPtr<Ipopt::TNLP> nlp = raw_nlp;
    const Ipopt::ApplicationReturnStatus status = app->OptimizeTNLP(nlp);
    const bool win_ok =
        (status == Ipopt::Solve_Succeeded || status == Ipopt::Solved_To_Acceptable_Level);
    if (!win_ok) all_ok = false;
    if (observer) observer->on_window_complete("kdto", win_count, s, e, win_ok);
    ++win_count;

    for (std::size_t i = 0; i < len; ++i) {
      const int ii = static_cast<int>(i);
      out.q_pin[s + i] = pinocchio::integrate(robot.model, qb_w[i],
                                              raw_nlp->x_sol.segment(raw_nlp->idx_delta(ii), nv));
      out.v[s + i] = raw_nlp->x_sol.segment(raw_nlp->idx_v(ii), nv);
      out.w_l[s + i] = W0 * raw_nlp->x_sol.segment<kSpatialWrenchDim>(raw_nlp->idx_wl(ii));
      out.w_r[s + i] = W0 * raw_nlp->x_sol.segment<kSpatialWrenchDim>(raw_nlp->idx_wr(ii));
    }

    if (e == T) break;
    s += stride;
  }

  for (std::size_t k = 0; k + 1 < T; ++k) {
    out.a[k] = (out.v[k + 1] - out.v[k]) / dt;
  }
  if (T >= 2) {
    out.a[T - 1] = out.a[T - 2];
  } else {
    out.a[0].setZero();
  }

  pinocchio::Data rnea_data(robot.model);
  const pinocchio::JointIndex jid_l = robot.model.frames[robot.left_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_l = robot.model.frames[robot.left_sole_frame].placement;
  const pinocchio::JointIndex jid_r = robot.model.frames[robot.right_sole_frame].parentJoint;
  const pinocchio::SE3 jMs_r = robot.model.frames[robot.right_sole_frame].placement;
  std::vector<pinocchio::Force> fext(static_cast<std::size_t>(robot.model.njoints),
                                     pinocchio::Force::Zero());

  for (std::size_t k = 0; k < T; ++k) {
    fext[jid_l].setZero();
    fext[jid_r].setZero();
    if (contacts.left[k] != ContactPhase::Swing) {
      fext[jid_l] += jMs_l.act(pinocchio::Force(out.w_l[k]));
    }
    if (contacts.right[k] != ContactPhase::Swing) {
      fext[jid_r] += jMs_r.act(pinocchio::Force(out.w_r[k]));
    }
    const Eigen::VectorXd& full_tau =
        pinocchio::rnea(robot.model, rnea_data, out.q_pin[k], out.v[k], out.a[k], fext);
    out.tau_j[k] = full_tau.tail(nj);
  }

  out.q_htmr.resize(static_cast<Eigen::Index>(T), kFloatingBaseConfigDim + nj);
  for (std::size_t k = 0; k < T; ++k) {
    robot.write_htmr_q_row(out.q_pin[k], out.q_htmr, static_cast<Eigen::Index>(k));
  }

  const double secs =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  out.metrics = evaluate_kdto_metrics(robot, out, contacts, secs);
  out.metrics.windows_solved = win_count;
  if (!all_ok && out.metrics.max_eom_residual < opts.primal_accept_eom_tol &&
      out.metrics.max_kin_defect < opts.primal_accept_kin_tol &&
      out.metrics.max_cwc_violation < opts.primal_accept_cwc_tol &&
      out.metrics.max_torque_violation < opts.primal_accept_torque_tol) {
    all_ok = true;
  }
  out.metrics.all_converged = all_ok;
  if (observer) observer->on_stage_end("kdto", secs);
  return out;
}

}  // namespace htmr::spark
