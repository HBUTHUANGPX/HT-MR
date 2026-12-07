#include "kto.hpp"
#include <coin-or/IpIpoptApplication.hpp>
#include <coin-or/IpTNLP.hpp>
#include <pinocchio/spatial.hpp>
#include <pinocchio/algorithm/frames-derivatives.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics-derivatives.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace htmr::spark {
namespace {

constexpr double kInf = 1e19;

struct KtoWindowProblem final : public Ipopt::TNLP {
  const RobotSpec& robot;
  const std::vector<Eigen::VectorXd>& q_bar;
  const std::vector<Eigen::VectorXd>& v_ref;
  const std::vector<ContactPhase>& left_c;
  const std::vector<ContactPhase>& right_c;
  double dt;
  KtoOptions opts;
  bool lock_first_node;
  Eigen::VectorXd locked_delta0;
  Eigen::VectorXd locked_v0;

  int N = 0;
  int nv = 0;
  int nj = 0;
  int n_vars = 0;
  int m_cons = 0;

  Eigen::VectorXd w_q_vec;
  Eigen::VectorXd w_v_vec;
  Eigen::VectorXd w_a_vec;

  // Sparsity pattern in C-style 0-based triplets, plus block offsets.
  std::vector<Ipopt::Index> jac_rows;
  std::vector<Ipopt::Index> jac_cols;

  struct KinBlock {
    int row = 0;
    int val_offset = 0;
  };
  struct FootPoseRow {
    int k = 0;
    pinocchio::FrameIndex sole_frame = 0;
    bool is_rzz = false;  // false -> p_z, true -> R_zz
    double lb = 0.0;
    double ub = 0.0;
    int row = 0;
    int val_offset = 0;
  };
  struct FootVelBlock {
    int k = 0;
    pinocchio::FrameIndex sole_frame = 0;
    bool skip_vz = false;  // true in Stance when p_z == 0 is enforced directly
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
  std::vector<FootPoseRow> foot_pose_rows;
  std::vector<FootVelBlock> foot_vel_blocks;
  std::vector<ColRow> col_rows;

  Eigen::VectorXd x_init;
  Eigen::VectorXd x_sol;
  bool converged = false;

  mutable pinocchio::Data data;

  int idx_delta(int k) const { return k * (2 * nv); }
  int idx_v(int k) const { return k * (2 * nv) + nv; }

  KtoWindowProblem(const RobotSpec& r,
                   const std::vector<Eigen::VectorXd>& qb,
                   const std::vector<Eigen::VectorXd>& vr,
                   const std::vector<ContactPhase>& lc,
                   const std::vector<ContactPhase>& rc,
                   double dt_in,
                   const KtoOptions& o,
                   bool lock0,
                   const Eigen::VectorXd& d0,
                   const Eigen::VectorXd& v0)
      : robot(r),
        q_bar(qb),
        v_ref(vr),
        left_c(lc),
        right_c(rc),
        dt(dt_in),
        opts(o),
        lock_first_node(lock0),
        locked_delta0(d0),
        locked_v0(v0),
        data(r.model) {
    N = static_cast<int>(q_bar.size());
    nv = robot.model.nv;
    nj = nv - 6;
    n_vars = N * 2 * nv;

    w_q_vec.resize(nv);
    w_q_vec.head<3>().setConstant(opts.w_base_pos);
    w_q_vec.segment<3>(3).setConstant(opts.w_base_rot);
    w_q_vec.tail(nj).setConstant(opts.w_joint_pos);

    w_v_vec.resize(nv);
    w_v_vec.head<6>().setConstant(opts.w_base_vel);
    w_v_vec.tail(nj).setConstant(opts.w_joint_vel);

    w_a_vec.resize(nv);
    w_a_vec.head<6>().setConstant(opts.w_base_acc);
    w_a_vec.tail(nj).setConstant(opts.w_joint_acc);

    x_init = Eigen::VectorXd::Zero(n_vars);
    for (int k = 0; k < N; ++k) {
      x_init.segment(idx_v(k), nv) = v_ref[static_cast<std::size_t>(k)];
      for (int j = 0; j < nj; ++j) {
        x_init[idx_v(k) + 6 + j] =
            std::clamp(x_init[idx_v(k) + 6 + j], -robot.v_limit[j], robot.v_limit[j]);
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
    // 1. Manifold semi-implicit kinematics (Eq. 11b)
    kin_blocks.resize(std::max(0, N - 1));
    for (int k = 0; k < N - 1; ++k) {
      kin_blocks[static_cast<std::size_t>(k)] = {row, static_cast<int>(jac_rows.size())};
      // Floating base 6 rows: delta_b[k] (6), v_b[k+1] (6), delta_b[k+1] (6)
      add_dense_subblock(row, 6, idx_delta(k), 6);
      add_dense_subblock(row, 6, idx_v(k + 1), 6);
      add_dense_subblock(row, 6, idx_delta(k + 1), 6);
      // Actuated joints nj rows: linear 3 nonzeros per joint
      for (int j = 0; j < nj; ++j) {
        const int rj = row + 6 + j;
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_delta(k) + 6 + j);
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_v(k + 1) + 6 + j);
        jac_rows.push_back(rj);
        jac_cols.push_back(idx_delta(k + 1) + 6 + j);
      }
      row += nv;
    }

    // 2. Foot contact constraints (Eq. 12a-c)
    auto add_foot = [&](int k, ContactPhase phase, pinocchio::FrameIndex sf) {
      if (lock_first_node && k == 0) return;  // already fixed at boundary
      if (phase == ContactPhase::Swing) {
        FootPoseRow pr{k, sf, false, opts.swing_min_z, kInf, row,
                       static_cast<int>(jac_rows.size())};
        add_dense_subblock(row, 1, idx_delta(k), nv);
        foot_pose_rows.push_back(pr);
        row += 1;
      } else if (phase == ContactPhase::FirstContact) {
        // p_z == 0
        FootPoseRow pz{k, sf, false, 0.0, 0.0, row, static_cast<int>(jac_rows.size())};
        add_dense_subblock(row, 1, idx_delta(k), nv);
        foot_pose_rows.push_back(pz);
        row += 1;
        // R_zz >= 1 - flat_cos_tol
        FootPoseRow rz{k, sf, true, 1.0 - opts.flat_cos_tol, kInf, row,
                       static_cast<int>(jac_rows.size())};
        add_dense_subblock(row, 1, idx_delta(k), nv);
        foot_pose_rows.push_back(rz);
        row += 1;
        // At k == 0 (no k=-1 predecessor), also zero initial foot velocity
        if (k == 0) {
          FootVelBlock vb{k, sf, false, row, static_cast<int>(jac_rows.size())};
          add_dense_subblock(row, 6, idx_delta(k), nv);
          add_dense_subblock(row, 6, idx_v(k), nv);
          foot_vel_blocks.push_back(vb);
          row += 6;
        }
      } else if (phase == ContactPhase::Stance) {
        // Exact holonomic ground height p_z == 0 (eliminates O(dt^2) vertical Euler sagitta drift)
        FootPoseRow pz{k, sf, false, 0.0, 0.0, row, static_cast<int>(jac_rows.size())};
        add_dense_subblock(row, 1, idx_delta(k), nv);
        foot_pose_rows.push_back(pz);
        row += 1;
        // Zero tangential & angular velocity (vx, vy, wx, wy, wz) == 0 in sole frame (5 rows)
        FootVelBlock vb{k, sf, true, row, static_cast<int>(jac_rows.size())};
        add_dense_subblock(row, 5, idx_delta(k), nv);
        add_dense_subblock(row, 5, idx_v(k), nv);
        foot_vel_blocks.push_back(vb);
        row += 5;
      }
    };

    for (int k = 0; k < N; ++k) {
      add_foot(k, left_c[static_cast<std::size_t>(k)], robot.left_sole_frame);
      add_foot(k, right_c[static_cast<std::size_t>(k)], robot.right_sole_frame);
    }

    // 3. Self-collision constraints (Eq. 13)
    if (opts.enable_self_collision && !robot.collision_pairs.empty()) {
      for (int k = 0; k < N; ++k) {
        if (lock_first_node && k == 0) continue;
        for (const auto& cp : robot.collision_pairs) {
          ColRow cr{k, cp.frame_a, cp.frame_b, cp.min_distance * cp.min_distance, row,
                    static_cast<int>(jac_rows.size())};
          add_dense_subblock(row, 1, idx_delta(k), nv);
          col_rows.push_back(cr);
          row += 1;
        }
      }
    }

    m_cons = row;
  }

  bool get_nlp_info(Ipopt::Index& n,
                    Ipopt::Index& m,
                    Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag,
                    IndexStyleEnum& index_style) override {
    n = n_vars;
    m = m_cons;
    nnz_jac_g = static_cast<Ipopt::Index>(jac_rows.size());
    nnz_h_lag = 0;
    index_style = TNLP::C_STYLE;
    return true;
  }

  bool get_bounds_info(Ipopt::Index /*n*/,
                       Ipopt::Number* x_l,
                       Ipopt::Number* x_u,
                       Ipopt::Index /*m*/,
                       Ipopt::Number* g_l,
                       Ipopt::Number* g_u) override {
    for (int k = 0; k < N; ++k) {
      const auto& qb = q_bar[static_cast<std::size_t>(k)];
      const int id = idx_delta(k);
      const int iv = idx_v(k);
      // Floating base delta & v bounds (generous physical trust region)
      for (int i = 0; i < 3; ++i) {
        x_l[id + i] = -1.5;
        x_u[id + i] = +1.5;
      }
      for (int i = 3; i < 6; ++i) {
        x_l[id + i] = -2.0;
        x_u[id + i] = +2.0;
      }
      for (int i = 0; i < 6; ++i) {
        x_l[iv + i] = -25.0;
        x_u[iv + i] = +25.0;
      }
      // Joint position & velocity bounds (Eq. 14)
      for (int j = 0; j < nj; ++j) {
        x_l[id + 6 + j] = robot.q_lower[j] - qb[7 + j];
        x_u[id + 6 + j] = robot.q_upper[j] - qb[7 + j];
        x_l[iv + 6 + j] = -robot.v_limit[j];
        x_u[iv + 6 + j] = +robot.v_limit[j];
      }
    }
    if (lock_first_node) {
      for (int i = 0; i < nv; ++i) {
        x_l[idx_delta(0) + i] = locked_delta0[i];
        x_u[idx_delta(0) + i] = locked_delta0[i];
        x_l[idx_v(0) + i] = locked_v0[i];
        x_u[idx_v(0) + i] = locked_v0[i];
      }
    }

    // Constraint bounds
    for (const auto& kb : kin_blocks) {
      for (int i = 0; i < nv; ++i) {
        g_l[kb.row + i] = 0.0;
        g_u[kb.row + i] = 0.0;
      }
    }
    for (const auto& pr : foot_pose_rows) {
      g_l[pr.row] = pr.lb;
      g_u[pr.row] = pr.ub;
    }
    for (const auto& vb : foot_vel_blocks) {
      const int nr = vb.skip_vz ? 5 : 6;
      for (int i = 0; i < nr; ++i) {
        g_l[vb.row + i] = 0.0;
        g_u[vb.row + i] = 0.0;
      }
    }
    for (const auto& cr : col_rows) {
      g_l[cr.row] = cr.dmin_sq;
      g_u[cr.row] = kInf;
    }
    return true;
  }

  bool get_starting_point(Ipopt::Index n,
                          bool init_x,
                          Ipopt::Number* x,
                          bool init_z,
                          Ipopt::Number* /*z_L*/,
                          Ipopt::Number* /*z_U*/,
                          Ipopt::Index /*m*/,
                          bool init_lambda,
                          Ipopt::Number* /*lambda*/) override {
    if (init_z || init_lambda) return false;
    if (init_x) {
      Eigen::Map<Eigen::VectorXd>(x, n) = x_init;
    }
    return true;
  }

  bool eval_f(Ipopt::Index n,
              const Ipopt::Number* x,
              bool /*new_x*/,
              Ipopt::Number& obj_value) override {
    Eigen::Map<const Eigen::VectorXd> xv(x, n);
    double cost = 0.0;
    const double inv_dt = 1.0 / dt;
    for (int k = 0; k < N; ++k) {
      const auto dk = xv.segment(idx_delta(k), nv);
      const auto vk = xv.segment(idx_v(k), nv);
      const Eigen::VectorXd dv = vk - v_ref[static_cast<std::size_t>(k)];
      cost += 0.5 * (dk.cwiseProduct(w_q_vec).dot(dk) + dv.cwiseProduct(w_v_vec).dot(dv));
      if (k < N - 1) {
        const Eigen::VectorXd ak = (xv.segment(idx_v(k + 1), nv) - vk) * inv_dt;
        cost += 0.5 * ak.cwiseProduct(w_a_vec).dot(ak);
      }
    }
    obj_value = cost;
    return true;
  }

  bool eval_grad_f(Ipopt::Index n,
                   const Ipopt::Number* x,
                   bool /*new_x*/,
                   Ipopt::Number* grad_f) override {
    Eigen::Map<const Eigen::VectorXd> xv(x, n);
    Eigen::Map<Eigen::VectorXd> grad(grad_f, n);
    grad.setZero();
    const double inv_dt = 1.0 / dt;
    const double inv_dt2 = inv_dt * inv_dt;
    for (int k = 0; k < N; ++k) {
      const auto dk = xv.segment(idx_delta(k), nv);
      const auto vk = xv.segment(idx_v(k), nv);
      grad.segment(idx_delta(k), nv) += w_q_vec.cwiseProduct(dk);
      grad.segment(idx_v(k), nv) +=
          w_v_vec.cwiseProduct(vk - v_ref[static_cast<std::size_t>(k)]);
      if (k < N - 1) {
        const Eigen::VectorXd diff_v = xv.segment(idx_v(k + 1), nv) - vk;
        const Eigen::VectorXd ga = (inv_dt2)*w_a_vec.cwiseProduct(diff_v);
        grad.segment(idx_v(k), nv) -= ga;
        grad.segment(idx_v(k + 1), nv) += ga;
      }
    }
    return true;
  }

  bool eval_g(Ipopt::Index n,
              const Ipopt::Number* x,
              bool /*new_x*/,
              Ipopt::Index m,
              Ipopt::Number* g) override {
    Eigen::Map<const Eigen::VectorXd> xv(x, n);
    Eigen::Map<Eigen::VectorXd> gv(g, m);
    gv.setZero();

    std::vector<Eigen::VectorXd> qs(static_cast<std::size_t>(N));
    for (int k = 0; k < N; ++k) {
      qs[static_cast<std::size_t>(k)] = pinocchio::integrate(
          robot.model, q_bar[static_cast<std::size_t>(k)], xv.segment(idx_delta(k), nv));
    }

    // 1. Kinematics defect
    for (int k = 0; k < N - 1; ++k) {
      const auto& qk = qs[static_cast<std::size_t>(k)];
      const auto& qnext = qs[static_cast<std::size_t>(k + 1)];
      const Eigen::VectorXd vnext = xv.segment(idx_v(k + 1), nv);
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, vnext * dt);
      gv.segment(kin_blocks[static_cast<std::size_t>(k)].row, nv) =
          pinocchio::difference(robot.model, qpred, qnext);
    }

    // Per-node FK + velocity caches
    std::size_t pose_idx = 0;
    std::size_t vel_idx = 0;
    std::size_t col_idx = 0;
    for (int k = 0; k < N; ++k) {
      const bool need_pose =
          (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) ||
          (col_idx < col_rows.size() && col_rows[col_idx].k == k);
      const bool need_vel = (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k);
      if (!need_pose && !need_vel) continue;

      const auto& qk = qs[static_cast<std::size_t>(k)];
      if (need_vel) {
        const Eigen::VectorXd vk = xv.segment(idx_v(k), nv);
        pinocchio::forwardKinematics(robot.model, data, qk, vk);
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
        const Eigen::Matrix<double, 6, 1> nu =
            pinocchio::getFrameVelocity(robot.model, data, vb.sole_frame, pinocchio::LOCAL)
                .toVector();
        if (!vb.skip_vz) {
          gv.segment<6>(vb.row) = nu;
        } else {
          gv.segment<2>(vb.row) = nu.head<2>();
          gv.segment<3>(vb.row + 2) = nu.tail<3>();
        }
      }
      while (col_idx < col_rows.size() && col_rows[col_idx].k == k) {
        const auto& cr = col_rows[col_idx++];
        const Eigen::Vector3d d =
            data.oMf[cr.fa].translation() - data.oMf[cr.fb].translation();
        gv[cr.row] = d.squaredNorm();
      }
    }
    return true;
  }

  bool eval_jac_g(Ipopt::Index n,
                  const Ipopt::Number* x,
                  bool /*new_x*/,
                  Ipopt::Index /*m*/,
                  Ipopt::Index nele_jac,
                  Ipopt::Index* iRow,
                  Ipopt::Index* jCol,
                  Ipopt::Number* values) override {
    if (values == nullptr) {
      std::copy(jac_rows.begin(), jac_rows.end(), iRow);
      std::copy(jac_cols.begin(), jac_cols.end(), jCol);
      return true;
    }

    Eigen::Map<const Eigen::VectorXd> xv(x, n);
    std::fill(values, values + nele_jac, 0.0);

    std::vector<Eigen::VectorXd> qs(static_cast<std::size_t>(N));
    std::vector<Eigen::MatrixXd> Jint(static_cast<std::size_t>(N), Eigen::MatrixXd::Zero(nv, nv));
    for (int k = 0; k < N; ++k) {
      const auto dk = xv.segment(idx_delta(k), nv);
      qs[static_cast<std::size_t>(k)] =
          pinocchio::integrate(robot.model, q_bar[static_cast<std::size_t>(k)], dk);
      pinocchio::dIntegrate(
          robot.model, q_bar[static_cast<std::size_t>(k)], dk, Jint[static_cast<std::size_t>(k)],
          pinocchio::ARG1);
    }

    auto write_dense = [&](int offset, const Eigen::Ref<const Eigen::MatrixXd>& M) {
      int p = offset;
      for (Eigen::Index r = 0; r < M.rows(); ++r) {
        for (Eigen::Index c = 0; c < M.cols(); ++c) {
          values[p++] = M(r, c);
        }
      }
    };

    // 1. Kinematics defect derivatives
    Eigen::MatrixXd D0(nv, nv), D1(nv, nv), Kq(nv, nv), Kv(nv, nv);
    for (int k = 0; k < N - 1; ++k) {
      const auto& qk = qs[static_cast<std::size_t>(k)];
      const auto& qnext = qs[static_cast<std::size_t>(k + 1)];
      const Eigen::VectorXd step = xv.segment(idx_v(k + 1), nv) * dt;
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, step);

      D0.setZero();
      D1.setZero();
      Kq.setZero();
      Kv.setZero();
      pinocchio::dDifference(robot.model, qpred, qnext, D0, pinocchio::ARG0);
      pinocchio::dDifference(robot.model, qpred, qnext, D1, pinocchio::ARG1);
      pinocchio::dIntegrate(robot.model, qk, step, Kq, pinocchio::ARG0);
      pinocchio::dIntegrate(robot.model, qk, step, Kv, pinocchio::ARG1);

      const Eigen::Matrix<double, 6, 6> J_dk =
          D0.topLeftCorner<6, 6>() * Kq.topLeftCorner<6, 6>() *
          Jint[static_cast<std::size_t>(k)].topLeftCorner<6, 6>();
      const Eigen::Matrix<double, 6, 6> J_vk1 =
          dt * (D0.topLeftCorner<6, 6>() * Kv.topLeftCorner<6, 6>());
      const Eigen::Matrix<double, 6, 6> J_dk1 =
          D1.topLeftCorner<6, 6>() * Jint[static_cast<std::size_t>(k + 1)].topLeftCorner<6, 6>();

      int off = kin_blocks[static_cast<std::size_t>(k)].val_offset;
      write_dense(off, J_dk);
      off += 36;
      write_dense(off, J_vk1);
      off += 36;
      write_dense(off, J_dk1);
      off += 36;
      for (int j = 0; j < nj; ++j) {
        values[off++] = -1.0;
        values[off++] = -dt;
        values[off++] = +1.0;
      }
    }

    // 2 & 3. Foot contact + collision derivatives per node
    const Eigen::VectorXd zero_a = Eigen::VectorXd::Zero(nv);
    Eigen::MatrixXd J6a(6, nv), J6b(6, nv), dv_dq(6, nv), dv_dv(6, nv);
    std::size_t pose_idx = 0;
    std::size_t vel_idx = 0;
    std::size_t col_idx = 0;

    for (int k = 0; k < N; ++k) {
      const bool need_pose =
          (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) ||
          (col_idx < col_rows.size() && col_rows[col_idx].k == k);
      const bool need_vel = (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k);
      if (!need_pose && !need_vel) continue;

      const auto& qk = qs[static_cast<std::size_t>(k)];
      const auto& Jik = Jint[static_cast<std::size_t>(k)];

      if (need_vel) {
        const Eigen::VectorXd vk = xv.segment(idx_v(k), nv);
        pinocchio::computeForwardKinematicsDerivatives(robot.model, data, qk, vk, zero_a);
      }
      pinocchio::computeJointJacobians(robot.model, data, qk);
      pinocchio::updateFramePlacements(robot.model, data);

      while (pose_idx < foot_pose_rows.size() && foot_pose_rows[pose_idx].k == k) {
        const auto& pr = foot_pose_rows[pose_idx++];
        J6a.setZero();
        pinocchio::getFrameJacobian(
            robot.model, data, pr.sole_frame, pinocchio::LOCAL_WORLD_ALIGNED, J6a);
        Eigen::RowVectorXd row_grad(nv);
        if (!pr.is_rzz) {
          row_grad = J6a.row(2) * Jik;
        } else {
          const Eigen::Vector3d n_w = data.oMf[pr.sole_frame].rotation().col(2);
          const Eigen::RowVector3d n_cross_ez(n_w.y(), -n_w.x(), 0.0);
          row_grad = (n_cross_ez * J6a.bottomRows<3>()) * Jik;
        }
        write_dense(pr.val_offset, row_grad);
      }

      while (vel_idx < foot_vel_blocks.size() && foot_vel_blocks[vel_idx].k == k) {
        const auto& vb = foot_vel_blocks[vel_idx++];
        dv_dq.setZero();
        dv_dv.setZero();
        pinocchio::getFrameVelocityDerivatives(
            robot.model, data, vb.sole_frame, pinocchio::LOCAL, dv_dq, dv_dv);
        const Eigen::MatrixXd d_delta = dv_dq * Jik;
        if (!vb.skip_vz) {
          write_dense(vb.val_offset, d_delta);
          write_dense(vb.val_offset + 6 * nv, dv_dv);
        } else {
          Eigen::MatrixXd d_delta5(5, nv), dv_dv5(5, nv);
          d_delta5.topRows<2>() = d_delta.topRows<2>();
          d_delta5.bottomRows<3>() = d_delta.bottomRows<3>();
          dv_dv5.topRows<2>() = dv_dv.topRows<2>();
          dv_dv5.bottomRows<3>() = dv_dv.bottomRows<3>();
          write_dense(vb.val_offset, d_delta5);
          write_dense(vb.val_offset + 5 * nv, dv_dv5);
        }
      }

      while (col_idx < col_rows.size() && col_rows[col_idx].k == k) {
        const auto& cr = col_rows[col_idx++];
        J6a.setZero();
        J6b.setZero();
        pinocchio::getFrameJacobian(
            robot.model, data, cr.fa, pinocchio::LOCAL_WORLD_ALIGNED, J6a);
        pinocchio::getFrameJacobian(
            robot.model, data, cr.fb, pinocchio::LOCAL_WORLD_ALIGNED, J6b);
        const Eigen::RowVector3d diff =
            2.0 * (data.oMf[cr.fa].translation() - data.oMf[cr.fb].translation()).transpose();
        const Eigen::RowVectorXd row_grad = (diff * (J6a.topRows<3>() - J6b.topRows<3>())) * Jik;
        write_dense(cr.val_offset, row_grad);
      }
    }
    return true;
  }

  void finalize_solution(Ipopt::SolverReturn status,
                         Ipopt::Index n,
                         const Ipopt::Number* x,
                         const Ipopt::Number* /*z_L*/,
                         const Ipopt::Number* /*z_U*/,
                         Ipopt::Index /*m*/,
                         const Ipopt::Number* /*g*/,
                         const Ipopt::Number* /*lambda*/,
                         Ipopt::Number /*obj_value*/,
                         const Ipopt::IpoptData* /*ip_data*/,
                         Ipopt::IpoptCalculatedQuantities* /*ip_cq*/) override {
    x_sol = Eigen::Map<const Eigen::VectorXd>(x, n);
    converged = (status == Ipopt::SUCCESS || status == Ipopt::STOP_AT_ACCEPTABLE_POINT);
  }
};

std::vector<Eigen::VectorXd> finite_diff_velocities(const pinocchio::Model& model,
                                                    const std::vector<Eigen::VectorXd>& q,
                                                    double dt) {
  const std::size_t T = q.size();
  std::vector<Eigen::VectorXd> v(T, Eigen::VectorXd::Zero(model.nv));
  if (T <= 1) return v;
  for (std::size_t k = 1; k < T; ++k) {
    v[k] = pinocchio::difference(model, q[k - 1], q[k]) / dt;
  }
  v[0] = v[1];
  return v;
}

}  // namespace

double check_kto_jacobian_fd(const RobotSpec& robot,
                             const std::vector<Eigen::VectorXd>& q_ref,
                             const FootContactSchedule& contacts,
                             double fps,
                             const KtoOptions& opts) {
  const double dt = 1.0 / std::max(fps, 1e-6);
  const auto v_ref = finite_diff_velocities(robot.model, q_ref, dt);
  const Eigen::VectorXd zero = Eigen::VectorXd::Zero(robot.model.nv);
  KtoWindowProblem prob(
      robot, q_ref, v_ref, contacts.left, contacts.right, dt, opts, false, zero, zero);

  Eigen::VectorXd x = prob.x_init;
  // Perturb slightly away from zero so nonlinear rotation terms are actively tested
  for (Eigen::Index i = 0; i < x.size(); ++i) {
    x[i] += 0.015 * std::sin(0.37 * static_cast<double>(i + 1));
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
  Eigen::VectorXd gp(m), gm(m);
  const double eps = 1e-6;
  for (int j = 0; j < n; ++j) {
    Eigen::VectorXd xp = x, xm = x;
    xp[j] += eps;
    xm[j] -= eps;
    prob.eval_g(n, xp.data(), true, m, gp.data());
    prob.eval_g(n, xm.data(), true, m, gm.data());
    J_fd.col(j) = (gp - gm) / (2.0 * eps);
  }
  return (J_ana - J_fd).lpNorm<Eigen::Infinity>();
}

KtoMetrics evaluate_kto_metrics(const RobotSpec& robot,
                                const std::vector<Eigen::VectorXd>& q_pin,
                                const std::vector<Eigen::VectorXd>& v,
                                const FootContactSchedule& contacts,
                                double fps,
                                double solve_seconds) {
  KtoMetrics m;
  m.solve_seconds = solve_seconds;
  const std::size_t T = q_pin.size();
  if (T == 0) return m;

  const double dt = 1.0 / std::max(fps, 1e-6);
  const int nv = robot.model.nv;
  const int nj = nv - 6;
  pinocchio::Data data(robot.model);
  m.min_foot_z_m = std::numeric_limits<double>::infinity();
  m.min_collision_margin_m = std::numeric_limits<double>::infinity();

  for (std::size_t k = 0; k < T; ++k) {
    const auto& qk = q_pin[k];
    const auto& vk = v[k];
    if (k + 1 < T) {
      const Eigen::VectorXd qpred = pinocchio::integrate(robot.model, qk, v[k + 1] * dt);
      const Eigen::VectorXd def = pinocchio::difference(robot.model, qpred, q_pin[k + 1]);
      m.max_kin_defect = std::max(m.max_kin_defect, def.lpNorm<Eigen::Infinity>());
    }

    for (int j = 0; j < nj; ++j) {
      m.max_pos_limit_violation = std::max(
          {m.max_pos_limit_violation, robot.q_lower[j] - qk[7 + j], qk[7 + j] - robot.q_upper[j]});
      m.max_vel_limit_violation =
          std::max(m.max_vel_limit_violation, std::abs(vk[6 + j]) - robot.v_limit[j]);
    }

    pinocchio::forwardKinematics(robot.model, data, qk, vk);
    pinocchio::updateFramePlacements(robot.model, data);

    auto check_foot = [&](ContactPhase phase, pinocchio::FrameIndex sf) {
      const auto& oMf = data.oMf[sf];
      m.min_foot_z_m = std::min(m.min_foot_z_m, oMf.translation().z());
      if (phase == ContactPhase::FirstContact) {
        const double cos_t = std::clamp(oMf.rotation()(2, 2), -1.0, 1.0);
        m.max_first_contact_tilt_deg =
            std::max(m.max_first_contact_tilt_deg, std::acos(cos_t) * (180.0 / M_PI));
      } else if (phase == ContactPhase::Stance) {
        const auto nu =
            pinocchio::getFrameVelocity(robot.model, data, sf, pinocchio::LOCAL);
        m.max_stance_vel_mps = std::max(m.max_stance_vel_mps, nu.linear().head<2>().norm());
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

KtoTrajectory solve_stage2a_kto(const RobotSpec& robot,
                                const std::vector<Eigen::VectorXd>& q_ik,
                                const FootContactSchedule& contacts,
                                double fps,
                                const KtoOptions& opts) {
  const auto t_start = std::chrono::steady_clock::now();
  const std::size_t T = q_ik.size();
  if (T == 0) throw std::invalid_argument("solve_stage2a_kto: empty q_ik");

  const double dt = 1.0 / std::max(fps, 1e-6);
  const int nv = robot.model.nv;
  const int nj = nv - 6;
  const auto v_ref_all = finite_diff_velocities(robot.model, q_ik, dt);

  KtoTrajectory out;
  out.fps = fps;
  out.q_pin = q_ik;
  out.v = v_ref_all;
  out.a.assign(T, Eigen::VectorXd::Zero(nv));

  const std::size_t W = std::max<std::size_t>(10, opts.window_size);
  const std::size_t O = std::min(opts.window_overlap, W / 2);
  const std::size_t stride = W - O;

  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  app->Options()->SetIntegerValue("print_level", 0);
  app->Options()->SetStringValue("sb", "yes");
  app->Options()->SetStringValue("linear_solver", "mumps");
  app->Options()->SetStringValue("hessian_approximation", "limited-memory");
  app->Options()->SetIntegerValue("limited_memory_max_history", 20);
  app->Options()->SetIntegerValue("max_iter", opts.max_iter);
  app->Options()->SetNumericValue("tol", opts.ipopt_tol);
  app->Options()->SetNumericValue("acceptable_tol", 10.0);
  app->Options()->SetNumericValue("acceptable_constr_viol_tol", 1e-5);
  app->Options()->SetNumericValue("acceptable_dual_inf_tol", 1e2);
  app->Options()->SetNumericValue("acceptable_compl_inf_tol", 1e1);
  app->Options()->SetNumericValue("acceptable_obj_change_tol", 1e-3);
  app->Options()->SetIntegerValue("acceptable_iter", 4);
  app->Options()->SetStringValue("mu_strategy", "adaptive");
  if (app->Initialize() != Ipopt::Solve_Succeeded) {
    throw std::runtime_error("Failed to initialize IPOPT for Stage 2A KTO");
  }

  std::size_t s = 0;
  int win_count = 0;
  bool all_ok = true;
  while (s < T) {
    std::size_t e = std::min(T, s + W);
    if (T - e > 0 && T - e < O + 4) {
      e = T;  // absorb small tail into current window
    }
    const std::size_t len = e - s;
    std::vector<Eigen::VectorXd> qb_w(q_ik.begin() + static_cast<std::ptrdiff_t>(s),
                                      q_ik.begin() + static_cast<std::ptrdiff_t>(e));
    std::vector<Eigen::VectorXd> vr_w(v_ref_all.begin() + static_cast<std::ptrdiff_t>(s),
                                      v_ref_all.begin() + static_cast<std::ptrdiff_t>(e));
    std::vector<ContactPhase> lc_w(contacts.left.begin() + static_cast<std::ptrdiff_t>(s),
                                   contacts.left.begin() + static_cast<std::ptrdiff_t>(e));
    std::vector<ContactPhase> rc_w(contacts.right.begin() + static_cast<std::ptrdiff_t>(s),
                                   contacts.right.begin() + static_cast<std::ptrdiff_t>(e));

    const bool lock0 = (s > 0);
    Eigen::VectorXd d0 = Eigen::VectorXd::Zero(nv);
    Eigen::VectorXd v0 = Eigen::VectorXd::Zero(nv);
    if (lock0) {
      d0 = pinocchio::difference(robot.model, qb_w[0], out.q_pin[s]);
      v0 = out.v[s];
    }

    auto* raw_nlp =
        new KtoWindowProblem(robot, qb_w, vr_w, lc_w, rc_w, dt, opts, lock0, d0, v0);
    // Warm-start overlap region from previous window's solution if available
    if (s > 0) {
      for (std::size_t i = 0; i < std::min(len, O); ++i) {
        raw_nlp->x_init.segment(raw_nlp->idx_delta(static_cast<int>(i)), nv) =
            pinocchio::difference(robot.model, qb_w[i], out.q_pin[s + i]);
        raw_nlp->x_init.segment(raw_nlp->idx_v(static_cast<int>(i)), nv) = out.v[s + i];
      }
    }

    Ipopt::SmartPtr<Ipopt::TNLP> nlp = raw_nlp;
    const Ipopt::ApplicationReturnStatus status = app->OptimizeTNLP(nlp);
    ++win_count;
    if (status != Ipopt::Solve_Succeeded && status != Ipopt::Solved_To_Acceptable_Level) {
      all_ok = false;
    }

    // Commit full window (subsequent window overwrites overlap except locked boundary)
    for (std::size_t i = 0; i < len; ++i) {
      const auto dk = raw_nlp->x_sol.segment(raw_nlp->idx_delta(static_cast<int>(i)), nv);
      const auto vk = raw_nlp->x_sol.segment(raw_nlp->idx_v(static_cast<int>(i)), nv);
      out.q_pin[s + i] = pinocchio::integrate(robot.model, qb_w[i], dk);
      out.v[s + i] = vk;
    }

    if (e == T) break;
    s += stride;
  }

  for (std::size_t k = 0; k + 1 < T; ++k) {
    out.a[k] = (out.v[k + 1] - out.v[k]) / dt;
  }
  if (T >= 2) out.a[T - 1] = out.a[T - 2];

  out.q_htmr.resize(static_cast<Eigen::Index>(T), 7 + nj);
  for (std::size_t k = 0; k < T; ++k) {
    out.q_htmr.row(static_cast<Eigen::Index>(k)) = robot.to_htmr_q(out.q_pin[k]).transpose();
  }

  const double secs =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  out.metrics = evaluate_kto_metrics(robot, out.q_pin, out.v, contacts, fps, secs);
  out.metrics.windows_solved = win_count;
  out.metrics.all_converged = all_ok;
  return out;
}

}  // namespace htmr::spark
