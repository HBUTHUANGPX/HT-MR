#pragma once
#include "hand_model.hpp"
namespace htmr::emr {
struct DexterousHandSequenceOptions {
  DexterousPreparedOptions solve;
  double translation_cap=.020,joint_cap=.25,warm_start_previous=.5;
  double prior_wt=40,free_wt=0,free_wr=0,free_wj=0;
  double contact_wt=0,contact_wr=0,contact_wj=0,smooth_follow=0;
  int max_iterations=40,free_iterations=4;
};
struct DexterousHandFrameInput {
  DexterousHandFrame frame;
  Eigen::VectorXd initial_q,previous_initial_q,contact_joint_weight;
  double free_weight=0,prior_scale=0;
  std::optional<double> translation_cap;
};
struct DexterousHandCarry {
  Eigen::VectorXd q,active;
  std::vector<Eigen::Vector3d> selected_local;
  bool has_previous=false;
};
struct DexterousHandFrameResult {
  DexterousHandCarry carry;
  DexterousRescueResult solve;
};
Eigen::VectorXd dexterous_card_to_x(const Eigen::VectorXd&);
Eigen::VectorXd dexterous_card_to_x(const Eigen::VectorXd&, RowExecutionContext);
Eigen::VectorXd dexterous_x_to_card(const Eigen::VectorXd&);
// Explicit compiled consumer boundary; the single-argument API retains its
// materialized arithmetic for callers outside the sequential JAX-equivalent solve.
Eigen::VectorXd dexterous_x_to_card(const Eigen::VectorXd&, RowExecutionContext);
DexterousHandCarry dexterous_init_hand_carry(const DexterousHandModel&);
// Original solver.step through raw solve and rescue, with a real native model.
// Human anchor/style/initializer inputs must already be prepared. No filter or
// surface polish is implicit in this raw frame/sequence entry point.
DexterousHandFrameResult dexterous_solve_hand_frame(const DexterousHandModel&,
    const DexterousHandFrameInput&,const DexterousHandCarry&,const DexterousHandSequenceOptions&);
}
