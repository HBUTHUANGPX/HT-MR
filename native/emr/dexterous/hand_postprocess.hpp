#pragma once
#include "hand_sequence.hpp"
#include "filter_helpers.hpp"
namespace htmr::emr {
struct HandPolishOptions {
  int iterations=4;
  double translation_box=.004,joint_box=.05;
  double translation_weight=0,rotation_weight=3000,joint_weight=0;
  bool compiled_sequence=false;
};
// Original polish_step: sequential constrained solves from the filtered CARD
// trajectory, with the previous polished frame carrying contact selections.
std::vector<DexterousHandFrameResult> polish_hand_trajectory(
    const DexterousHandModel&,const std::vector<DexterousHandFrameInput>&,
    const Eigen::MatrixXd& reference,const DexterousHandSequenceOptions&,
    const HandPolishOptions& = {});
struct HandFilterOptions {
  bool enabled=true;
  int window=15,order=3;
  dexterous::SavgolMode mode=dexterous::SavgolMode::Interp;
  // Original production robot limits are float32; standalone limits stay double.
  bool production_float32=false;
};
Eigen::MatrixXd filter_hand_trajectory(const Eigen::MatrixXd&,
    const Eigen::VectorXd& lower,const Eigen::VectorXd& upper,
    const HandFilterOptions& = {},const dexterous::MovingFrame* = nullptr,
    const dexterous::ContactMask* = nullptr);
}
