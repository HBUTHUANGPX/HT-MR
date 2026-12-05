#pragma once
#include <Eigen/Core>
#include <filesystem>
#include <string>
namespace htmr::emr::dexterous {
enum class SavgolMode { Interp, Mirror, Nearest, Constant, Wrap };
enum class TrajectoryArithmetic { Standalone, Torch };
struct MovingFrame {
  Eigen::Matrix<double,Eigen::Dynamic,9,Eigen::RowMajor> rotation;
  Eigen::Matrix<double,Eigen::Dynamic,3,Eigen::RowMajor> translation;
};
Eigen::MatrixXd savgol_filter(const Eigen::Ref<const Eigen::MatrixXd>& input,
                              int window, int order, SavgolMode mode=SavgolMode::Interp,
                              double cval=0.0);
Eigen::MatrixXd savgol_trajectory(const Eigen::Ref<const Eigen::MatrixXd>& q,
                                  int window=15, int order=3,
                                  SavgolMode mode=SavgolMode::Interp,
                                  const MovingFrame* frame=nullptr);
// Explicit production tensor arithmetic; retain the original overload/default.
Eigen::MatrixXd savgol_trajectory(const Eigen::Ref<const Eigen::MatrixXd>& q,
                                  int window, int order, SavgolMode mode,
                                  const MovingFrame* frame, TrajectoryArithmetic);
SavgolMode savgol_mode(const std::string& mode);
}
