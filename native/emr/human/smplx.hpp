#pragma once
#include "body.hpp"
#include "umr/array.hpp"
#include <filesystem>
namespace htmr::emr {
struct SmplxParams {
 Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> poses,translation;
 Eigen::VectorXd betas;
 std::string gender="neutral";
 double fps=30.,floor_z=0.;
 bool flat_hand_mean=false;
 std::optional<umr::Array> template_vertices,expression;
 umr::Value meta=umr::Value::object();
};
const std::vector<std::string>& smplx_joint_names();
SmplxParams read_smplx_npz(const std::filesystem::path&,std::optional<bool> flat_hand_mean={},const std::filesystem::path& data_root={},const std::filesystem::path& repository_root={});
HumanMotion smplx_motion(const SmplxParams&,const std::filesystem::path& model_root,int batch=2048);
}
