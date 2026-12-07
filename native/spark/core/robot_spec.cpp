#include "spark/core/robot_spec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <nlohmann/json.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace htmr::spark {
namespace {

std::filesystem::path executable_path_or_empty() {
  namespace fs = std::filesystem;
  std::error_code ec;
#ifdef __APPLE__
  std::uint32_t sz = 0;
  _NSGetExecutablePath(nullptr, &sz);
  std::string buf(sz, '\0');
  if (_NSGetExecutablePath(buf.data(), &sz) == 0) {
    auto p = fs::canonical(buf.c_str(), ec);
    if (!ec) return p;
  }
#else
  auto p = fs::read_symlink("/proc/self/exe", ec);
  if (!ec) return p;
#endif
  return {};
}

std::filesystem::path resolve_asset_file(const SparkRoots& roots,
                                         const std::filesystem::path& cfg_dir,
                                         const std::string& rel_str) {
  namespace fs = std::filesystem;
  fs::path rel(rel_str);
  if (rel.is_absolute() && fs::exists(rel)) return rel;

  auto try_under = [&](const fs::path& base) -> fs::path {
    if (base.empty()) return {};
    fs::path direct = base / rel;
    if (fs::exists(direct)) return direct;
    if (!rel.empty() && *rel.begin() == "assets") {
      fs::path stripped = base / rel.lexically_relative("assets");
      if (fs::exists(stripped)) return stripped;
    }
    return {};
  };

  if (auto p = try_under(roots.assets_dir); !p.empty()) return p;
  if (auto p = try_under(roots.package_root); !p.empty()) return p;
  if (auto p = try_under(cfg_dir); !p.empty()) return p;
  return roots.package_root / rel;
}

int count_rotational_dofs_between(const pinocchio::Model& model, const std::string& ancestor_link,
                                  const std::string& descendant_link) {
  if (!model.existFrame(ancestor_link) || !model.existFrame(descendant_link)) {
    throw std::invalid_argument("Missing arm link frame in Pinocchio model: " + ancestor_link +
                                " -> " + descendant_link);
  }
  const auto anc_joint = model.frames[model.getFrameId(ancestor_link)].parentJoint;
  auto cur_joint = model.frames[model.getFrameId(descendant_link)].parentJoint;
  int rot_dofs = 0;
  while (cur_joint != 0 && cur_joint != anc_joint) {
    rot_dofs += model.nvs[cur_joint];
    cur_joint = model.parents[cur_joint];
  }
  return rot_dofs;
}

void populate_cached_configurations(RobotSpec& spec) {
  spec.cached_zero_standing_q = pinocchio::neutral(spec.model);
  spec.cached_zero_standing_q[2] = spec.default_base_height;

  spec.cached_neutral_standing_q = spec.cached_zero_standing_q;
  for (const auto& [jname, val] : spec.standing_joint_overrides) {
    if (!spec.model.existJointName(jname)) continue;
    const auto jid = spec.model.getJointId(jname);
    spec.cached_neutral_standing_q[spec.model.idx_qs[jid]] = val;
  }

  spec.cached_tpose_q = spec.cached_zero_standing_q;
  for (const auto& [jname, val] : spec.tpose_joint_overrides) {
    if (!spec.model.existJointName(jname)) continue;
    const auto jid = spec.model.getJointId(jname);
    spec.cached_tpose_q[spec.model.idx_qs[jid]] = val;
  }
}

RobotSpec load_robot_spec_from_json_file(const std::filesystem::path& cfg_path,
                                         const SparkRoots& roots) {
  namespace fs = std::filesystem;
  std::ifstream in(cfg_path);
  if (!in) {
    throw std::runtime_error("Cannot open SPARK robot config: " + cfg_path.string());
  }
  const nlohmann::json j = nlohmann::json::parse(in);

  RobotSpec spec;
  spec.repo_root = roots.package_root;
  spec.config_path = fs::absolute(cfg_path);
  const fs::path cfg_dir = spec.config_path.parent_path();
  spec.name = j.at("name").get<std::string>();
  spec.urdf_path = resolve_asset_file(roots, cfg_dir, j.at("urdf").get<std::string>());
  spec.root_link = j.at("root_link").get<std::string>();
  spec.default_base_height = j.value("default_base_height", 0.75);
  spec.ankle_sole_offset_z = j.value("ankle_sole_offset_z", -0.035);
  spec.friction_mu = j.value("friction_mu", 0.7);
  spec.velocity_limit_override = j.value("velocity_limit_override", 14.9);

  const auto& kf = j.at("keyframes");
  spec.keyframes.waist = kf.at("waist").get<std::string>();
  spec.keyframes.torso = kf.at("torso").get<std::string>();
  spec.keyframes.left_hip = kf.at("left_hip").get<std::string>();
  spec.keyframes.left_knee = kf.at("left_knee").get<std::string>();
  spec.keyframes.left_ankle = kf.at("left_ankle").get<std::string>();
  spec.keyframes.right_hip = kf.at("right_hip").get<std::string>();
  spec.keyframes.right_knee = kf.at("right_knee").get<std::string>();
  spec.keyframes.right_ankle = kf.at("right_ankle").get<std::string>();
  spec.keyframes.left_shoulder = kf.at("left_shoulder").get<std::string>();
  spec.keyframes.left_elbow = kf.at("left_elbow").get<std::string>();
  spec.keyframes.left_wrist = kf.at("left_wrist").get<std::string>();
  spec.keyframes.right_shoulder = kf.at("right_shoulder").get<std::string>();
  spec.keyframes.right_elbow = kf.at("right_elbow").get<std::string>();
  spec.keyframes.right_wrist = kf.at("right_wrist").get<std::string>();

  if (j.contains("tpose_joint_overrides")) {
    for (auto it = j["tpose_joint_overrides"].begin(); it != j["tpose_joint_overrides"].end();
         ++it) {
      spec.tpose_joint_overrides[it.key()] = it.value().get<double>();
    }
  }
  if (j.contains("standing_joint_overrides")) {
    for (auto it = j["standing_joint_overrides"].begin(); it != j["standing_joint_overrides"].end();
         ++it) {
      spec.standing_joint_overrides[it.key()] = it.value().get<double>();
    }
  }

  if (!fs::exists(spec.urdf_path)) {
    throw std::runtime_error("URDF not found: " + spec.urdf_path.string());
  }
  pinocchio::urdf::buildModel(spec.urdf_path.string(), pinocchio::JointModelFreeFlyer(),
                              spec.model);

  const int nj = spec.model.nv - kFloatingBaseTangentDim;
  spec.actuated_joint_names.reserve(static_cast<std::size_t>(nj));
  for (pinocchio::JointIndex jid = 2; jid < spec.model.joints.size(); ++jid) {
    if (spec.model.nvs[jid] == 1) {
      spec.actuated_joint_names.push_back(spec.model.names[jid]);
    }
  }

  spec.q_lower = spec.model.lowerPositionLimit.tail(nj);
  spec.q_upper = spec.model.upperPositionLimit.tail(nj);
  if (j.contains("joint_limit_overrides")) {
    for (auto it = j["joint_limit_overrides"].begin(); it != j["joint_limit_overrides"].end();
         ++it) {
      const std::string& jname = it.key();
      const double lo = it.value().at(0).get<double>();
      const double hi = it.value().at(1).get<double>();
      for (int i = 0; i < nj; ++i) {
        if (spec.actuated_joint_names[static_cast<std::size_t>(i)] == jname) {
          spec.q_lower[i] = std::max(spec.q_lower[i], lo);
          spec.q_upper[i] = std::min(spec.q_upper[i], hi);
        }
      }
    }
  }
  spec.v_limit = spec.model.velocityLimit.tail(nj);
  for (int i = 0; i < nj; ++i) {
    if (spec.velocity_limit_override > 0.0) {
      spec.v_limit[i] = std::min(spec.v_limit[i], spec.velocity_limit_override);
    }
  }
  spec.tau_limit = spec.model.effortLimit.tail(nj);

  // Resolve and cache all 14 keyframe indices once at initialization (Rule 5)
  spec.keyframe_ids.waist = spec.require_frame(spec.keyframes.waist);
  spec.keyframe_ids.torso = spec.require_frame(spec.keyframes.torso);
  spec.keyframe_ids.left_hip = spec.require_frame(spec.keyframes.left_hip);
  spec.keyframe_ids.left_knee = spec.require_frame(spec.keyframes.left_knee);
  spec.keyframe_ids.left_ankle = spec.require_frame(spec.keyframes.left_ankle);
  spec.keyframe_ids.right_hip = spec.require_frame(spec.keyframes.right_hip);
  spec.keyframe_ids.right_knee = spec.require_frame(spec.keyframes.right_knee);
  spec.keyframe_ids.right_ankle = spec.require_frame(spec.keyframes.right_ankle);
  spec.keyframe_ids.left_shoulder = spec.require_frame(spec.keyframes.left_shoulder);
  spec.keyframe_ids.left_elbow = spec.require_frame(spec.keyframes.left_elbow);
  spec.keyframe_ids.left_wrist = spec.require_frame(spec.keyframes.left_wrist);
  spec.keyframe_ids.right_shoulder = spec.require_frame(spec.keyframes.right_shoulder);
  spec.keyframe_ids.right_elbow = spec.require_frame(spec.keyframes.right_elbow);
  spec.keyframe_ids.right_wrist = spec.require_frame(spec.keyframes.right_wrist);

  spec.left_wrist_rot_dofs = count_rotational_dofs_between(spec.model, spec.keyframes.left_elbow,
                                                           spec.keyframes.left_wrist);
  spec.right_wrist_rot_dofs = count_rotational_dofs_between(spec.model, spec.keyframes.right_elbow,
                                                            spec.keyframes.right_wrist);

  const auto& fm = j.at("foot_meshes");
  spec.left_foot_box =
      extract_foot_support_box(resolve_asset_file(roots, cfg_dir, fm.at("left").get<std::string>()),
                               spec.ankle_sole_offset_z);
  spec.right_foot_box = extract_foot_support_box(
      resolve_asset_file(roots, cfg_dir, fm.at("right").get<std::string>()),
      spec.ankle_sole_offset_z);

  const auto l_ank_fid = spec.keyframe_ids.left_ankle;
  const auto r_ank_fid = spec.keyframe_ids.right_ankle;
  const pinocchio::JointIndex l_ank_parent = spec.model.frames[l_ank_fid].parentJoint;
  const pinocchio::SE3 l_ank_placement = spec.model.frames[l_ank_fid].placement;
  const pinocchio::JointIndex r_ank_parent = spec.model.frames[r_ank_fid].parentJoint;
  const pinocchio::SE3 r_ank_placement = spec.model.frames[r_ank_fid].placement;
  const pinocchio::SE3 l_sole_rel(Eigen::Matrix3d::Identity(),
                                  spec.left_foot_box.sole_center_in_ankle);
  const pinocchio::SE3 r_sole_rel(Eigen::Matrix3d::Identity(),
                                  spec.right_foot_box.sole_center_in_ankle);
  spec.left_sole_frame =
      spec.model.addFrame(pinocchio::Frame("spark_left_sole", l_ank_parent, l_ank_fid,
                                           l_ank_placement * l_sole_rel, pinocchio::OP_FRAME));
  spec.right_sole_frame =
      spec.model.addFrame(pinocchio::Frame("spark_right_sole", r_ank_parent, r_ank_fid,
                                           r_ank_placement * r_sole_rel, pinocchio::OP_FRAME));

  {
    pinocchio::Data data(spec.model);
    Eigen::VectorXd q0 = pinocchio::neutral(spec.model);
    q0[2] = 0.0;
    pinocchio::forwardKinematics(spec.model, data, q0);
    pinocchio::updateFramePlacements(spec.model, data);
    const double sole_z = 0.5 * (data.oMf[spec.left_sole_frame].translation().z() +
                                 data.oMf[spec.right_sole_frame].translation().z());
    spec.default_base_height = -sole_z;
  }

  if (j.contains("collision_pairs")) {
    for (const auto& item : j["collision_pairs"]) {
      CollisionLinkPair cp;
      cp.link_a = item.at(0).get<std::string>();
      cp.link_b = item.at(1).get<std::string>();
      cp.min_distance = item.at(2).get<double>();
      cp.frame_a = spec.require_frame(cp.link_a);
      cp.frame_b = spec.require_frame(cp.link_b);
      spec.collision_pairs.push_back(std::move(cp));
    }
  }

  populate_cached_configurations(spec);
  spec.validate();
  return spec;
}

class JsonConfigRobotProvider final : public RobotProvider {
 public:
  bool supports(std::string_view name_or_alias, const SparkRoots& roots) const override {
    namespace fs = std::filesystem;
    const fs::path direct{std::string(name_or_alias)};
    if (fs::exists(direct)) return true;
    const fs::path candidate = roots.config_dir / "robots" / (std::string(name_or_alias) + ".json");
    return fs::exists(candidate);
  }

  RobotSpec load(std::string_view name_or_alias, const SparkRoots& roots) const override {
    namespace fs = std::filesystem;
    fs::path cfg_path{std::string(name_or_alias)};
    if (!fs::exists(cfg_path)) {
      cfg_path = roots.config_dir / "robots" / (std::string(name_or_alias) + ".json");
    }
    if (!fs::exists(cfg_path)) {
      throw std::runtime_error("Cannot find SPARK robot config '" + std::string(name_or_alias) +
                               "' (searched " + cfg_path.string() + ")");
    }
    return load_robot_spec_from_json_file(cfg_path, roots);
  }
};

}  // namespace

std::vector<std::pair<std::string, std::string>> RobotKeyframes::all_named_links() const {
  return {
      {"waist", waist},
      {"torso", torso},
      {"left_hip", left_hip},
      {"left_knee", left_knee},
      {"left_ankle", left_ankle},
      {"right_hip", right_hip},
      {"right_knee", right_knee},
      {"right_ankle", right_ankle},
      {"left_shoulder", left_shoulder},
      {"left_elbow", left_elbow},
      {"left_wrist", left_wrist},
      {"right_shoulder", right_shoulder},
      {"right_elbow", right_elbow},
      {"right_wrist", right_wrist},
  };
}

pinocchio::FrameIndex RobotSpec::require_frame(const std::string& link_name) const {
  if (!model.existFrame(link_name)) {
    throw std::invalid_argument("Robot '" + name + "' missing frame: " + link_name);
  }
  return model.getFrameId(link_name);
}

Eigen::VectorXd RobotSpec::to_htmr_q(const Eigen::VectorXd& q_pin) const {
  Eigen::VectorXd out(q_pin.size());
  out.head<kBaseTranslationDim>() = q_pin.head<kBaseTranslationDim>();
  out[kHtmrQuatWIdx] = q_pin[kPinQuatWIdx];
  out[kHtmrQuatXIdx] = q_pin[kPinQuatXIdx];
  out[kHtmrQuatYIdx] = q_pin[kPinQuatYIdx];
  out[kHtmrQuatZIdx] = q_pin[kPinQuatZIdx];
  out.tail(q_pin.size() - kFloatingBaseConfigDim) =
      q_pin.tail(q_pin.size() - kFloatingBaseConfigDim);
  return out;
}

void RobotSpec::write_htmr_q_row(const Eigen::VectorXd& q_pin, Eigen::MatrixXd& dst,
                                 Eigen::Index row) const {
  dst(row, 0) = q_pin[0];
  dst(row, 1) = q_pin[1];
  dst(row, 2) = q_pin[2];
  dst(row, kHtmrQuatWIdx) = q_pin[kPinQuatWIdx];
  dst(row, kHtmrQuatXIdx) = q_pin[kPinQuatXIdx];
  dst(row, kHtmrQuatYIdx) = q_pin[kPinQuatYIdx];
  dst(row, kHtmrQuatZIdx) = q_pin[kPinQuatZIdx];
  const Eigen::Index nj = q_pin.size() - kFloatingBaseConfigDim;
  dst.block(row, kFloatingBaseConfigDim, 1, nj) = q_pin.tail(nj).transpose();
}

Eigen::VectorXd RobotSpec::from_htmr_q(const Eigen::VectorXd& q_htmr) const {
  Eigen::VectorXd out(q_htmr.size());
  out.head<kBaseTranslationDim>() = q_htmr.head<kBaseTranslationDim>();
  out[kPinQuatXIdx] = q_htmr[kHtmrQuatXIdx];
  out[kPinQuatYIdx] = q_htmr[kHtmrQuatYIdx];
  out[kPinQuatZIdx] = q_htmr[kHtmrQuatZIdx];
  out[kPinQuatWIdx] = q_htmr[kHtmrQuatWIdx];
  out.tail(q_htmr.size() - kFloatingBaseConfigDim) =
      q_htmr.tail(q_htmr.size() - kFloatingBaseConfigDim);
  return out;
}

void RobotSpec::validate() const {
  if (name.empty()) {
    throw std::invalid_argument("RobotSpec::name must be non-empty");
  }
  if (!std::isfinite(friction_mu) || friction_mu <= 0.0) {
    throw std::invalid_argument("RobotSpec::friction_mu must be finite and > 0");
  }
  const int nj = model.nv - kFloatingBaseTangentDim;
  if (nj <= 0 || static_cast<int>(actuated_joint_names.size()) != nj) {
    throw std::invalid_argument("RobotSpec actuated joint count mismatch");
  }
  if (q_lower.size() != nj || q_upper.size() != nj || v_limit.size() != nj ||
      tau_limit.size() != nj) {
    throw std::invalid_argument("RobotSpec joint limit vector dimension mismatch");
  }
  for (int j = 0; j < nj; ++j) {
    if (q_lower[j] > q_upper[j]) {
      throw std::invalid_argument("RobotSpec q_lower > q_upper at joint " +
                                  actuated_joint_names[static_cast<std::size_t>(j)]);
    }
    if (!std::isfinite(v_limit[j]) || v_limit[j] <= 0.0) {
      throw std::invalid_argument("RobotSpec v_limit must be > 0 at joint " +
                                  actuated_joint_names[static_cast<std::size_t>(j)]);
    }
    if (!std::isfinite(tau_limit[j]) || tau_limit[j] <= 0.0) {
      throw std::invalid_argument("RobotSpec tau_limit must be > 0 at joint " +
                                  actuated_joint_names[static_cast<std::size_t>(j)]);
    }
  }
  for (const auto& cp : collision_pairs) {
    if (!std::isfinite(cp.min_distance) || cp.min_distance < 0.0) {
      throw std::invalid_argument("CollisionLinkPair::min_distance must be >= 0");
    }
  }
}

RobotRegistry::RobotRegistry() {
  register_alias("g1", "unitree_g1");
  register_alias("unitree_g1_29dof", "unitree_g1");
  register_alias("piplus", "piplus_40v_0908");
  register_alias("piplus_40v", "piplus_40v_0908");
}

void RobotRegistry::register_alias(std::string alias, std::string canonical_name) {
  for (auto& [k, v] : aliases_) {
    if (k == alias) {
      v = std::move(canonical_name);
      return;
    }
  }
  aliases_.emplace_back(std::move(alias), std::move(canonical_name));
}

void RobotRegistry::register_factory(std::string canonical_name, FactoryFn factory) {
  for (auto& [k, f] : factories_) {
    if (k == canonical_name) {
      f = std::move(factory);
      return;
    }
  }
  factories_.emplace_back(std::move(canonical_name), std::move(factory));
}

std::string RobotRegistry::resolve_canonical_name(std::string_view robot_or_alias) const {
  for (const auto& [alias, canonical] : aliases_) {
    if (alias == robot_or_alias) return canonical;
  }
  return std::string(robot_or_alias);
}

RobotSpec RobotRegistry::load(std::string_view robot_or_config,
                              const std::filesystem::path& repo_root) const {
  const SparkRoots roots = resolve_spark_roots(repo_root);
  const std::string canonical = resolve_canonical_name(robot_or_config);
  for (const auto& [name, factory] : factories_) {
    if (name == canonical || name == robot_or_config) {
      return factory(roots);
    }
  }
  const JsonConfigRobotProvider json_provider;
  if (json_provider.supports(robot_or_config, roots)) {
    return json_provider.load(robot_or_config, roots);
  }
  return json_provider.load(canonical, roots);
}

const RobotRegistry& RobotRegistry::default_registry() {
  static const RobotRegistry kDefaultRegistry{};
  return kDefaultRegistry;
}

SparkRoots resolve_spark_roots(const std::filesystem::path& repo_root) {
  namespace fs = std::filesystem;
  const bool explicit_repo = !repo_root.empty();
  fs::path pkg = explicit_repo ? fs::absolute(repo_root) : fs::current_path();
  fs::path cfg_fallback = pkg / "configs" / "spark";

  const char* cfg_env = std::getenv("SPARK_CONFIG_DIR");
  std::error_code ec;
  if (!(cfg_env && *cfg_env) && !explicit_repo && !fs::is_directory(cfg_fallback, ec)) {
    const fs::path exe = executable_path_or_empty();
    if (!exe.empty()) {
      const fs::path installed =
          (exe.parent_path() / "../share/htmr/configs/spark").lexically_normal();
      ec.clear();
      if (fs::is_directory(installed, ec) && !ec) {
        cfg_fallback = installed;
      } else {
        const fs::path build_adj = (exe.parent_path() / "../../..").lexically_normal();
        ec.clear();
        if (fs::is_directory(build_adj / "configs" / "spark", ec) && !ec) {
          pkg = build_adj;
          cfg_fallback = pkg / "configs" / "spark";
        }
      }
    }
  }

  fs::path cfg = cfg_fallback;
  if (cfg_env && *cfg_env) {
    const fs::path v(cfg_env);
    cfg = v.is_absolute() ? v : (pkg / v);
  }

  fs::path assets = pkg;
  if (const char* a_env = std::getenv("SPARK_ASSETS_DIR"); a_env && *a_env) {
    const fs::path v(a_env);
    assets = v.is_absolute() ? v : (pkg / v);
  } else if (const char* emr_a = std::getenv("EMR_ASSETS_DIR"); emr_a && *emr_a) {
    const fs::path v(emr_a);
    assets = v.is_absolute() ? v : (pkg / v);
  }

  return {pkg, cfg, assets};
}

std::string canonical_robot_name(const std::string& robot_or_alias) {
  return RobotRegistry::default_registry().resolve_canonical_name(robot_or_alias);
}

RobotSpec load_robot_spec(const std::string& robot_or_config,
                          const std::filesystem::path& repo_root) {
  return RobotRegistry::default_registry().load(robot_or_config, repo_root);
}

}  // namespace htmr::spark
