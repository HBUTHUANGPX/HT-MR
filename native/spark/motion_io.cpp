#include "motion_io.hpp"
#include "../emr/data/bvh_io.hpp"
#include "../emr/human/motion.hpp"
#include "../emr/human/numeric.hpp"
#include "../emr/human/smplx.hpp"
#include "umr/array.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

namespace htmr::spark {
namespace {

const umr::Array& require_field(const umr::Cache& c, const std::string& key) {
  for (const auto& [k, a] : c) {
    if (k == key) return a;
  }
  throw std::runtime_error("Missing array '" + key + "' in NPZ");
}

umr::Array to_c_contiguous(umr::Array a) {
  a.fortran = false;
  return umr::contiguous_array(a);
}

Eigen::Matrix3d rodrigues_rotvec(const Eigen::Vector3d& v) {
  const double angle = v.norm();
  if (angle <= 1e-8) {
    Eigen::Matrix3d K;
    K << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return Eigen::Matrix3d::Identity() + K + 0.5 * (K * K);
  }
  const Eigen::Vector3d axis = v / angle;
  return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

std::vector<std::filesystem::path> smplx_candidate_paths(
    const std::string& fname, const std::filesystem::path& hint_dir) {
  namespace fs = std::filesystem;
  std::vector<fs::path> candidates;
  auto add_dir = [&](const fs::path& d) {
    if (d.empty()) return;
    candidates.push_back(d / fname);
    candidates.push_back(d / "smplx" / fname);
    candidates.push_back(d / "smpl" / fname);
  };
  add_dir(hint_dir);
  for (const char* key : {"SPARK_BODY_MODELS_DIR", "SPARK_SMPLX_DIR", "EMR_BODY_MODELS_DIR"}) {
    if (const char* env = std::getenv(key); env && *env) {
      add_dir(fs::path(env));
    }
  }
  return candidates;
}

std::filesystem::path find_smplx_model_file(const std::string& gender_raw,
                                            const std::filesystem::path& hint_dir) {
  namespace fs = std::filesystem;
  std::string gender = gender_raw.empty() ? "NEUTRAL" : gender_raw;
  std::transform(gender.begin(), gender.end(), gender.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  const std::string fname = "SMPLX_" + gender + ".npz";
  for (const auto& p : smplx_candidate_paths(fname, hint_dir)) {
    std::error_code ec;
    if (fs::is_regular_file(p, ec)) return p;
  }
  if (gender != "NEUTRAL") {
    return find_smplx_model_file("NEUTRAL", hint_dir);
  }
  throw std::runtime_error(
      "Cannot locate " + fname +
      "; pass --smplx-dir <dir> or set SPARK_BODY_MODELS_DIR / EMR_BODY_MODELS_DIR");
}

emr::HumanMotion load_smplx_pure_eigen(const std::filesystem::path& npz_path,
                                       const std::filesystem::path& smplx_dir) {
  const emr::SmplxParams p = emr::read_smplx_npz(npz_path, std::nullopt, {}, {});
  const auto model_file = find_smplx_model_file(p.gender, smplx_dir);
  auto cache = umr::load_cache_fields(
      model_file,
      {"v_template", "shapedirs", "J_regressor", "kintree_table", "hands_meanl", "hands_meanr"});
  for (auto& [k, arr] : cache) arr = to_c_contiguous(arr);

  const auto& v_tmpl_a = require_field(cache, "v_template");
  const auto& dirs_a = require_field(cache, "shapedirs");
  const auto& jreg_a = require_field(cache, "J_regressor");
  const auto& kin_a = require_field(cache, "kintree_table");

  if (v_tmpl_a.shape.size() != 2 || v_tmpl_a.shape[1] != 3) {
    throw std::runtime_error("Invalid SMPL-X v_template shape");
  }
  const std::size_t n_verts = v_tmpl_a.shape[0];
  if (dirs_a.shape.size() != 3 || dirs_a.shape[0] != n_verts || dirs_a.shape[1] != 3) {
    throw std::runtime_error("Invalid SMPL-X shapedirs shape");
  }
  const std::size_t total_dirs = dirs_a.shape[2];
  const std::size_t avail_betas = total_dirs < 300 ? 10 : 300;
  const std::size_t num_betas = std::min<std::size_t>(
      static_cast<std::size_t>(p.betas.size()), avail_betas);

  Eigen::MatrixXd V(n_verts, 3);
  if (p.template_vertices.has_value()) {
    const auto tv = to_c_contiguous(*p.template_vertices);
    for (std::size_t v = 0; v < n_verts; ++v) {
      for (int c = 0; c < 3; ++c) {
        V(static_cast<Eigen::Index>(v), c) = emr::detail::numeric_value(tv, v * 3 + c);
      }
    }
  } else {
    for (std::size_t v = 0; v < n_verts; ++v) {
      for (int c = 0; c < 3; ++c) {
        V(static_cast<Eigen::Index>(v), c) =
            static_cast<double>(static_cast<float>(emr::detail::numeric_value(v_tmpl_a, v * 3 + c)));
      }
    }
  }
  for (std::size_t b = 0; b < num_betas; ++b) {
    const double beta_b = p.betas[static_cast<Eigen::Index>(b)];
    if (beta_b == 0.0) continue;
    for (std::size_t v = 0; v < n_verts; ++v) {
      for (int c = 0; c < 3; ++c) {
        const double d = static_cast<double>(
            static_cast<float>(emr::detail::numeric_value(dirs_a, (v * 3 + c) * total_dirs + b)));
        V(static_cast<Eigen::Index>(v), c) += beta_b * d;
      }
    }
  }

  if (jreg_a.shape.size() != 2 || jreg_a.shape[0] != 55 || jreg_a.shape[1] != n_verts) {
    throw std::runtime_error("Invalid SMPL-X J_regressor shape");
  }
  Eigen::MatrixXd J_reg(55, n_verts);
  for (std::size_t j = 0; j < 55; ++j) {
    for (std::size_t v = 0; v < n_verts; ++v) {
      J_reg(static_cast<Eigen::Index>(j), static_cast<Eigen::Index>(v)) =
          static_cast<double>(static_cast<float>(emr::detail::numeric_value(jreg_a, j * n_verts + v)));
    }
  }
  const Eigen::MatrixXd rest_J = J_reg * V;  // 55 x 3

  Eigen::Matrix<double, 55, 3> hand_mean = Eigen::Matrix<double, 55, 3>::Zero();
  if (!p.flat_hand_mean) {
    const auto& hml = require_field(cache, "hands_meanl");
    const auto& hmr = require_field(cache, "hands_meanr");
    for (int j = 0; j < 15; ++j) {
      for (int c = 0; c < 3; ++c) {
        hand_mean(25 + j, c) = emr::detail::numeric_value(hml, static_cast<std::size_t>(j * 3 + c));
        hand_mean(40 + j, c) = emr::detail::numeric_value(hmr, static_cast<std::size_t>(j * 3 + c));
      }
    }
  }

  emr::HumanMotion out;
  out.human_model = "smplx";
  out.fps = p.fps;
  out.floor_z = p.floor_z;
  out.joint_names = emr::smplx_joint_names();
  out.rest_ground = V.col(1).minCoeff();
  out.rest_up = Eigen::Vector3d(0.0, 1.0, 0.0);
  out.parents.resize(55);
  out.rest_positions.resize(55);
  for (int j = 0; j < 55; ++j) {
    int parent = j == 0 ? -1 : static_cast<int>(emr::detail::numeric_value(kin_a, static_cast<std::size_t>(j)));
    out.parents[static_cast<std::size_t>(j)] = parent;
    out.rest_positions[static_cast<std::size_t>(j)] = rest_J.row(j).transpose();
  }

  const std::size_t T = static_cast<std::size_t>(p.poses.rows());
  out.positions.resize(T * 55);
  out.rotations.resize(T * 55);
  for (std::size_t t = 0; t < T; ++t) {
    for (int j = 0; j < 55; ++j) {
      Eigen::Vector3d rv(
          p.poses(static_cast<Eigen::Index>(t), j * 3 + 0) + hand_mean(j, 0),
          p.poses(static_cast<Eigen::Index>(t), j * 3 + 1) + hand_mean(j, 1),
          p.poses(static_cast<Eigen::Index>(t), j * 3 + 2) + hand_mean(j, 2));
      const Eigen::Matrix3d R_local = rodrigues_rotvec(rv);
      const int par = out.parents[static_cast<std::size_t>(j)];
      const std::size_t idx = t * 55 + static_cast<std::size_t>(j);
      if (par < 0) {
        out.rotations[idx] = R_local;
        out.positions[idx] = out.rest_positions[0] +
                             p.translation.row(static_cast<Eigen::Index>(t)).transpose();
      } else {
        const std::size_t pidx = t * 55 + static_cast<std::size_t>(par);
        out.rotations[idx] = out.rotations[pidx] * R_local;
        out.positions[idx] =
            out.positions[pidx] +
            out.rotations[pidx] *
                (out.rest_positions[static_cast<std::size_t>(j)] -
                 out.rest_positions[static_cast<std::size_t>(par)]);
      }
    }
  }
  out.validate();
  return out;
}

HumanKeyframes resolve_roles(const std::string& model_kind,
                             const std::vector<std::string>& names) {
  auto has = [&](const std::string& n) {
    return std::find(names.begin(), names.end(), n) != names.end();
  };
  if (model_kind == "smplx" || has("pelvis")) {
    return {
        "pelvis",         "spine3",       "left_hip",       "left_knee",
        "left_ankle",     "left_foot",    "right_hip",      "right_knee",
        "right_ankle",    "right_foot",   "left_shoulder",  "left_elbow",
        "left_wrist",     "right_shoulder", "right_elbow",  "right_wrist",
    };
  }
  if (has("LeftShin")) {
    // SOMA 77-joint naming
    return {
        "Hips",           "Chest",        "LeftLeg",        "LeftShin",
        "LeftFoot",       "LeftToeBase",  "RightLeg",       "RightShin",
        "RightFoot",      "RightToeBase", "LeftArm",        "LeftForeArm",
        "LeftHand",       "RightArm",     "RightForeArm",   "RightHand",
    };
  }
  if (has("LeftUpLeg")) {
    // LAFAN1 BVH 22-joint naming
    std::string chest = has("Spine2") ? "Spine2" : (has("Spine1") ? "Spine1" : "Spine");
    return {
        "Hips",           chest,          "LeftUpLeg",      "LeftLeg",
        "LeftFoot",       has("LeftToe") ? "LeftToe" : (has("LeftToeBase") ? "LeftToeBase" : "LeftFoot"),
        "RightUpLeg",     "RightLeg",     "RightFoot",
        has("RightToe") ? "RightToe" : (has("RightToeBase") ? "RightToeBase" : "RightFoot"),
        "LeftArm",        "LeftForeArm",  "LeftHand",
        "RightArm",       "RightForeArm", "RightHand",
    };
  }
  throw std::runtime_error("Unrecognized skeleton naming convention");
}

SkeletonSequence from_emr_motion(const emr::HumanMotion& m) {
  SkeletonSequence seq;
  seq.format = m.human_model;
  seq.fps = m.fps;
  seq.floor_z = m.floor_z;
  seq.bone_names = m.joint_names;
  seq.parents = m.parents;
  seq.num_frames = m.num_frames();
  seq.positions = m.positions;
  seq.rotations = m.rotations;
  seq.roles = resolve_roles(m.human_model, m.joint_names);

  // Convert canonical rest pose (where rest_up = [0,1,0], x=left, y=up, z=forward)
  // into a standing Z-up world rest frame so R_WA = I_3!
  // Specifically, R_canon_to_zup maps x_rest(left)->+y, y_rest(up)->+z, z_rest(fwd)->+x:
  Eigen::Matrix3d R_c2w;
  if ((m.rest_up - Eigen::Vector3d::UnitY()).norm() < 1e-6) {
    R_c2w << 0.0, 0.0, 1.0,
             1.0, 0.0, 0.0,
             0.0, 1.0, 0.0;
  } else {
    R_c2w.setIdentity();
  }
  seq.rest_positions.resize(m.rest_positions.size());
  seq.rest_rotations.resize(m.rest_positions.size(), R_c2w);
  for (std::size_t i = 0; i < m.rest_positions.size(); ++i) {
    seq.rest_positions[i] = R_c2w * m.rest_positions[i];
  }
  seq.rest_up = Eigen::Vector3d::UnitZ();
  seq.rest_sole_z = (m.rest_up - Eigen::Vector3d::UnitY()).norm() < 1e-6
                        ? m.rest_ground
                        : std::min(seq.rest_positions[seq.bone_index(seq.roles.left_ankle)].z(),
                                   seq.rest_positions[seq.bone_index(seq.roles.right_ankle)].z());
  seq.contacts = detect_foot_contacts(seq);
  return seq;
}

SkeletonSequence from_bvh_file(const std::filesystem::path& path) {
  auto bvh = emr::data::load_bvh(path);
  // Strip dummy ground "Root" node if bone 1 is "Hips" with its own 6-DoF translation channels
  if (bvh.names.size() >= 2 && bvh.names[0] == "Root" && bvh.names[1] == "Hips") {
    const std::size_t old_nb = bvh.names.size();
    const std::size_t new_nb = old_nb - 1;
    const std::size_t nf = bvh.num_frames();
    bvh.names.erase(bvh.names.begin());
    bvh.offsets.erase(bvh.offsets.begin());
    bvh.parents.erase(bvh.parents.begin());
    for (int& p : bvh.parents) p -= 1;

    std::vector<Eigen::Vector3d> new_pos(nf * new_nb);
    std::vector<Eigen::Matrix3d> new_rot(nf * new_nb);
    for (std::size_t k = 0; k < nf; ++k) {
      for (std::size_t j = 0; j < new_nb; ++j) {
        new_pos[k * new_nb + j] = bvh.pos[k * old_nb + (j + 1)];
        new_rot[k * new_nb + j] = bvh.rot[k * old_nb + (j + 1)];
      }
    }
    bvh.pos = std::move(new_pos);
    bvh.rot = std::move(new_rot);
  }
  // If raw mocap is >= 100 Hz (e.g. 120 Hz SOMA), subsample cleanly to ~30 Hz for standard TO dt
  if (bvh.fps >= 100.0 && bvh.num_frames() >= 40) {
    const std::size_t step = static_cast<std::size_t>(std::llround(bvh.fps / 30.0));
    if (step >= 2) {
      const std::size_t nb = bvh.names.size();
      const std::size_t old_nf = bvh.num_frames();
      const std::size_t new_nf = (old_nf + step - 1) / step;
      std::vector<Eigen::Vector3d> sub_pos(new_nf * nb);
      std::vector<Eigen::Matrix3d> sub_rot(new_nf * nb);
      for (std::size_t k = 0; k < new_nf; ++k) {
        const std::size_t src_k = k * step;
        for (std::size_t j = 0; j < nb; ++j) {
          sub_pos[k * nb + j] = bvh.pos[src_k * nb + j];
          sub_rot[k * nb + j] = bvh.rot[src_k * nb + j];
        }
      }
      bvh.pos = std::move(sub_pos);
      bvh.rot = std::move(sub_rot);
      bvh.fps /= static_cast<double>(step);
    }
  }

  SkeletonSequence seq;
  seq.format = "bvh";
  seq.fps = bvh.fps;
  seq.bone_names = bvh.names;
  seq.parents = bvh.parents;
  seq.num_frames = bvh.num_frames();
  seq.positions = bvh.pos;
  seq.rotations = bvh.rot;
  seq.roles = resolve_roles("bvh", bvh.names);

  const std::size_t nb = bvh.names.size();
  const int t_idx = seq.bone_index(seq.roles.torso);
  const int lh = seq.bone_index(seq.roles.left_hip);
  const int lk = seq.bone_index(seq.roles.left_knee);
  const int la = seq.bone_index(seq.roles.left_ankle);
  const int lf = seq.bone_index(seq.roles.left_foot);
  const int rh = seq.bone_index(seq.roles.right_hip);
  const int rk = seq.bone_index(seq.roles.right_knee);
  const int ra = seq.bone_index(seq.roles.right_ankle);
  const int rf = seq.bone_index(seq.roles.right_foot);
  const int ls = seq.bone_index(seq.roles.left_shoulder);
  const int le = seq.bone_index(seq.roles.left_elbow);
  const int lw = seq.bone_index(seq.roles.left_wrist);
  const int rs = seq.bone_index(seq.roles.right_shoulder);
  const int re = seq.bone_index(seq.roles.right_elbow);
  const int rw = seq.bone_index(seq.roles.right_wrist);

  // Estimate floor_z FIRST from 5th percentile of minimum foot height across clip
  std::vector<double> min_z;
  min_z.reserve(seq.num_frames);
  for (std::size_t k = 0; k < seq.num_frames; ++k) {
    min_z.push_back(std::min({seq.pos(k, la).z(), seq.pos(k, ra).z(),
                              seq.pos(k, lf).z(), seq.pos(k, rf).z()}));
  }
  std::sort(min_z.begin(), min_z.end());
  seq.floor_z = min_z.empty() ? 0.0 : min_z[min_z.size() / 20];

  // Pick the most upright FLAT-FOOTED standing frame best_k in the clip (never a mid-air jump frame!)
  std::size_t best_k = 0;
  double best_upright = -1e9;
  bool found_grounded = false;
  for (std::size_t k = 0; k < seq.num_frames; ++k) {
    const double lz = std::min(seq.pos(k, la).z(), seq.pos(k, lf).z()) - seq.floor_z;
    const double rz = std::min(seq.pos(k, ra).z(), seq.pos(k, rf).z()) - seq.floor_z;
    const bool grounded = (lz <= 0.06 && rz <= 0.06);
    const double h = seq.pos(k, t_idx).z() - 0.5 * (seq.pos(k, la).z() + seq.pos(k, ra).z());
    if (grounded && (!found_grounded || h > best_upright)) {
      found_grounded = true;
      best_upright = h;
      best_k = k;
    } else if (!found_grounded && h > best_upright) {
      best_upright = h;
      best_k = k;
    }
  }

  // Align pelvis horizontal heading in RIGHT-HANDED SO(3) (det == +1!):
  // +Y = horizontal(left_hip - right_hip), +Z = UnitZ, +X = +Y x +Z = (hip_lat.y(), -hip_lat.x(), 0)!
  Eigen::Vector3d hip_lat = seq.pos(best_k, lh) - seq.pos(best_k, rh);
  hip_lat.z() = 0.0;
  Eigen::Matrix3d R_yaw_align = Eigen::Matrix3d::Identity();
  if (hip_lat.norm() > 1e-4) {
    hip_lat.normalize();
    const Eigen::Vector3d fwd = hip_lat.cross(Eigen::Vector3d::UnitZ()).normalized();
    Eigen::Matrix3d R_world_pelvis;
    R_world_pelvis.col(0) = fwd;
    R_world_pelvis.col(1) = hip_lat;
    R_world_pelvis.col(2) = Eigen::Vector3d::UnitZ();
    R_yaw_align = R_world_pelvis.transpose();
  }

  seq.rest_rotations.resize(nb, Eigen::Matrix3d::Identity());
  for (std::size_t i = 0; i < nb; ++i) {
    seq.rest_rotations[i] = R_yaw_align * seq.rot(best_k, static_cast<int>(i));
  }
  // Save flat-standing world foot orientations BEFORE leg straightening so soles stay 0-deg flat!
  const Eigen::Matrix3d R_la_flat = seq.rest_rotations[static_cast<std::size_t>(la)];
  const Eigen::Matrix3d R_ra_flat = seq.rest_rotations[static_cast<std::size_t>(ra)];

  // Straighten primary limb segments into canonical T-pose (+Y/-Y arms, -Z legs)
  auto align_bone_to_dir = [&](int parent_bone, int child_bone, const Eigen::Vector3d& target_dir) {
    if (seq.parents[static_cast<std::size_t>(child_bone)] != parent_bone) return;
    const Eigen::Vector3d v_cur =
        seq.rest_rotations[static_cast<std::size_t>(parent_bone)] *
        (0.01 * bvh.offsets[static_cast<std::size_t>(child_bone)]);
    if (v_cur.norm() < 1e-6) return;
    const Eigen::Matrix3d R_corr =
        Eigen::Quaterniond::FromTwoVectors(v_cur.normalized(), target_dir.normalized())
            .toRotationMatrix();
    std::vector<bool> in_sub(nb, false);
    in_sub[static_cast<std::size_t>(parent_bone)] = true;
    seq.rest_rotations[static_cast<std::size_t>(parent_bone)] =
        R_corr * seq.rest_rotations[static_cast<std::size_t>(parent_bone)];
    for (std::size_t j = 0; j < nb; ++j) {
      const int pj = seq.parents[j];
      if (pj >= 0 && in_sub[static_cast<std::size_t>(pj)]) {
        in_sub[j] = true;
        seq.rest_rotations[j] = R_corr * seq.rest_rotations[j];
      }
    }
  };

  align_bone_to_dir(lh, lk, -Eigen::Vector3d::UnitZ());
  align_bone_to_dir(lk, la, -Eigen::Vector3d::UnitZ());
  align_bone_to_dir(rh, rk, -Eigen::Vector3d::UnitZ());
  align_bone_to_dir(rk, ra, -Eigen::Vector3d::UnitZ());

  // Restore flat-standing pitch/roll on both ankles, zeroing only residual horizontal toe yaw
  auto restore_flat_foot = [&](int ank_idx, int toe_idx, const Eigen::Matrix3d& R_flat) {
    const Eigen::Vector3d v_toe = R_flat * (0.01 * bvh.offsets[static_cast<std::size_t>(toe_idx)]);
    double yaw_off = 0.0;
    if (v_toe.head<2>().norm() > 1e-4) {
      yaw_off = std::atan2(v_toe.y(), v_toe.x());
    }
    const Eigen::Matrix3d Rz =
        Eigen::AngleAxisd(-yaw_off, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    seq.rest_rotations[static_cast<std::size_t>(ank_idx)] = Rz * R_flat;
  };
  restore_flat_foot(la, lf, R_la_flat);
  restore_flat_foot(ra, rf, R_ra_flat);

  align_bone_to_dir(ls, le, Eigen::Vector3d::UnitY());
  align_bone_to_dir(le, lw, Eigen::Vector3d::UnitY());
  align_bone_to_dir(rs, re, -Eigen::Vector3d::UnitY());
  align_bone_to_dir(re, rw, -Eigen::Vector3d::UnitY());

  for (std::size_t i = 0; i < nb; ++i) {
    if (std::abs(seq.rest_rotations[i].determinant() - 1.0) > 1e-4) {
      throw std::logic_error("BVH rest_rotation is not a proper SO(3) matrix (det != +1)");
    }
  }

  // Forward-propagate exact metric bone offsets (0.01 * bvh.offsets[i])
  seq.rest_positions.assign(nb, Eigen::Vector3d::Zero());
  for (std::size_t i = 0; i < nb; ++i) {
    const int p = bvh.parents[i];
    if (p < 0) {
      seq.rest_positions[i] = Eigen::Vector3d(0.0, 0.0, 0.95);
    } else {
      seq.rest_positions[i] =
          seq.rest_positions[static_cast<std::size_t>(p)] +
          seq.rest_rotations[static_cast<std::size_t>(p)] * (0.01 * bvh.offsets[i]);
    }
  }
  // Shift rest_positions vertically so lowest ankle/foot sits at z = 0
  seq.rest_up = Eigen::Vector3d::UnitZ();
  const double raw_sole = std::min({seq.rest_positions[la].z(), seq.rest_positions[ra].z(),
                                    seq.rest_positions[lf].z(), seq.rest_positions[rf].z()});
  for (auto& rp : seq.rest_positions) {
    rp.z() -= raw_sole;
  }
  seq.rest_sole_z = 0.0;
  seq.contacts = detect_foot_contacts(seq);
  return seq;
}

}  // namespace

int SkeletonSequence::bone_index(const std::string& name) const {
  auto it = std::find(bone_names.begin(), bone_names.end(), name);
  if (it == bone_names.end()) {
    throw std::invalid_argument("Human skeleton missing bone: " + name);
  }
  return static_cast<int>(std::distance(bone_names.begin(), it));
}

SkeletonSequence SkeletonSequence::slice(std::size_t start, std::size_t count) const {
  if (start >= num_frames) throw std::out_of_range("slice start out of range");
  const std::size_t end = std::min(num_frames, start + count);
  const std::size_t T = end - start;
  const std::size_t nb = bone_names.size();
  SkeletonSequence out = *this;
  out.num_frames = T;
  out.positions.assign(positions.begin() + static_cast<std::ptrdiff_t>(start * nb),
                       positions.begin() + static_cast<std::ptrdiff_t>(end * nb));
  out.rotations.assign(rotations.begin() + static_cast<std::ptrdiff_t>(start * nb),
                       rotations.begin() + static_cast<std::ptrdiff_t>(end * nb));
  out.contacts = detect_foot_contacts(out);
  return out;
}

SkeletonSequence SkeletonSequence::subsample(std::size_t stride) const {
  if (stride == 0) throw std::invalid_argument("stride must be positive");
  if (stride == 1) return *this;
  const std::size_t nb = bone_names.size();
  const std::size_t T = (num_frames + stride - 1) / stride;
  SkeletonSequence out = *this;
  out.fps = fps / static_cast<double>(stride);
  out.num_frames = T;
  out.positions.resize(T * nb);
  out.rotations.resize(T * nb);
  for (std::size_t k = 0; k < T; ++k) {
    const std::size_t src_k = k * stride;
    std::copy_n(positions.begin() + static_cast<std::ptrdiff_t>(src_k * nb), nb,
                out.positions.begin() + static_cast<std::ptrdiff_t>(k * nb));
    std::copy_n(rotations.begin() + static_cast<std::ptrdiff_t>(src_k * nb), nb,
                out.rotations.begin() + static_cast<std::ptrdiff_t>(k * nb));
  }
  out.contacts = detect_foot_contacts(out);
  return out;
}

FootContactSchedule detect_foot_contacts(const SkeletonSequence& seq,
                                         double height_thresh,
                                         double speed_thresh) {
  FootContactSchedule out;
  const std::size_t T = seq.num_frames;
  out.left.assign(T, ContactPhase::Swing);
  out.right.assign(T, ContactPhase::Swing);
  if (T == 0) return out;

  const int la = seq.bone_index(seq.roles.left_ankle);
  const int lf = seq.bone_index(seq.roles.left_foot);
  const int ra = seq.bone_index(seq.roles.right_ankle);
  const int rf = seq.bone_index(seq.roles.right_foot);

  auto foot_low_z = [&](std::size_t k, int ank, int toe) {
    return std::min(seq.pos(k, ank).z(), seq.pos(k, toe).z());
  };

  // Robust clip floor baseline from 5th percentile of lowest foot point
  std::vector<double> zs;
  zs.reserve(T * 2);
  for (std::size_t k = 0; k < T; ++k) {
    zs.push_back(foot_low_z(k, la, lf));
    zs.push_back(foot_low_z(k, ra, rf));
  }
  std::sort(zs.begin(), zs.end());
  const double z_floor = zs[zs.size() / 20];
  const double dt = 1.0 / std::max(seq.fps, 1e-6);

  auto classify_side = [&](int ank, int toe, std::vector<ContactPhase>& dst) {
    std::vector<bool> raw(T, false);
    for (std::size_t k = 0; k < T; ++k) {
      const double h = foot_low_z(k, ank, toe) - z_floor;
      double speed = 0.0;
      if (T > 1) {
        const std::size_t k0 = k > 0 ? k - 1 : 0;
        const std::size_t k1 = k + 1 < T ? k + 1 : T - 1;
        const double span = static_cast<double>(k1 - k0) * dt;
        speed = (seq.pos(k1, ank) - seq.pos(k0, ank)).norm() / std::max(span, 1e-9);
      }
      raw[k] = (h <= height_thresh) && (speed <= speed_thresh);
    }
    // Fill 1-2 frame micro-gaps and drop 1-frame spikes
    for (std::size_t k = 1; k + 1 < T; ++k) {
      if (!raw[k] && raw[k - 1] && raw[k + 1]) raw[k] = true;
    }
    for (std::size_t k = 1; k + 1 < T; ++k) {
      if (raw[k] && !raw[k - 1] && !raw[k + 1]) raw[k] = false;
    }
    for (std::size_t k = 0; k < T; ++k) {
      if (!raw[k]) {
        dst[k] = ContactPhase::Swing;
      } else if (k == 0 || !raw[k - 1]) {
        dst[k] = ContactPhase::FirstContact;
      } else {
        dst[k] = ContactPhase::Stance;
      }
    }
  };

  classify_side(la, lf, out.left);
  classify_side(ra, rf, out.right);
  return out;
}

bool has_smplx_model(const std::filesystem::path& smplx_model_dir) {
  namespace fs = std::filesystem;
  for (const auto& p : smplx_candidate_paths("SMPLX_NEUTRAL.npz", smplx_model_dir)) {
    std::error_code ec;
    if (fs::is_regular_file(p, ec)) return true;
  }
  return false;
}

SkeletonSequence load_human_sequence(const std::filesystem::path& motion_path,
                                     const std::filesystem::path& smplx_model_dir,
                                     std::optional<std::size_t> max_frames) {
  auto ext = motion_path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

  SkeletonSequence seq;
  if (ext == ".bvh") {
    seq = from_bvh_file(motion_path);
  } else if (ext == ".npz") {
    // Check whether it is SOMA or SMPL-X
    auto cache = umr::load_cache(motion_path);
    bool is_soma = false;
    for (const auto& [k, a] : cache) {
      (void)a;
      if (k == "identity_model_type" || k == "joint_rotations" || k == "global_rotations") {
        is_soma = true;
        break;
      }
    }
    if (is_soma) {
      seq = from_emr_motion(emr::load_motion_npz(motion_path));
    } else {
      seq = from_emr_motion(load_smplx_pure_eigen(motion_path, smplx_model_dir));
    }
  } else {
    throw std::invalid_argument("Unsupported motion file extension: " + motion_path.string());
  }

  if (max_frames.has_value() && *max_frames > 0 && *max_frames < seq.num_frames) {
    seq = seq.slice(0, *max_frames);
  }
  return seq;
}

namespace {
umr::Array matrix_to_npy(const Eigen::MatrixXd& m) {
  const std::size_t r = static_cast<std::size_t>(m.rows());
  const std::size_t c = static_cast<std::size_t>(m.cols());
  std::vector<std::byte> bytes(r * c * sizeof(double));
  auto* dst = reinterpret_cast<double*>(bytes.data());
  for (std::size_t i = 0; i < r; ++i) {
    for (std::size_t j = 0; j < c; ++j) {
      dst[i * c + j] = m(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j));
    }
  }
  return umr::make_array("<f8", {r, c}, false, std::move(bytes));
}

umr::Array scalar_f64_npy(double v) {
  std::vector<std::byte> bytes(sizeof(double));
  std::memcpy(bytes.data(), &v, sizeof(double));
  return umr::make_array("<f8", {}, false, std::move(bytes));
}

umr::Array strings_to_unicode_npy(const std::vector<std::string>& items) {
  std::size_t max_len = 1;
  for (const auto& s : items) max_len = std::max(max_len, s.size());
  std::vector<std::byte> bytes(items.size() * max_len * 4, std::byte{0});
  for (std::size_t i = 0; i < items.size(); ++i) {
    auto* dst = reinterpret_cast<std::uint32_t*>(bytes.data() + i * max_len * 4);
    for (std::size_t ch = 0; ch < items[i].size(); ++ch) {
      dst[ch] = static_cast<unsigned char>(items[i][ch]);
    }
  }
  return umr::make_array("<U" + std::to_string(max_len), {items.size()}, false, std::move(bytes));
}
}  // namespace

void save_spark_npz(const std::filesystem::path& out_path,
                    const std::string& robot_name,
                    double fps,
                    const std::vector<std::string>& joint_names,
                    const Eigen::MatrixXd& qpos_htmr,
                    const Eigen::MatrixXd* qvel,
                    const Eigen::MatrixXd* qacc,
                    const Eigen::MatrixXd* torques,
                    const Eigen::MatrixXd* wrenches,
                    const FootContactSchedule* contacts) {
  std::filesystem::create_directories(out_path.parent_path().empty()
                                          ? std::filesystem::current_path()
                                          : out_path.parent_path());
  umr::Cache cache;
  cache.emplace_back("robot", strings_to_unicode_npy({robot_name}));
  cache.emplace_back("fps", scalar_f64_npy(fps));
  cache.emplace_back("joint_names", strings_to_unicode_npy(joint_names));
  cache.emplace_back("q", matrix_to_npy(qpos_htmr));
  cache.emplace_back("qpos", matrix_to_npy(qpos_htmr));
  if (qvel) cache.emplace_back("qvel", matrix_to_npy(*qvel));
  if (qacc) cache.emplace_back("qacc", matrix_to_npy(*qacc));
  if (torques) cache.emplace_back("torques", matrix_to_npy(*torques));
  if (wrenches) cache.emplace_back("contact_wrenches", matrix_to_npy(*wrenches));
  if (contacts) {
    const std::size_t T = contacts->left.size();
    Eigen::MatrixXd cmat(static_cast<Eigen::Index>(T), 2);
    for (std::size_t k = 0; k < T; ++k) {
      cmat(static_cast<Eigen::Index>(k), 0) = static_cast<double>(contacts->left[k]);
      cmat(static_cast<Eigen::Index>(k), 1) = static_cast<double>(contacts->right[k]);
    }
    cache.emplace_back("contact_labels", matrix_to_npy(cmat));
  }
  umr::save_cache(out_path, cache, true);
}

}  // namespace htmr::spark
