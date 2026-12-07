#include <cmath>
#include <filesystem>
#include <iostream>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <random>
#include <stdexcept>
#include <string>

#include "emr/kinematics/robot.hpp"
#include "spark/core/human_urdf.hpp"
#include "spark/core/ik.hpp"
#include "spark/core/robot_spec.hpp"
#include "spark/io/motion_io.hpp"

namespace fs = std::filesystem;

namespace {

void require(bool cond, const std::string& msg) {
  if (!cond) throw std::runtime_error("TEST FAILED: " + msg);
}

// Synthetic 12-DoF biped constructed via the exact same RobotSpec & RobotRegistry contract
// as real JSON-configured humanoids (Rule 2: symmetric synthetic test entity + factory registry).
htmr::spark::RobotSpec make_synthetic_biped_spec() {
  using namespace htmr::spark;
  const std::string urdf_xml = R"(
<robot name="synthetic_biped">
  <link name="pelvis"><inertial><origin xyz="0 0 0"/><mass value="5.0"/><inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/></inertial></link>
  <link name="torso"><inertial><origin xyz="0 0 0.15"/><mass value="8.0"/><inertia ixx="0.08" ixy="0" ixz="0" iyy="0.08" iyz="0" izz="0.08"/></inertial></link>
  <joint name="waist_pitch" type="revolute"><origin xyz="0 0 0.10"/><parent link="pelvis"/><child link="torso"/><axis xyz="0 1 0"/><limit lower="-1.0" upper="1.0" effort="80" velocity="10"/></joint>
  <link name="l_hip"><inertial><origin xyz="0 0 0"/><mass value="1.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <joint name="l_hip_pitch" type="revolute"><origin xyz="0 0.10 0"/><parent link="pelvis"/><child link="l_hip"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="90" velocity="12"/></joint>
  <link name="l_knee"><inertial><origin xyz="0 0 -0.15"/><mass value="1.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <joint name="l_knee_pitch" type="revolute"><origin xyz="0 0 -0.30"/><parent link="l_hip"/><child link="l_knee"/><axis xyz="0 1 0"/><limit lower="0.0" upper="2.2" effort="90" velocity="12"/></joint>
  <link name="l_ankle"><inertial><origin xyz="0 0 0"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/></inertial></link>
  <joint name="l_ankle_pitch" type="revolute"><origin xyz="0 0 -0.30"/><parent link="l_knee"/><child link="l_ankle"/><axis xyz="0 1 0"/><limit lower="-0.8" upper="0.8" effort="50" velocity="12"/></joint>
  <link name="r_hip"><inertial><origin xyz="0 0 0"/><mass value="1.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <joint name="r_hip_pitch" type="revolute"><origin xyz="0 -0.10 0"/><parent link="pelvis"/><child link="r_hip"/><axis xyz="0 1 0"/><limit lower="-1.5" upper="1.5" effort="90" velocity="12"/></joint>
  <link name="r_knee"><inertial><origin xyz="0 0 -0.15"/><mass value="1.5"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial></link>
  <joint name="r_knee_pitch" type="revolute"><origin xyz="0 0 -0.30"/><parent link="r_hip"/><child link="r_knee"/><axis xyz="0 1 0"/><limit lower="0.0" upper="2.2" effort="90" velocity="12"/></joint>
  <link name="r_ankle"><inertial><origin xyz="0 0 0"/><mass value="0.8"/><inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/></inertial></link>
  <joint name="r_ankle_pitch" type="revolute"><origin xyz="0 0 -0.30"/><parent link="r_knee"/><child link="r_ankle"/><axis xyz="0 1 0"/><limit lower="-0.8" upper="0.8" effort="50" velocity="12"/></joint>
  <link name="l_shoulder"><inertial><origin xyz="0 0 0"/><mass value="0.6"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.003"/></inertial></link>
  <joint name="l_sh_pitch" type="revolute"><origin xyz="0 0.16 0.22"/><parent link="torso"/><child link="l_shoulder"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="30" velocity="12"/></joint>
  <link name="l_elbow"><inertial><origin xyz="0 0 0"/><mass value="0.5"/><inertia ixx="0.002" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial></link>
  <joint name="l_el_pitch" type="revolute"><origin xyz="0 0.18 0"/><parent link="l_shoulder"/><child link="l_elbow"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0" effort="30" velocity="12"/></joint>
  <link name="l_wrist"><inertial><origin xyz="0 0 0"/><mass value="0.3"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>
  <joint name="l_wr_yaw" type="revolute"><origin xyz="0 0.16 0"/><parent link="l_elbow"/><child link="l_wrist"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0" effort="20" velocity="12"/></joint>
  <link name="r_shoulder"><inertial><origin xyz="0 0 0"/><mass value="0.6"/><inertia ixx="0.003" ixy="0" ixz="0" iyy="0.003" iyz="0" izz="0.003"/></inertial></link>
  <joint name="r_sh_pitch" type="revolute"><origin xyz="0 -0.16 0.22"/><parent link="torso"/><child link="r_shoulder"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="30" velocity="12"/></joint>
  <link name="r_elbow"><inertial><origin xyz="0 0 0"/><mass value="0.5"/><inertia ixx="0.002" ixy="0" ixz="0" iyy="0.002" iyz="0" izz="0.002"/></inertial></link>
  <joint name="r_el_pitch" type="revolute"><origin xyz="0 -0.18 0"/><parent link="r_shoulder"/><child link="r_elbow"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0" effort="30" velocity="12"/></joint>
  <link name="r_wrist"><inertial><origin xyz="0 0 0"/><mass value="0.3"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial></link>
  <joint name="r_wr_yaw" type="revolute"><origin xyz="0 -0.16 0"/><parent link="r_elbow"/><child link="r_wrist"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0" effort="20" velocity="12"/></joint>
</robot>
)";
  RobotSpec spec;
  spec.name = "synthetic_biped";
  spec.root_link = "pelvis";
  spec.default_base_height = 0.63;
  spec.ankle_sole_offset_z = -0.03;
  spec.friction_mu = 0.7;
  pinocchio::urdf::buildModelFromXML(urdf_xml, pinocchio::JointModelFreeFlyer(), spec.model);

  const int nj = spec.model.nv - kFloatingBaseTangentDim;
  for (pinocchio::JointIndex jid = 2; jid < spec.model.joints.size(); ++jid) {
    if (spec.model.nvs[jid] == 1) spec.actuated_joint_names.push_back(spec.model.names[jid]);
  }
  spec.q_lower = spec.model.lowerPositionLimit.tail(nj);
  spec.q_upper = spec.model.upperPositionLimit.tail(nj);
  spec.v_limit = spec.model.velocityLimit.tail(nj);
  spec.tau_limit = spec.model.effortLimit.tail(nj);

  spec.keyframes = {"pelvis",  "torso",      "l_hip",   "l_knee",     "l_ankle",
                    "r_hip",   "r_knee",     "r_ankle", "l_shoulder", "l_elbow",
                    "l_wrist", "r_shoulder", "r_elbow", "r_wrist"};
  spec.keyframe_ids = {
      spec.require_frame("pelvis"),     spec.require_frame("torso"),
      spec.require_frame("l_hip"),      spec.require_frame("l_knee"),
      spec.require_frame("l_ankle"),    spec.require_frame("r_hip"),
      spec.require_frame("r_knee"),     spec.require_frame("r_ankle"),
      spec.require_frame("l_shoulder"), spec.require_frame("l_elbow"),
      spec.require_frame("l_wrist"),    spec.require_frame("r_shoulder"),
      spec.require_frame("r_elbow"),    spec.require_frame("r_wrist"),
  };
  spec.left_wrist_rot_dofs = 1;
  spec.right_wrist_rot_dofs = 1;
  spec.left_foot_box = {0.08, 0.035, Eigen::Vector3d(0.0, 0.0, -0.03), {}};
  spec.right_foot_box = {0.08, 0.035, Eigen::Vector3d(0.0, 0.0, -0.03), {}};

  const pinocchio::JointIndex la_parent =
      spec.model.frames[spec.keyframe_ids.left_ankle].parentJoint;
  const pinocchio::SE3 la_placement = spec.model.frames[spec.keyframe_ids.left_ankle].placement;
  const pinocchio::JointIndex ra_parent =
      spec.model.frames[spec.keyframe_ids.right_ankle].parentJoint;
  const pinocchio::SE3 ra_placement = spec.model.frames[spec.keyframe_ids.right_ankle].placement;
  const pinocchio::SE3 sole_rel(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.0, -0.03));
  spec.left_sole_frame = spec.model.addFrame(
      pinocchio::Frame("spark_left_sole", la_parent, spec.keyframe_ids.left_ankle,
                       la_placement * sole_rel, pinocchio::OP_FRAME));
  spec.right_sole_frame = spec.model.addFrame(
      pinocchio::Frame("spark_right_sole", ra_parent, spec.keyframe_ids.right_ankle,
                       ra_placement * sole_rel, pinocchio::OP_FRAME));

  spec.cached_zero_standing_q = pinocchio::neutral(spec.model);
  spec.cached_zero_standing_q[2] = spec.default_base_height;
  spec.cached_neutral_standing_q = spec.cached_zero_standing_q;
  spec.cached_tpose_q = spec.cached_zero_standing_q;
  spec.validate();
  return spec;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace htmr::spark;
  try {
    const fs::path repo = argc > 1 ? fs::path(argv[1]) : fs::current_path();
    std::cout << "[SPARK Stage 1 Test] repo=" << repo.string() << "\n";

    // 0. Verify factory registry & synthetic test entity contract (Rule 1 & Rule 2: zero external
    // assets)
    {
      RobotRegistry reg;
      reg.register_alias("mock", "synthetic_biped");
      reg.register_factory("synthetic_biped",
                           [](const SparkRoots&) { return make_synthetic_biped_spec(); });
      const RobotSpec mock_rob = reg.load("mock");
      require(mock_rob.name == "synthetic_biped" && mock_rob.actuated_joint_names.size() == 13,
              "Factory registry loads synthetic robot via alias");
    }

    // 1. Load both target robots: Unitree G1 (29-DoF) & HighTorque PiPlus (22-DoF)
    const RobotSpec g1 = load_robot_spec("unitree_g1", repo);
    const RobotSpec piplus = load_robot_spec("piplus_40v_0908", repo);

    require(g1.actuated_joint_names.size() == 29, "G1 must have 29 actuated joints");
    require(g1.track_wrist_orientation() && g1.num_end_effectors() == 4,
            "G1 has 3-DoF wrists -> N_EE must be 4");

    require(piplus.actuated_joint_names.size() == 22, "PiPlus must have 22 actuated joints");
    require(!piplus.track_wrist_orientation() && piplus.num_end_effectors() == 2,
            "PiPlus has <3 wrist DoFs -> must auto-drop wrist orientation (N_EE=2)");

    std::cout << "  G1 foot box (X, Y) = (" << g1.left_foot_box.half_length_x << ", "
              << g1.left_foot_box.half_width_y << ") m\n";
    std::cout << "  PiPlus foot box (X, Y) = (" << piplus.left_foot_box.half_length_x << ", "
              << piplus.left_foot_box.half_width_y << ") m\n";
    require(g1.left_foot_box.half_length_x > 0.05 && g1.left_foot_box.half_width_y > 0.02,
            "G1 foot AABB dimensions reasonable");
    require(piplus.left_foot_box.half_length_x > 0.04 && piplus.left_foot_box.half_width_y > 0.02,
            "PiPlus foot AABB dimensions reasonable");

    // 2. Verify PiPlus URDF FK parity (< 1e-12) between Pinocchio and RobotKinematics::from_urdf
    {
      const auto emr_piplus = htmr::emr::RobotKinematics::from_urdf(piplus.urdf_path.string(),
                                                                    piplus.actuated_joint_names);
      pinocchio::Data pdata(piplus.model);
      constexpr std::mt19937::result_type kDeterministicSeed = 42U;
      std::mt19937 rng(kDeterministicSeed);  // NOLINT(bugprone-random-generator-seed)
      std::uniform_real_distribution<double> u01(-1.0, 1.0);

      double max_pos_err = 0.0;
      double max_rot_err = 0.0;
      for (int trial = 0; trial < 50; ++trial) {
        Eigen::VectorXd q_pin(piplus.model.nq);
        q_pin.head<3>() = Eigen::Vector3d(u01(rng), u01(rng), 0.4 + 0.2 * u01(rng));
        Eigen::Quaterniond rq(1.0 + 0.3 * u01(rng), 0.5 * u01(rng), 0.5 * u01(rng), 0.5 * u01(rng));
        rq.normalize();
        q_pin[kPinQuatXIdx] = rq.x();
        q_pin[kPinQuatYIdx] = rq.y();
        q_pin[kPinQuatZIdx] = rq.z();
        q_pin[kPinQuatWIdx] = rq.w();
        for (int j = 0; j < 22; ++j) {
          const double lo = piplus.q_lower[j];
          const double hi = piplus.q_upper[j];
          q_pin[kFloatingBaseConfigDim + j] = 0.5 * (lo + hi) + 0.45 * (hi - lo) * u01(rng);
        }
        pinocchio::forwardKinematics(piplus.model, pdata, q_pin);
        pinocchio::updateFramePlacements(piplus.model, pdata);

        const Eigen::VectorXd q_emr = piplus.to_htmr_q(q_pin);
        const auto pose_emr = emr_piplus.forward(q_emr);

        for (const auto& [role, lname] : piplus.keyframes.all_named_links()) {
          (void)role;
          const auto& oMf = pdata.oMf[piplus.require_frame(lname)];
          const Eigen::Matrix4d T_emr = emr_piplus.frame(pose_emr, lname);
          max_pos_err =
              std::max(max_pos_err, (oMf.translation() - T_emr.topRightCorner<3, 1>()).norm());
          max_rot_err =
              std::max(max_rot_err, (oMf.rotation() - T_emr.topLeftCorner<3, 3>()).norm());
        }
      }
      std::cout << "  PiPlus 50-pose FK parity: max_pos_err=" << max_pos_err
                << " max_rot_err=" << max_rot_err << "\n";
      require(max_pos_err < 1e-12 && max_rot_err < 1e-12, "PiPlus FK parity < 1e-12");
    }

    // 3. Load real SOMA fixture & verify uncalibrated Human URDF identity replay (< 1e-12)
    const auto soma_seq = load_human_sequence(repo / "native/emr/human/fixtures/soma-random.npz");
    {
      const auto raw_urdf = build_human_urdf(soma_seq);
      const auto q_hum = extract_human_generalized_coords(soma_seq, raw_urdf);
      std::vector<Eigen::Vector3d> lpos;
      std::vector<Eigen::Matrix3d> lrot;
      replay_human_urdf(raw_urdf, q_hum, lpos, lrot);

      const std::size_t nb = soma_seq.bone_names.size();
      double max_p = 0.0;
      double max_r = 0.0;
      for (std::size_t k = 0; k < soma_seq.num_frames; ++k) {
        for (std::size_t i = 0; i < nb; ++i) {
          max_p = std::max(max_p, (lpos[k * nb + i] - soma_seq.pos(k, static_cast<int>(i))).norm());
          const Eigen::Matrix3d R_rec = lrot[k * nb + i] * raw_urdf.R_BL[i].transpose();
          max_r = std::max(max_r, (R_rec - soma_seq.rot(k, static_cast<int>(i))).norm());
        }
      }
      std::cout << "  Human URDF identity replay (SOMA): max_pos_err=" << max_p
                << " max_rot_err=" << max_r << "\n";
      require(max_p < 1e-12 && max_r < 1e-12, "Human URDF identity replay < 1e-12");
    }

    // 4. Verify 5-group rest-pose calibration geometry (< 1e-9) on G1, PiPlus, AND synthetic biped
    const RobotSpec synth = make_synthetic_biped_spec();
    for (const RobotSpec* rob : {&g1, &piplus, &synth}) {
      const auto cal_ref = build_calibrated_reference(soma_seq, *rob, true);
      const auto corr_A = cal_ref.calibrated_human_urdf.rest_link_positions_in_A();
      pinocchio::Data rdata(rob->model);
      pinocchio::forwardKinematics(rob->model, rdata, rob->zero_standing_q());
      pinocchio::updateFramePlacements(rob->model, rdata);
      auto rpos = [&](pinocchio::FrameIndex fid) { return rdata.oMf[fid].translation(); };
      auto cpos = [&](const std::string& b) {
        return corr_A[static_cast<std::size_t>(cal_ref.calibrated_human_urdf.link_index(b))];
      };
      const auto& hr = soma_seq.roles;
      const auto& rk = rob->keyframe_ids;

      const double err_ls =
          ((cpos(hr.left_shoulder) - cpos(hr.waist)) - (rpos(rk.left_shoulder) - rpos(rk.waist)))
              .norm();
      const double err_rs =
          ((cpos(hr.right_shoulder) - cpos(hr.waist)) - (rpos(rk.right_shoulder) - rpos(rk.waist)))
              .norm();
      const double err_la =
          ((cpos(hr.left_ankle) - cpos(hr.waist)) - (rpos(rk.left_ankle) - rpos(rk.waist))).norm();
      const double err_ra =
          ((cpos(hr.right_ankle) - cpos(hr.waist)) - (rpos(rk.right_ankle) - rpos(rk.waist)))
              .norm();
      const double err_l_up = std::abs((cpos(hr.left_elbow) - cpos(hr.left_shoulder)).norm() -
                                       (rpos(rk.left_elbow) - rpos(rk.left_shoulder)).norm());
      const double err_l_fo = std::abs((cpos(hr.left_wrist) - cpos(hr.left_elbow)).norm() -
                                       (rpos(rk.left_wrist) - rpos(rk.left_elbow)).norm());
      std::cout << "  5-group rest calibration [" << rob->name
                << "]: max_body_leg_err=" << std::max({err_ls, err_rs, err_la, err_ra})
                << " arm_len_err=" << std::max(err_l_up, err_l_fo) << "\n";
      require(std::max({err_ls, err_rs, err_la, err_ra, err_l_up, err_l_fo}) < 1e-9,
              "5-group rest calibration error < 1e-9 on " + rob->name);

      const std::string xml = cal_ref.calibrated_human_urdf.to_urdf_xml();
      pinocchio::Model parsed_human;
      pinocchio::urdf::buildModelFromXML(xml, pinocchio::JointModelFreeFlyer(), parsed_human);
      require(parsed_human.njoints > 10,
              "Exported Calibrated Human URDF parses cleanly in Pinocchio");
    }

    // 5. Verify canonical robot aliases
    {
      require(canonical_robot_name("g1") == "unitree_g1", "g1 alias resolves to unitree_g1");
      require(canonical_robot_name("piplus") == "piplus_40v_0908",
              "piplus alias resolves to piplus_40v_0908");
      const RobotSpec g1_alias = load_robot_spec("g1", repo);
      const RobotSpec pi_alias = load_robot_spec("piplus", repo);
      require(g1_alias.name == "unitree_g1" && pi_alias.name == "piplus_40v_0908",
              "Alias load_robot_spec succeeds");
    }

    // 6. Real SMPL-X 3945-frame dance1_subject2 benchmark (when SMPLX_NEUTRAL.npz is configured)
    const fs::path dance_npz = repo / "sample_data/lafan1_smplx/dance1_subject2.npz";
    if (fs::exists(dance_npz) && has_smplx_model()) {
      const auto dance_full = load_human_sequence(dance_npz, {}, 300);
      for (const RobotSpec* rob : {&g1, &piplus}) {
        const auto ref_uncal = build_calibrated_reference(dance_full, *rob, false);
        const auto ref_spark = build_calibrated_reference(dance_full, *rob, true);
        const auto ik_uncal = solve_stage1_ik(*rob, ref_uncal);
        const auto ik_spark = solve_stage1_ik(*rob, ref_spark);

        std::cout << "  [Dance 300f | " << rob->name
                  << "] Uncalibrated Empbpe=" << ik_uncal.metrics.mpbpe_cm
                  << " cm -> SPARK Calibrated Empbpe=" << ik_spark.metrics.mpbpe_cm
                  << " cm (EE rot=" << ik_spark.metrics.mean_ee_rot_err_deg
                  << " deg, FPS=" << ik_spark.metrics.fps_throughput << ")\n";

        require(ik_spark.metrics.nonfinite_count == 0, "Zero nonfinite values");
        require(ik_spark.metrics.max_joint_limit_violation <= 1e-9, "Zero joint limit violation");
        require(ik_spark.metrics.max_vel_limit_violation <= 1e-9, "Zero velocity limit violation");
        require(ik_spark.metrics.mpbpe_cm < ik_uncal.metrics.mpbpe_cm,
                "SPARK calibration must strictly reduce Empbpe vs uncalibrated IK");
      }
    }

    std::cout << "[SPARK Stage 1 Test] ALL PASSED!\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
}
