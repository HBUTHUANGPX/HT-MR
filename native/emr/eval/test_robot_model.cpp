// Standalone CTest-compatible consumer of generate_robot_model_oracle.cpp
// output. Usage: htmr-test-emr-robot-model ORACLE.json [ORACLE.json ...]
// Integration (in the caller-owned CMakeLists.txt):
//   add_executable(htmr-test-emr-robot-model test_robot_model.cpp)
//   target_link_libraries(htmr-test-emr-robot-model PRIVATE
//   htmr-emr-evaluation) add_test(NAME emr.robot_model_reference
//     COMMAND htmr-test-emr-robot-model ${ROBOT_MODEL_ORACLE_FILES})
// Generated JSON/NPZ/model assets and test binaries stay outside the source
// tree.
#include "locomotion.hpp"
#include "robot_model.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>

namespace {
using namespace htmr::emr::eval;
using V = umr::Value;
using NamePair = std::pair<std::string, std::string>;
size_t scalars = 0;
double max_error = 0;
void require(bool ok, const std::string &label) {
  if (!ok)
    throw std::runtime_error(label);
}
const V &field(const V &v, const std::string &key) {
  const auto *p = v.find(key);
  require(p != nullptr, "missing oracle field: " + key);
  return *p;
}
double number(const V &v) {
  if (v.kind == V::Kind::Integer)
    return std::stod(v.text);
  require(v.kind == V::Kind::Float, "expected oracle number");
  return v.real;
}
void scalar(double actual, const V &expected, const std::string &label) {
  ++scalars;
  double value = number(expected);
  if (std::isnan(value)) {
    require(std::isnan(actual), label + ": NaN padding differs");
  } else if (std::isinf(value)) {
    require(actual == value, label + ": infinity differs");
  } else {
    double error = std::abs(actual - value);
    require(std::isfinite(actual) && error <= 2e-12 + 2e-12 * std::abs(value),
            label + ": numeric mismatch");
    max_error = std::max(max_error, error);
  }
}
void matrix(const Matrix &actual, const V &expected, const std::string &label) {
  require(expected.kind == V::Kind::Array &&
              actual.rows() == Eigen::Index(expected.items.size()),
          label + ": rows");
  for (Eigen::Index i = 0; i < actual.rows(); ++i) {
    const auto &row = expected.items[i];
    require(row.kind == V::Kind::Array &&
                actual.cols() == Eigen::Index(row.items.size()),
            label + ": columns");
    for (Eigen::Index j = 0; j < actual.cols(); ++j)
      scalar(actual(i, j), row.items[j],
             label + "[" + std::to_string(i) + "," + std::to_string(j) + "]");
  }
}
void vector(const Eigen::VectorXd &actual, const V &expected,
            const std::string &label) {
  require(expected.kind == V::Kind::Array &&
              actual.size() == Eigen::Index(expected.items.size()),
          label + ": size");
  for (Eigen::Index i = 0; i < actual.size(); ++i)
    scalar(actual[i], expected.items[i], label + "[" + std::to_string(i) + "]");
}
void keypoints(const std::map<std::string, Matrix> &actual, const V &expected,
               const std::string &label) {
  require(actual.size() == expected.entries.size(), label + ": key count");
  for (const auto &[name, value] : expected.entries) {
    require(actual.contains(name), label + ": missing " + name);
    matrix(actual.at(name), value, label + "." + name);
  }
}
void geometry(const GeometryTrajectory &actual, const V &expected,
              const std::string &label) {
  vector(actual.floor_pen_body, field(expected, "floor_pen_body"),
         label + ".floor");
  vector(actual.self_pen, field(expected, "self_pen"), label + ".self");
  for (int side = 0; side < 2; ++side) {
    const auto &radii = field(expected, "foot_radius").items.at(side);
    vector(actual.foot_radius[side], radii, label + ".radius");
    const auto &frames = field(expected, "foot_points").items.at(side).items;
    const auto &lowest = field(expected, "lowest_indices").items.at(side).items;
    require(actual.foot_points[side].size() == frames.size() &&
                lowest.size() == frames.size(),
            label + ": frame count");
    for (size_t t = 0; t < frames.size(); ++t) {
      const auto &points = actual.foot_points[side][t];
      matrix(points, frames[t], label + ".foot_points");
      require(points.cols() == 3 &&
                  points.rows() == actual.foot_radius[side].size(),
              label + ": sole dimensions");
      // Strict < deliberately preserves the first index at tied heights, like
      // numpy.nanargmin. This catches a hull reordering despite equal depths.
      int index = -1;
      double height = std::numeric_limits<double>::infinity();
      for (Eigen::Index i = 0; i < points.rows(); ++i) {
        double z = points(i, 2) - actual.foot_radius[side][i];
        if (!std::isnan(z) && (index < 0 || z < height)) {
          height = z;
          index = int(i);
        }
      }
      require(index == number(lowest[t]),
              label + ": lowest-point index differs");
    }
  }
  std::map<NamePair, int> pairs;
  for (const auto &row : field(expected, "self_pairs").items)
    pairs.emplace(NamePair{row.items.at(0).text, row.items.at(1).text},
                  int(number(row.items.at(2))));
  require(actual.self_pairs == pairs, label + ": contact frame counts differ");
  std::vector<NamePair> order;
  for (const auto &row : field(expected, "self_pair_order").items)
    order.emplace_back(row.items.at(0).text, row.items.at(1).text);
  require(actual.self_pair_order == order,
          label + ": first-seen pair order differs");
  require(std::set<NamePair>(order.begin(), order.end()).size() == pairs.size(),
          label + ": invalid oracle pair order");
}
void trajectory(const RobotTrajectory &actual, const V &expected) {
  keypoints(actual.keypoints, field(expected, "keypoints"), "keypoints");
  const auto &rotations = field(expected, "pelvis_rot").items;
  require(actual.pelvis_rot.size() == rotations.size(), "rotation frame count");
  for (size_t t = 0; t < rotations.size(); ++t)
    matrix(actual.pelvis_rot[t], rotations[t], "pelvis_rot");
  geometry(actual.evaluation, field(expected, "evaluation"), "evaluation");
  geometry(actual.bench, field(expected, "bench"), "bench");
}
void test(const std::filesystem::path &path) {
  std::ifstream stream(path);
  require(bool(stream), "cannot open oracle: " + path.string());
  auto expected =
      umr::parse_json(std::string(std::istreambuf_iterator<char>(stream), {}));
  require(number(field(expected, "schema")) == 1, "unsupported oracle schema");
  auto resolve = [&](const std::string &value) {
    std::filesystem::path p(value);
    return p.is_absolute() ? p : path.parent_path() / p;
  };
  RobotModel model(resolve(field(expected, "config_root").text),
                   resolve(field(expected, "assets_root").text),
                   field(expected, "robot").text);
  std::vector<std::string> names;
  for (const auto &v : field(expected, "joint_names").items)
    names.push_back(v.text);
  require(model.joint_names == names, "joint ordering differs");
  matrix(model.limits, field(expected, "limits"), "joint limits");
  vector(model.vel_limits, field(expected, "vel_limits"), "velocity limits");
  const auto &rows = field(expected, "q").items;
  Matrix q(rows.size(), 7 + names.size());
  for (Eigen::Index i = 0; i < q.rows(); ++i) {
    require(rows[i].items.size() == size_t(q.cols()), "oracle q width");
    for (Eigen::Index j = 0; j < q.cols(); ++j)
      q(i, j) = number(rows[i].items[j]);
  }
  // Invalid FPS must be rejected at the evaluator boundary, before attempting
  // to interpret human keypoints (the empty motion is deliberately unusable).
  for (double fps : {std::numeric_limits<double>::quiet_NaN(), 0., -1.}) {
    bool invalid_fps = false;
    try {
      evaluate_locomotion(model, htmr::emr::HumanMotion{}, q, fps,
                          model.limits);
    } catch (const std::invalid_argument &e) {
      invalid_fps =
          std::string(e.what()).find("invalid fps") != std::string::npos;
    }
    require(invalid_fps, "evaluator did not reject invalid fps at entry");
  }
  trajectory(model.run(q), expected);
  keypoints(model.zero_pose_keypoints(), field(expected, "zero_pose_keypoints"),
            "zero");
  // Reusing the instance after zero-pose FK must not accumulate contacts or
  // retain stale joint state, padded points, or self_pair_order entries.
  trajectory(model.run(q), expected);
  auto empty = model.run(Matrix(0, q.cols()));
  require(empty.pelvis_rot.empty(), "empty trajectory rotations");
  for (const auto &[name, points] : empty.keypoints)
    require(points.rows() == 0 && points.cols() == 3,
            "empty keypoint dimensions");
  for (const auto *g : {&empty.evaluation, &empty.bench}) {
    require(g->floor_pen_body.size() == 0 && g->self_pen.size() == 0 &&
                g->self_pairs.empty() && g->self_pair_order.empty(),
            "empty contacts");
    for (const auto &foot : g->foot_points)
      require(foot.empty(), "empty soles");
  }
  bool rejected = false;
  try {
    model.run(Matrix::Zero(1, q.cols() - 1));
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "wrong q width accepted");
  std::cout << "PASS " << path.filename().string() << " frames=" << q.rows()
            << " joints=" << names.size() << '\n';
}
} // namespace
int main(int argc, char **argv) {
  try {
    require(argc > 1,
            "usage: htmr-test-emr-robot-model ORACLE.json [ORACLE.json ...]");
    for (int i = 1; i < argc; ++i)
      test(std::filesystem::absolute(argv[i]));
    std::cout << "PASS " << argc - 1 << " cases; " << scalars
              << " scalar comparisons; max_abs_error=" << std::setprecision(17)
              << max_error << "; exact pair counts/order and lowest indices\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
  }
}
