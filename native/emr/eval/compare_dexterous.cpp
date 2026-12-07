#include "compare_dexterous.hpp"
#include "emr/dexterous/bench_input.hpp"
#include "emr/dexterous/bench_options.hpp"
#include "emr/dexterous/bench_output.hpp"
#include "emr/dexterous/bench_thumb.hpp"
#include "emr/human/numeric.hpp"
#include <ATen/ATen.h>
#include <ATen/TensorIndexing.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <libqhull_r/qhull_ra.h>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>

namespace htmr::emr {
namespace {
namespace fs = std::filesystem;
using J = umr::Value;
using V3 = Eigen::Vector3d;
using M4 = Eigen::Matrix4d;
using at::indexing::Slice;
using dexterous::read_bench_json;
void require(bool ok, const std::string &message) {
  if (!ok)
    throw std::invalid_argument("compare dexterous: " + message);
}
const J &field(const J &v, const char *key) {
  auto p = v.find(key);
  require(p, std::string("missing field ") + key);
  return *p;
}
const J &field(const J &v, const std::string &key) {
  return field(v, key.c_str());
}
double number(const J &v) {
  require(v.kind == J::Kind::Integer || v.kind == J::Kind::Float,
          "expected number");
  return v.kind == J::Kind::Integer ? std::stod(v.text) : v.real;
}
std::string string(const J &v) {
  require(v.kind == J::Kind::String, "expected string");
  return v.text;
}
J count(size_t n) { return J::integer(std::to_string(n)); }
std::string fixed(double x, int precision, bool scientific = false) {
  std::ostringstream s;
  s.imbue(std::locale::classic());
  if (scientific)
    s << std::scientific;
  else
    s << std::fixed;
  s << std::setprecision(precision) << x;
  return s.str();
}
std::string format(const J &v, const std::string &kind) {
  if (v.kind == J::Kind::Null)
    return "–";
  double x = number(v);
  if (!std::isfinite(x))
    return "–";
  if (kind == "count")
    return std::to_string(static_cast<int64_t>(x));
  return fixed(x * ((kind == "rate" || kind == "pct") ? 100. : 1.),
               (kind == "mm" || kind == "pct") ? 2 : 1);
}
std::vector<size_t> objective_indices(size_t n, int requested) {
  require(requested >= 0, "--objective must be nonnegative");
  if (requested == 0 || size_t(requested) >= n) {
    std::vector<size_t> out(n);
    std::iota(out.begin(), out.end(), 0);
    return out;
  }
  std::vector<size_t> out;
  // Explicit round-to-even, independent of the process floating-point mode.
  for (int i = 0; i < requested; ++i) {
    double x = requested == 1 ? 0. : i * (double(n - 1) / (requested - 1));
    double a = std::floor(x), r = x - a;
    out.push_back(size_t(a + (r > .5 || (r == .5 && std::fmod(a, 2.) != 0.))));
  }
  return out;
}
std::array<double, 3> box_check(const Eigen::MatrixXd &q,
                                const Eigen::VectorXd &lo,
                                const Eigen::VectorXd &hi) {
  require(q.rows() > 0 && q.cols() == 6 + lo.size() && lo.size() == hi.size(),
          "invalid raw trajectory dimensions");
  std::array<double, 3> b{};
  for (Eigen::Index t = 0; t < q.rows(); ++t) {
    for (Eigen::Index j = 0; j < lo.size(); ++j)
      b[2] = std::max({b[2], lo[j] - q(t, 6 + j), q(t, 6 + j) - hi[j]});
    if (t) {
      for (int j = 0; j < 3; ++j)
        b[0] = std::max(b[0], std::abs(q(t, j) - q(t - 1, j)) - .020);
      for (Eigen::Index j = 6; j < q.cols(); ++j)
        b[1] = std::max(b[1], std::abs(q(t, j) - q(t - 1, j)) - .25);
    }
  }
  b[0] *= 1000;
  return b;
}
const umr::Array *array(const umr::Cache &c, const std::string &key) {
  for (const auto &[k, v] : c)
    if (k == key)
      return &v;
  return nullptr;
}
std::optional<Eigen::MatrixXd> trajectory(const umr::Cache &c,
                                          const std::string &key) {
  auto p = array(c, key);
  if (!p)
    return {};
  auto a = umr::contiguous_array(*p);
  require(a.shape.size() == 2, "expected matrix " + key);
  Eigen::MatrixXd q(a.shape[0], a.shape[1]);
  for (Eigen::Index t = 0; t < q.rows(); ++t)
    for (Eigen::Index j = 0; j < q.cols(); ++j)
      q(t, j) = detail::numeric_value(a, t * q.cols() + j);
  require(q.allFinite(), "nonfinite trajectory " + key);
  return q;
}
bool numeric_array(const umr::Array &a) {
  auto k = a.dtype.find_first_not_of("<>=|");
  return k != std::string::npos &&
         std::string("biuf?").find(a.dtype[k]) != std::string::npos;
}
double array_difference(const umr::Array &aa, const umr::Array &bb) {
  auto a = umr::contiguous_array(aa), b = umr::contiguous_array(bb);
  require(a.shape == b.shape, "anchor shape mismatch");
  require(a.nbytes > 0, "empty anchor array");
  double best = 0;
  for (size_t i = 0; i < a.nbytes / a.itemsize; ++i) {
    double d =
        std::abs(detail::numeric_value(a, i) - detail::numeric_value(b, i));
    if (std::isnan(d))
      return d;
    best = std::max(best, d);
  }
  return best;
}
struct Clip {
  J row, method;
  HandClipMetrics metrics;
  std::optional<Eigen::MatrixXd> raw, init;
  umr::Cache anchors;
};
struct Run {
  std::string label, method;
  fs::path path;
  std::map<std::string, Clip> clips;
};
struct Options {
  std::vector<std::string> runs, subsets;
  std::string out, thumb;
  std::optional<int> objective;
  bool help = false;
};
Options parse(int argc, char **argv) {
  Options out;
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], value;
    auto eq = key.find('=');
    if (eq != std::string::npos) {
      value = key.substr(eq + 1);
      key.resize(eq);
    }
    if (key == "--help" || key == "-h") {
      out.help = true;
      return out;
    }
    require(key == "--run" || key == "--subset" || key == "--out" ||
                key == "--objective" || key == "--thumb-map",
            "unknown option " + key);
    if (eq == std::string::npos) {
      require(i + 1 < argc && !std::string(argv[i + 1]).starts_with("--"),
              "missing value for " + key);
      value = argv[++i];
    }
    require(!value.empty(), "empty value for " + key);
    if (key == "--run")
      out.runs.push_back(value);
    else if (key == "--subset")
      out.subsets.push_back(value);
    else if (key == "--out")
      out.out = value;
    else if (key == "--thumb-map")
      out.thumb = value;
    else {
      int n = 0;
      auto r = std::from_chars(value.data(), value.data() + value.size(), n);
      require(r.ec == std::errc{} && r.ptr == value.data() + value.size() &&
                  n >= 0,
              "invalid --objective");
      out.objective = n;
    }
  }
  require(!out.runs.empty() && !out.out.empty(),
          "--run and --out are required");
  return out;
}
std::pair<std::string, std::string> assignment(const std::string &text) {
  auto eq = text.find('=');
  require(eq != std::string::npos && eq > 0 && eq + 1 < text.size(),
          "expected NAME=VALUE: " + text);
  return {text.substr(0, eq), text.substr(eq + 1)};
}
Run load_run_spec(const std::string &text, const dexterous::BenchPaths &paths) {
  auto [label, rest] = assignment(text);
  auto colon = rest.rfind(':');
  require(colon != std::string::npos && colon > 0 && colon + 1 < rest.size(),
          "expected LABEL=RUN_DIR:METHOD");
  return {
      label, rest.substr(colon + 1), paths.resolve(rest.substr(0, colon)), {}};
}
std::set<std::string> run_names(const Run &run) {
  std::set<std::string> out;
  if (!fs::is_directory(run.path))
    return out;
  for (const auto &f : fs::directory_iterator(run.path))
    if (f.is_regular_file() && f.path().extension() == ".json") {
      auto row = read_bench_json(f.path());
      auto m = row.find("methods");
      if (m && m->find(run.method))
        out.insert(f.path().stem().string());
    }
  return out;
}
Clip load_clip(const Run &run, const std::string &name) {
  Clip c;
  c.row = read_bench_json(run.path / (name + ".json"));
  c.method = field(field(c.row, "methods"), run.method);
  auto z = umr::load_cache(run.path / (name + ".npz"));
  c.metrics = hand_metrics_from_npz(z, "metrics_" + run.method + "_");
  c.raw = trajectory(z, "q_" + run.method + "_raw");
  c.init = trajectory(z, "q_" + run.method + "_init");
  for (auto &[k, a] : z)
    if (k.starts_with("anchors_") && numeric_array(a))
      c.anchors.emplace_back(k, std::move(a));
  return c;
}

// Independent reference evaluator. Uses native libtorch CPU float64 FK and
// full valid pad samples / exact palm triangle distances, never the solver's
// selected rows or its palm plane approximation. No Python runtime is involved.
at::TensorOptions tensor_options() {
  return at::TensorOptions().dtype(at::kDouble).device(at::kCPU);
}
at::Tensor tensor(const Eigen::MatrixXd &m) {
  auto t = at::empty({m.rows(), m.cols()}, tensor_options());
  auto p = t.data_ptr<double>();
  for (Eigen::Index i = 0; i < m.rows(); ++i)
    for (Eigen::Index j = 0; j < m.cols(); ++j)
      *p++ = m(i, j);
  return t;
}
at::Tensor rotation(const at::Tensor &w) {
  auto x = w.select(-1, 0), y = w.select(-1, 1), z = w.select(-1, 2),
       zero = at::zeros_like(x);
  auto shape = w.sizes().vec();
  shape.pop_back();
  shape.push_back(3);
  shape.push_back(3);
  auto k =
      at::stack({zero, -z, y, z, zero, -x, -y, x, zero}, -1).reshape(shape);
  auto s = (w * w).sum(-1), small = s < 1e-6,
       ss = at::where(small, at::ones_like(s), s), t = ss.sqrt();
  auto a = at::where(small, 1. - s / 6. + s.square() / 120., t.sin() / t),
       b = at::where(small, .5 - s / 24. + s.square() / 720.,
                     (1. - t.cos()) / ss);
  return at::eye(3, tensor_options()).expand_as(k) +
         a.unsqueeze(-1).unsqueeze(-1) * k +
         b.unsqueeze(-1).unsqueeze(-1) * at::matmul(k, k);
}
std::vector<M4> reference_poses(const RobotKinematics &robot,
                                const DexterousHandGeometry &g,
                                const Eigen::VectorXd &q) {
  const auto &js = robot.joints();
  int64_t N = js.size();
  std::vector<int> order;
  std::vector<std::string> names{robot.root_link()};
  for (size_t p = 0; p < names.size(); ++p)
    for (int j = 0; j < N; ++j)
      if (js[j].parent == names[p]) {
        order.push_back(j);
        names.push_back(js[j].child);
      }
  require(order.size() == js.size(), "invalid joint tree");
  auto axes = at::empty({N, 3}, tensor_options()),
       orig = at::empty({N, 4, 4}, tensor_options()),
       vals = at::empty({1, N}, tensor_options());
  auto rev = at::zeros({N}, tensor_options()),
       pris = at::zeros({N}, tensor_options());
  for (int i = 0; i < N; ++i) {
    const auto &j = js[order[i]];
    for (int k = 0; k < 3; ++k)
      axes.data_ptr<double>()[3 * i + k] = j.axis[k];
    for (int a = 0; a < 4; ++a)
      for (int b = 0; b < 4; ++b)
        orig.data_ptr<double>()[16 * i + 4 * a + b] = j.origin(a, b);
    if (j.type == RobotJoint::Revolute)
      rev.data_ptr<double>()[i] = 1;
    if (j.type == RobotJoint::Prismatic)
      pris.data_ptr<double>()[i] = 1;
    vals.data_ptr<double>()[i] =
        j.type == RobotJoint::Fixed
            ? 0.
            : q[6 + j.actuator] * j.multiplier + j.offset;
  }
  auto motion = at::zeros({1, N, 4, 4}, tensor_options());
  motion.index_put_({Slice(), Slice(), Slice(0, 3), Slice(0, 3)},
                    rotation(axes * (vals * rev).unsqueeze(-1)));
  motion.index_put_({Slice(), Slice(), Slice(0, 3), 3},
                    axes * (vals * pris).unsqueeze(-1));
  motion.index_put_({Slice(), Slice(), 3, 3}, 1.);
  auto loc = at::matmul(orig, motion);
  std::vector<at::Tensor> p{at::eye(4, tensor_options()).unsqueeze(0)};
  for (int i = 0; i < N; ++i) {
    const auto &j = js[order[i]];
    size_t parent =
        std::find(names.begin(), names.end(), j.parent) - names.begin();
    p.push_back(at::matmul(p.at(parent), loc.select(1, i)));
  }
  Eigen::MatrixXd qm = q.transpose();
  auto qt = tensor(qm), base = at::zeros({1, 4, 4}, tensor_options());
  base.index_put_({Slice(), Slice(0, 3), Slice(0, 3)},
                  rotation(qt.slice(1, 3, 6)));
  base.index_put_({Slice(), Slice(0, 3), 3}, qt.slice(1, 0, 3));
  base.index_put_({Slice(), 3, 3}, 1.);
  auto all = at::matmul(base.unsqueeze(1), at::stack(p, 1)).contiguous();
  std::vector<M4> out;
  for (const auto &name : g.link_names) {
    size_t i = std::find(names.begin(), names.end(), name) - names.begin();
    require(i < names.size(), "missing FK link " + name);
    M4 P;
    const double *d = all.data_ptr<double>() + 16 * i;
    for (int a = 0; a < 4; ++a)
      for (int b = 0; b < 4; ++b)
        P(a, b) = d[4 * a + b];
    out.push_back(P);
  }
  return out;
}
V3 world(const M4 &p, const V3 &v) {
  return p.topLeftCorner<3, 3>() * v + p.topRightCorner<3, 1>();
}
V3 local(const M4 &p, const V3 &v) {
  return p.topLeftCorner<3, 3>().transpose() * (v - p.topRightCorner<3, 1>());
}
HandMesh palm_mesh(const HandPoints &vertices) {
  HandMesh mesh;
  mesh.vertices = vertices;
  std::vector<double> data;
  for (auto &p : vertices)
    for (int j = 0; j < 3; ++j)
      data.push_back(p[j]);
  qhT state;
  qhT *qh = &state;
  qh_zero(qh, stderr);
  char flags[] = "qhull Qt";
  int error = qh_new_qhull(qh, 3, static_cast<int>(vertices.size()),
                           data.data(), 0, flags, nullptr, stderr);
  if (!error) {
    facetT *facet;
    vertexT *vertex;
    vertexT **vertexp;
    FORALLfacets {
      Eigen::Vector3i triangle;
      int n = 0;
      FOREACHvertex_(facet->vertices) {
        if (n < 3)
          triangle[n] = qh_pointid(qh, vertex->point);
        ++n;
      }
      if (n == 3)
        mesh.faces.push_back(triangle);
    }
  }
  qh_freeqhull(qh, !qh_ALL);
  int left = 0, total = 0;
  qh_memfreeshort(qh, &left, &total);
  require(!error && !mesh.faces.empty(), "cannot triangulate palm hull");
  return mesh;
}
double plane_bound(const V3 &p, const std::vector<DexterousHandPlane> &planes) {
  double b = -INFINITY;
  for (auto &plane : planes)
    b = std::max(b, plane.normal.dot(p) + plane.offset);
  return b;
}
double reference_palm_gap(const DexterousHandGeometry &g,
                          const std::vector<M4> &poses, const HandMesh &hull,
                          double exact_within) {
  double minimum = INFINITY;
  for (const auto &test : g.palm_tests) {
    HandPoints axis;
    for (auto &a : test.axis)
      axis.push_back(local(poses[g.palm_link], world(poses[test.link], a)));
    double gap = INFINITY;
    for (auto &p : axis)
      gap = std::min(gap, plane_bound(p, g.palm_planes));
    gap -= test.cover_radius;
    if (gap < exact_within) {
      HandPoints pts;
      std::vector<double> bounds;
      for (auto &a : test.points) {
        auto p = local(poses[g.palm_link], world(poses[test.link], a));
        pts.push_back(p);
        bounds.push_back(plane_bound(p, g.palm_planes));
      }
      auto min = std::min_element(bounds.begin(), bounds.end());
      require(min != bounds.end(), "empty palm samples");
      size_t i = min - bounds.begin();
      double upper = *min;
      if (upper > 0 && upper < exact_within)
        upper = hand_metrics_mesh_distance(hull, {pts[i]})[0];
      HandPoints refine;
      std::vector<size_t> ids;
      for (size_t k = 0; k < pts.size(); ++k)
        if (bounds[k] > 0 && bounds[k] < upper && bounds[k] < exact_within) {
          refine.push_back(pts[k]);
          ids.push_back(k);
        }
      if (!refine.empty()) {
        auto distance = hand_metrics_mesh_distance(hull, refine);
        for (size_t k = 0; k < ids.size(); ++k)
          bounds[ids[k]] = distance[k];
      }
      gap = std::min(upper, *std::min_element(bounds.begin(), bounds.end()));
    }
    minimum = std::min(minimum, gap);
  }
  return minimum * 1000;
}
struct Score {
  double total = 0, penetration = 0, palm_gap = 0;
  std::vector<V3> selected;
};
double reference_segment_distance(const V3 &p0, const V3 &p1, const V3 &q0,
                                  const V3 &q1) {
  // geometry.segments, including the parallel and zero-length cases. The
  // solver's clamped projection helper is deliberately not used here.
  const V3 d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
  const double a = d1.dot(d1), e = d2.dot(d2), b = d1.dot(d2), c = d1.dot(r),
               f = d2.dot(r);
  const double as = std::max(a, 1e-12), es = std::max(e, 1e-12),
               den = a * e - b * b;
  double s = den <= 1e-12 * as * es ? 0. : (b * f - c * e) / den;
  s = std::clamp(s, 0., 1.);
  double t = (b * s + f) / es;
  if (t < 0)
    s = std::clamp(-c / as, 0., 1.);
  else if (t > 1)
    s = std::clamp((b - c) / as, 0., 1.);
  t = std::clamp(t, 0., 1.);
  if (e <= 1e-12) {
    s = std::clamp(-c / as, 0., 1.);
    t = 0;
  }
  return (((p0 + s * d1) - q0) - t * d2).norm();
}
Score reference_score(const DexterousHandModel &model, const HandMesh &hull,
                      const DexterousHandFrame &frame, const Eigen::VectorXd &q,
                      const Eigen::VectorXd &previous,
                      const std::vector<V3> &prev_samples,
                      const Eigen::VectorXd &prev_active, bool has_previous,
                      const DexterousRowConfig &c, double exact_within) {
  const auto &g = model.geometry();
  auto poses = reference_poses(model.robot(), g, q);
  Score out;
  out.selected.resize(g.pads.size(), V3::Zero());
  DexterousCardCosts costs;
  for (size_t f = 0; f < g.pads.size(); ++f) {
    const auto &target = frame.targets.pads[f];
    if (!target.active)
      continue;
    const auto &pad = g.pads[f];
    const auto &P = poses[pad.link];
    auto cl = local(P, target.anchor);
    V3 dl = P.topLeftCorner<3, 3>().transpose() * target.direction;
    V3 aim = (cl + target.alpha * frame.psi[f]) / (1 + target.alpha);
    double best = INFINITY;
    size_t selected = 0;
    for (size_t i = 0; i < pad.samples.size(); ++i)
      if (pad.samples[i].valid) {
        const auto &s = pad.samples[i];
        double score = s.point.squaredNorm() - 2 * aim.dot(s.point);
        if (score < best) {
          best = score;
          selected = i;
        }
      }
    require(std::isfinite(best), "pad has no valid samples");
    const auto &s = pad.samples[selected];
    out.selected[f] = s.point;
    double rho2 = target.rho * target.rho;
    costs.reach += rho2 * c.w_c * c.w_c * ((s.point - cl) * 1000).squaredNorm();
    costs.cone +=
        rho2 * c.w_c * c.w_c * c.lam * c.r_mm * c.r_mm * (1 - s.normal.dot(dl));
    if (has_previous && prev_active[f])
      costs.anti_slip += rho2 * c.w_fix * c.w_fix *
                         ((s.point - prev_samples[f]) * 1000).squaredNorm();
  }
  for (size_t i = 0; i < g.tips.size(); ++i) {
    const auto &tip = g.tips[i];
    const auto &t = frame.targets.tips[i];
    const auto &P = poses[tip.link];
    costs.style_tip +=
        t.weight * ((world(P, tip.apex) - t.target_apex) * 1000).squaredNorm() *
        c.w_tip * c.w_tip;
    costs.style_normal +=
        t.weight *
        (1 - (P.topLeftCorner<3, 3>() * tip.belly).dot(t.target_normal)) *
        c.w_n * c.w_n;
  }
  for (size_t i = 0; i < frame.style_pads.size(); ++i) {
    const auto &p = g.pads.at(frame.style_pads[i]);
    const auto &t = frame.targets.bones[i];
    costs.style_bone +=
        t.weight *
        (1 - (poses[p.link].topLeftCorner<3, 3>() * p.axis).dot(t.target)) *
        c.w_b * c.w_b;
  }
  if (has_previous) {
    V3 w = q.segment<3>(3), old = previous.segment<3>(3);
    double sq = w.squaredNorm();
    if (sq >= 1e-6) {
      double theta = std::sqrt(sq);
      V3 u = w / theta;
      double k = std::nearbyint((u.dot(old) - theta) / (2 * std::acos(-1.)));
      w = u * (theta + 2 * std::acos(-1.) * k);
    }
    costs.smooth =
        c.w_theta * c.w_theta *
            (q.tail(q.size() - 6) - previous.tail(q.size() - 6)).squaredNorm() +
        c.w_t * c.w_t *
            ((q.head<3>() - previous.head<3>()) * 1000).squaredNorm() +
        c.w_omega * c.w_omega * (w - old).squaredNorm();
  }
  if (g.finger_pairs) {
    require(g.self_pairs.size() % g.finger_pairs == 0, "invalid capsule pairs");
    size_t block = g.self_pairs.size() / g.finger_pairs;
    for (int i = 0; i < g.finger_pairs; ++i) {
      double gap = INFINITY;
      for (size_t j = 0; j < block; ++j) {
        auto pair = g.self_pairs[i * block + j];
        const auto &a = g.capsules[pair[0]];
        const auto &b = g.capsules[pair[1]];
        double distance = reference_segment_distance(
            world(poses[a.link], a.p0), world(poses[a.link], a.p1),
            world(poses[b.link], b.p0), world(poses[b.link], b.p1));
        gap = std::min(gap, (distance - a.radius) - b.radius);
      }
      double h = std::max(0., c.m_mm - gap * 1000);
      costs.collision_self += c.w_self * c.w_self * h * h;
    }
  }
  if (frame.targets.has_object && frame.object_parts.size()) {
    size_t planes = frame.object_planes.size() / frame.object_parts.size();
    for (const auto &sample : g.surface) {
      auto p = world(poses[sample.link], sample.point);
      double sd = INFINITY;
      for (Eigen::Index part = 0; part < frame.object_parts.size(); ++part)
        if (frame.object_parts[part] > 0) {
          double b = -INFINITY;
          for (size_t j = 0; j < planes; ++j) {
            const auto &pl = frame.object_planes[part * planes + j];
            b = std::max(b, pl.normal.dot(p) + pl.offset);
          }
          sd = std::min(sd, b);
        }
      double depth = -sd * 1000;
      out.penetration = std::max(out.penetration, depth);
      double h = std::max(0., depth - c.eps_mm);
      costs.collision_object += c.w_obj * c.w_obj * h * h;
    }
  }
  out.palm_gap = reference_palm_gap(g, poses, hull, exact_within);
  out.total = costs.total();
  return out;
}
Score solver_score(const DexterousHandModel &model, DexterousHandFrame frame,
                   const Eigen::VectorXd &q, const Eigen::VectorXd &previous,
                   const std::vector<V3> &samples,
                   const Eigen::VectorXd &active, bool has_previous,
                   const DexterousRowConfig &cost) {
  auto &targets = frame.targets;
  targets.previous_q = targets.prior_q = previous;
  targets.has_previous = has_previous;
  targets.prior_translation_weight = targets.prior_rotation_weight = 0;
  targets.prior_joint_weight = Eigen::VectorXd::Zero(q.size() - 6);
  targets.reference_step = Eigen::VectorXd::Zero(q.size());
  for (size_t i = 0; i < targets.pads.size(); ++i) {
    targets.pads[i].previous = samples[i];
    targets.pads[i].previous_valid =
        active[i] * targets.pads[i].active * has_previous;
  }
  auto prepared = model.prepare(
      dexterous_card_to_x(q, RowExecutionContext::CompiledSequence), frame);
  auto rows =
      dexterous_cost_rows(prepared.rows, cost, 0, ArithmeticProfile::Legacy,
                          RowExecutionContext::CompiledSequence);
  Score out;
  // card_cost scores the supplied raw chart, whereas solver rows reconstruct
  // a principal chart from x. Near a full turn that reconstruction loses the
  // winding and its small-angle branch cannot recover it from previous_q.
  auto costs =
      dexterous_card_costs(prepared.rows, cost, prepared.all_depths_mm);
  costs.smooth = 0;
  if (has_previous) {
    auto qt = tensor(Eigen::MatrixXd(q.transpose()));
    auto pt = tensor(Eigen::MatrixXd(previous.transpose()));
    auto w = qt.slice(1, 3, 6), old = pt.slice(1, 3, 6);
    auto sq = (w * w).sum(-1, true), small = sq < 1e-6;
    auto theta = at::where(small, at::ones_like(sq), sq).sqrt();
    auto axis = w / theta;
    auto turns =
        (((axis * old).sum(-1, true) - theta) / (2 * std::acos(-1.))).round();
    auto nearest =
        at::where(small, w, axis * (theta + 2 * std::acos(-1.) * turns));
    costs.smooth =
        cost.w_omega * cost.w_omega *
            (nearest - old).square().sum().item<double>() +
        cost.w_t * cost.w_t *
            ((qt.slice(1, 0, 3) - pt.slice(1, 0, 3)) * 1000)
                .square()
                .sum()
                .item<double>() +
        cost.w_theta * cost.w_theta *
            (qt.slice(1, 6) - pt.slice(1, 6)).square().sum().item<double>();
  }
  out.total = costs.total();
  out.penetration = prepared.all_depths_mm.size()
                        ? std::max(0., prepared.all_depths_mm.maxCoeff())
                        : 0.;
  require(rows.hard.size() > rows.object.size(), "missing palm hard tests");
  out.palm_gap =
      rows.hard.tail(rows.hard.size() - rows.object.size()).minCoeff() +
      cost.m_mm;
  for (const auto &p : prepared.rows.pads)
    out.selected.push_back(p.point);
  return out;
}
struct ObjectiveEvaluator {
  HandProductionGeometry geometry;
  DexterousHandModel model;
  HandPipelineOptions options;
  HandThumbMap thumb;
  HandMesh hull;
  DexterousBenchInputOptions input_options;
  double exact_within = .01;
  ObjectiveEvaluator(HandProductionGeometry prepared_geometry,
                     const dexterous::BenchPaths &paths, const Options &args)
      : geometry(std::move(prepared_geometry)),
        model(geometry.solver, geometry.spec.urdf.string()),
        options(load_hand_pipeline_options(paths.task)),
        hull(palm_mesh(geometry.palm_hull_vertices)) {
    auto task = read_bench_json(paths.task);
    std::string thumb_path = args.thumb;
    if (thumb_path.empty()) {
      if (auto p = task.find("initializer"))
        if (auto t = p->find("thumb_map"))
          thumb_path = (paths.roots.config / string(*t)).string();
      if (thumb_path.empty())
        thumb_path = "synthetic";
    } else if (thumb_path != "synthetic")
      thumb_path = paths.resolve(thumb_path).string();
    thumb = load_bench_thumb_map(geometry.spec, thumb_path, paths.roots.cache);
    const auto &objective = field(task, "objective");
    if (auto v = objective.find("palm_gap_exact_within_m"))
      exact_within = number(*v);
    // compare_dexterous_runs uses SolverConfig's objective, without fast
    // variant-only hard-test overrides or initializer priors.
    if (auto v = objective.find("delta_max_mm"))
      options.preparation.sequence.solve.cost.delta_max_mm = number(*v);
    options.preparation.orientation_gate = false;
    input_options.repository_root = paths.repository;
    input_options.root = paths.root;
    input_options.mano_models = paths.mano;
    input_options.hand_template = "subject";
  }
  J evaluate(const std::string &name, const std::vector<Run> &runs) {
    auto clip = prepare_dexterous_bench_input(
        string(field(runs.front().clips.at(name).row, "sequence")),
        input_options);
    const auto &input = clip.scene.human;
    auto human = prepare_human_hand(input.motion, input.surface, input.mapping,
                                    geometry.spec.side);
    auto objects =
        prepare_hand_pseudo_object(human, clip.grading_anchors, options.pseudo);
    auto prepared =
        prepare_hand_clip(geometry, model, human, clip.grading_anchors, thumb,
                          options.preparation, objects);
    const auto &cost = options.preparation.sequence.solve.cost;
    size_t T = human.frames.size(), F = geometry.solver.pads.size();
    require(T > 0, "empty objective clip " + name);
    J out = J::object();
    for (const auto &run : runs) {
      const auto &raw = run.clips.at(name).raw;
      require(raw.has_value(),
              "--objective requires q_" + run.method + "_raw for " + name);
      require(raw->rows() == Eigen::Index(T) &&
                  raw->cols() == model.robot().nv(),
              "objective trajectory does not match rebuilt clip " + name);
      Eigen::VectorXd previous = Eigen::VectorXd::Zero(raw->cols()),
                      active = Eigen::VectorXd::Zero(F);
      std::vector<V3> samples(F, V3::Zero()), solver_samples = samples;
      std::vector<double> totals;
      size_t passed = 0, agree = 0;
      double maxrel = 0, maxpen = 0;
      for (size_t t = 0; t < T; ++t) {
        auto frame = prepared.inputs[t].frame;
        frame.near_count = options.near_count;
        frame.near_mm = options.near_mm;
        frame.active_pads = options.active_pads;
        frame.cull_k = options.cull_k;
        frame.cull_min = options.cull_min;
        Eigen::VectorXd q = raw->row(t).transpose();
        auto ref = reference_score(model, hull, frame, q, previous, samples,
                                   active, t > 0, cost, exact_within);
        auto sol = solver_score(model, frame, q, previous, solver_samples,
                                active, t > 0, cost);
        bool pass =
            ref.penetration <= cost.delta_max_mm && ref.palm_gap >= cost.m_mm;
        bool jpass =
            sol.penetration <= cost.delta_max_mm && sol.palm_gap >= cost.m_mm;
        passed += pass;
        agree += pass == jpass;
        totals.push_back(ref.total);
        maxrel = std::max(maxrel, std::abs(sol.total - ref.total) /
                                      std::max(std::abs(ref.total), 1.));
        maxpen = std::max(maxpen, std::abs(sol.penetration - ref.penetration));
        samples = std::move(ref.selected);
        solver_samples = std::move(sol.selected);
        previous = q;
        for (size_t f = 0; f < F; ++f)
          active[f] = frame.targets.pads[f].active;
      }
      double total = std::accumulate(totals.begin(), totals.end(), 0.);
      J result = J::object();
      result.set("total_sum", J::floating(total));
      result.set("total_mean", J::floating(total / T));
      result.set("frames", count(T));
      result.set("hard_pass", J::floating(double(passed) / T));
      result.set("parity_total_maxrel", J::floating(maxrel));
      result.set("parity_pen_maxabs_mm", J::floating(maxpen));
      result.set("parity_hard_test_agree", J::floating(double(agree) / T));
      out.set(run.label, result);
    }
    return out;
  }
};

J consistency(const std::vector<Run> &runs,
              const std::vector<std::string> &names) {
  J checks = J::object();
  const auto &first = runs.front();
  for (size_t i = 1; i < runs.size(); ++i) {
    double anchors = 0, init = 0;
    size_t init_clips = 0;
    bool equal = true;
    for (const auto &name : names) {
      const auto &a = first.clips.at(name);
      const auto &b = runs[i].clips.at(name);
      require(!a.anchors.empty(), "no numeric anchors in " + name);
      for (const auto &[k, v] : a.anchors) {
        auto p = array(b.anchors, k);
        require(p, "missing " + k + " in " + runs[i].label + "/" + name);
        double d = array_difference(v, *p);
        anchors = std::isnan(d) ? d : std::max(anchors, d);
      }
      if (a.init && b.init) {
        require(a.init->rows() == b.init->rows() &&
                    a.init->cols() == b.init->cols() && a.init->size(),
                "q_init shape mismatch");
        init = std::max(init, (*a.init - *b.init).cwiseAbs().maxCoeff());
        ++init_clips;
      }
      equal = equal &&
              number(field(a.row, "frames")) == number(field(b.row, "frames"));
    }
    J c = J::object();
    c.set("anchors_maxabs", J::floating(anchors));
    c.set("q_init_maxabs", init_clips ? J::floating(init) : J{});
    c.set("q_init_clips", count(init_clips));
    c.set("frames_equal", J::logical(equal));
    checks.set(runs[i].label, c);
  }
  return checks;
}
J subset_result(const Run &run, const std::vector<std::string> &names,
                const Eigen::VectorXd &lo, const Eigen::VectorXd &hi) {
  std::vector<HandClipMetrics> metrics;
  double frames = 0, seconds = 0, feasible = 0;
  bool has_feasible = true, has_box = false;
  std::array<double, 3> box{};
  for (const auto &name : names) {
    const auto &c = run.clips.at(name);
    metrics.push_back(c.metrics);
    double n = number(field(c.row, "frames"));
    frames += n;
    seconds += number(field(c.method, "solve_seconds"));
    if (auto f = c.method.find("feasible_frames"))
      feasible += number(*f) * n;
    else
      has_feasible = false;
    if (c.raw) {
      auto b = box_check(*c.raw, lo, hi);
      for (int j = 0; j < 3; ++j)
        box[j] = std::max(box[j], b[j]);
      has_box = true;
    }
  }
  J out = aggregate_hand_metrics(metrics);
  out.entries.erase(
      std::remove_if(out.entries.begin(), out.entries.end(),
                     [](const auto &e) { return e.first == "per_clip"; }),
      out.entries.end());
  out.set("fps", seconds > 0 ? J::floating(frames / seconds) : J{});
  out.set("hard_pass",
          frames && has_feasible ? J::floating(feasible / frames) : J{});
  out.set("frames", J::integer(std::to_string(static_cast<int64_t>(frames))));
  const char *keys[] = {"box_t_excess_mm", "box_theta_excess_rad",
                        "limit_excess_rad"};
  for (int i = 0; i < 3; ++i)
    out.set(keys[i], has_box ? J::floating(box[i]) : J{});
  return out;
}
void table_row(std::ostringstream &md, const std::string &title,
               const J &values, const std::vector<Run> &runs,
               const std::string &key, const std::string &kind) {
  md << "| " << title << " |";
  for (const auto &run : runs)
    md << " " << format(field(field(values, run.label), key), kind) << " |";
  md << '\n';
}
void write_text(const fs::path &path, const std::string &text) {
  std::ofstream f(path);
  require(bool(f), "cannot open " + path.string());
  f << text;
  f.close();
  require(bool(f), "cannot write " + path.string());
}
int execute(const Options &args) {
  dexterous::BenchOptions defaults;
  defaults.values["--dataset"] = "grab";
  defaults.values["--robot"] = "sharpa_wave";
  dexterous::BenchPaths paths(defaults);
  std::vector<Run> runs;
  std::set<std::string> common;
  // Python's dict preserves the first label position but uses the last spec's
  // data. The intersection still includes every supplied run spec.
  std::vector<Run> specs;
  for (const auto &text : args.runs) {
    auto run = load_run_spec(text, paths);
    auto names = run_names(run);
    if (specs.empty())
      common = names;
    else {
      std::set<std::string> next;
      std::set_intersection(common.begin(), common.end(), names.begin(),
                            names.end(), std::inserter(next, next.end()));
      common = std::move(next);
    }
    specs.push_back(run);
    auto found = std::find_if(runs.begin(), runs.end(), [&](const Run &r) {
      return r.label == run.label;
    });
    if (found == runs.end())
      runs.push_back(std::move(run));
    else
      *found = std::move(run);
  }
  require(!common.empty(), "no clip is stored in every run");
  std::vector<std::string> names(common.begin(), common.end());
  for (auto &run : runs)
    for (const auto &name : names)
      run.clips.emplace(name, load_clip(run, name));
  using Subset = std::pair<std::string, std::vector<std::string>>;
  std::vector<Subset> subsets{{"all", names}};
  auto set_subset = [&](std::string name, std::vector<std::string> members) {
    for (auto &s : subsets)
      if (s.first == name) {
        s.second = std::move(members);
        return;
      }
    subsets.emplace_back(std::move(name), std::move(members));
  };
  for (const auto &text : args.subsets) {
    auto [name, file] = assignment(text);
    auto list = read_bench_json(paths.resolve(file));
    require(list.kind == J::Kind::Array, "subset must be a JSON list");
    std::set<std::string> members;
    for (const auto &v : list.items)
      members.insert(string(v));
    std::vector<std::string> in, out;
    for (const auto &c : names)
      (members.contains(c) ? in : out).push_back(c);
    set_subset(name, std::move(in));
    set_subset("not " + name, std::move(out));
  }
  const auto checks = consistency(runs, names);
  auto spec = load_hand_robot_spec(
      paths.roots.config / "robots/sharpa_wave.json", paths.roots.assets);
  // Joint ordering comes from the same production geometry as RobotHand.
  // Derivation also validates the configured assets before publishing reports.
  auto geometry = derive_hand_production_geometry(spec);
  auto robot = RobotKinematics::from_urdf(spec.urdf.string(),
                                          geometry.solver.joint_names);
  const auto lo = robot.lower_limits(), hi = robot.upper_limits();
  J result = J::object(), subset_json = J::object();
  result.set("clips", count(names.size()));
  result.set("checks", checks);
  std::ostringstream md;
  md.imbue(std::locale::classic());
  md << "# GRAB comparison\n\n"
     << names.size() << " clips stored in every run. Runs: ";
  for (size_t i = 0; i < specs.size(); ++i) {
    if (i)
      md << "; ";
    const auto &r = specs[i];
    md << r.label << " = `" << paths.show(r.path) << "` (" << r.method << ")";
  }
  md << ".\n\n";
  for (const auto &[name, members] : subsets) {
    J values = J::object();
    for (const auto &run : runs)
      values.set(run.label, subset_result(run, members, lo, hi));
    subset_json.set(name, values);
    md << "## " << name << " (" << members.size() << " clips)\n\n| Metric |";
    for (const auto &r : runs)
      md << " " << r.label << " |";
    md << "\n|---|";
    for (size_t i = 0; i < runs.size(); ++i)
      md << "---:|";
    md << '\n';
    table_row(md, "Contact rate (%) ↑", values, runs, "contact_rate", "rate");
    table_row(md, "Correct region (%) ↑", values, runs, "correct_region_rate",
              "rate");
    table_row(md, "In-cone (%) ↑", values, runs, "in_cone_rate", "rate");
    table_row(md, "Gap (mm) ↓", values, runs, "gap_mm_tab1", "mm");
    table_row(md, "Penetration (mm) ↓", values, runs, "pen_mm_tab1", "mm");
    table_row(md, "Correct pad (%) ↑", values, runs, "correct_pad_rate",
              "rate");
    table_row(md, "Anchor-frames", values, runs, "n_anchor_frames", "count");
    table_row(md, "FPS (frames / solve s)", values, runs, "fps", "fps");
    table_row(md, "Hard tests passed (% frames)", values, runs, "hard_pass",
              "pct");
    md << "| Box: max t-step excess (mm) / theta-step excess (rad) / limit "
          "excess (rad) |";
    for (const auto &r : runs) {
      const auto &v = field(values, r.label);
      md << ' ';
      if (field(v, "box_t_excess_mm").kind == J::Kind::Null)
        md << "–";
      else
        md << fixed(number(field(v, "box_t_excess_mm")), 1, true) << " / "
           << fixed(number(field(v, "box_theta_excess_rad")), 1, true) << " / "
           << fixed(number(field(v, "limit_excess_rad")), 1, true);
      md << " |";
    }
    md << "\n\n";
  }
  result.set("subsets", subset_json);
  md << "## Consistency of the targets\n\nAgainst " << runs.front().label
     << ":\n\n";
  for (const auto &[label, c] : checks.entries) {
    const auto &qi = field(c, "q_init_maxabs");
    md << "* " << label << ": anchors max |diff| "
       << fixed(number(field(c, "anchors_maxabs")), 2, true)
       << ", q_init max |diff| "
       << (qi.kind == J::Kind::Null ? "–" : fixed(number(qi), 2, true)) << " ("
       << format(field(c, "q_init_clips"), "count")
       << " clips), frame counts equal: "
       << (field(c, "frames_equal").boolean ? "True" : "False") << '\n';
  }
  md << '\n';
  if (args.objective) {
    ObjectiveEvaluator evaluator(std::move(geometry), paths, args);
    auto selected = objective_indices(names.size(), *args.objective);
    J per = J::object();
    for (size_t i = 0; i < selected.size(); ++i) {
      const auto &name = names[selected[i]];
      auto values = evaluator.evaluate(name, runs);
      per.set(name, values);
      std::cout << "objective " << i + 1 << "/" << selected.size() << " "
                << name << ": ";
      for (size_t j = 0; j < runs.size(); ++j) {
        if (j)
          std::cout << "  ";
        std::cout << runs[j].label << " "
                  << format(field(field(values, runs[j].label), "total_mean"),
                            "fps");
      }
      std::cout << std::endl;
    }
    result.set("objective", per);
    md << "## Eq. 1 along the per-frame solutions\n\n"
       << selected.size()
       << " clips; evaluate_costs (torch, float64, CPU) with each trajectory's "
          "own sequential state.\n\n| Subset |";
    for (const auto &r : runs)
      md << " " << r.label << " mean Eq. 1 / frame |";
    for (size_t i = 1; i < runs.size(); ++i)
      md << " " << runs[i].label << " below " << runs.front().label
         << " (% clips) |";
    if (runs.size() == 1)
      md << "  |";
    md << "\n|---|";
    for (size_t i = 0; i < 2 * runs.size() - 1; ++i)
      md << "---:|";
    md << '\n';
    for (const auto &[name, members] : subsets) {
      std::vector<std::string> ms;
      for (const auto &c : members)
        if (per.find(c))
          ms.push_back(c);
      if (ms.empty())
        continue;
      md << "| " << name << " (" << ms.size() << ") |";
      for (const auto &r : runs) {
        double sum = 0, frames = 0;
        for (const auto &c : ms) {
          const auto &v = field(field(per, c), r.label);
          sum += number(field(v, "total_sum"));
          frames += number(field(v, "frames"));
        }
        md << " " << fixed(sum / frames, 1) << " |";
      }
      for (size_t i = 1; i < runs.size(); ++i) {
        size_t wins = 0;
        for (const auto &c : ms) {
          const auto &v = field(per, c);
          wins += number(field(field(v, runs[i].label), "total_sum")) <
                  number(field(field(v, runs.front().label), "total_sum"));
        }
        md << " " << fixed(100. * wins / ms.size(), 0) << " |";
      }
      if (runs.size() == 1)
        md << "  |";
      md << '\n';
    }
    md << "\nObjective parity, JAX (tasks.dexterous.model.card_cost) vs torch "
          "(tasks.dexterous.costs) on the same poses, worst over frames and "
          "clips:\n\n";
    for (const auto &r : runs) {
      double pt = 0, pp = 0, ag = 1;
      for (const auto &[name, values] : per.entries) {
        const auto &v = field(values, r.label);
        pt = std::max(pt, number(field(v, "parity_total_maxrel")));
        pp = std::max(pp, number(field(v, "parity_pen_maxabs_mm")));
        ag = std::min(ag, number(field(v, "parity_hard_test_agree")));
      }
      md << "* on " << r.label << " poses: total max rel diff "
         << fixed(pt, 1, true) << ", max penetration max |diff| "
         << fixed(pp, 1, true)
         << " mm, hard-test verdict agreement (worst clip) "
         << fixed(100 * ag, 2) << "%\n";
    }
    md << '\n';
  }
  auto output = paths.resolve(args.out);
  fs::create_directories(output.parent_path());
  auto markdown = output;
  markdown.replace_extension(".md");
  auto json = output;
  json.replace_extension(".json");
  auto text = md.str();
  if (!text.empty())
    text.pop_back(); // join(md), whose final item is empty
  write_text(markdown, text);
  dexterous::write_bench_json(json, result);
  std::cout << text << '\n';
  return 0;
}
} // namespace
int compare_dexterous_main(int argc, char **argv) {
  try {
    auto args = parse(argc, argv);
    if (args.help) {
      std::cout << "Compare GRAB dexterous runs.\nUsage: "
                << (argc ? argv[0] : "compare-dexterous")
                << " --run LABEL=RUN_DIR:METHOD [--run ...] --out STEM\n"
                << "  --subset NAME=FILE   JSON clip-label list; also reports "
                   "its complement\n"
                << "  --objective N        Replay Eq. 1 on N evenly spread "
                   "clips (0 = all)\n"
                << "  --thumb-map PATH     Initializer map, or synthetic "
                   "(objective only)\n"
                << "Paths are repository-relative; EMR_GRAB_DIR / EMR_MANO_DIR "
                   "select objective inputs.\n";
      return 0;
    }
    return execute(args);
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr
