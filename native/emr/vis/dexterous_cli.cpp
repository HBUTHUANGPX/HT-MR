#include "dexterous_cli.hpp"
#include "emr/dexterous/contact_sources.hpp"
#include "emr/dexterous/hand_float_fk.hpp"
#include "emr/dexterous/production_geometry.hpp"
#include "emr/eval/hoi_io.hpp"
#include "emr/eval/hoi_reports.hpp"
#include "emr/hoi/dataset_inputs.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "input.hpp"
#include "umr/python_string.hpp"
#include "video.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <atomic>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>

namespace htmr::emr {
namespace {
namespace fs = std::filesystem;
using namespace vis;
using Json = eval::hoi_eval::Json;
using V = Eigen::Vector3d;
using Clock = std::chrono::steady_clock;
const Color skin(.93, .78, .66), left_skin(.88, .72, .60),
    contact(.86, .22, .22), object_color(.62, .78, .62),
    robot_color(.72, .74, .78), pad_color(.40, .58, .86),
    background(.97, .97, .97);
void require(bool ok, const std::string &s) {
  if (!ok)
    throw std::invalid_argument(s);
}
struct Options {
  std::map<std::string, std::string> values;
  std::vector<std::string> methods{"contact_frax"}, clips;
  bool bimanual = false;
  int jobs = 1, threads = 1, width = 480, height = 360, max_frames = -1;
  double fov = 35., speed = 1.;
  fs::path repo, run, out;
  std::string get(const std::string &key,
                  const std::string &fallback = "") const {
    auto it = values.find(key);
    return it == values.end() ? fallback : it->second;
  }
  fs::path resolve(const fs::path &p) const {
    return p.is_absolute() ? p : repo / p;
  }
};
int integer(const std::string &s) {
  size_t end = 0;
  int n = std::stoi(s, &end);
  require(end == s.size(), "invalid integer: " + s);
  return n;
}
double number(const std::string &s) {
  size_t end = 0;
  double n = std::stod(s, &end);
  require(end == s.size() && std::isfinite(n), "invalid number: " + s);
  return n;
}
Options parse(int argc, char **argv, bool bimanual) {
  Options a;
  a.bimanual = bimanual;
  std::set<std::string> keys{
      "--run-dir",     "--out-dir",      "--grab-root",
      "--arctic-root", "--oakink2-root", "--oakink2-manifest",
      "--mano-dir",    "--jobs",         "--threads",
      "--device",      "--width",        "--height",
      "--fov",         "--speed",        "--max-frames",
      "--concat"};
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], value;
    auto eq = key.find('=');
    bool attached = eq != std::string::npos;
    if (attached) {
      value = key.substr(eq + 1);
      key.resize(eq);
    }
    if (key == "--methods" || key == "--clips") {
      auto &list = key == "--methods" ? a.methods : a.clips;
      list.clear();
      if (attached)
        list.push_back(value);
      else
        while (i + 1 < argc && !std::string(argv[i + 1]).starts_with("--"))
          list.emplace_back(argv[++i]);
      require(!list.empty(), key + " needs at least one value");
    } else {
      require(keys.count(key), "unknown option: " + key);
      if (!attached) {
        require(i + 1 < argc && !std::string(argv[i + 1]).starts_with("--"),
                "missing value for " + key);
        value = argv[++i];
      }
      a.values[key] = value;
    }
  }
  require(!a.get("--run-dir").empty(), "--run-dir is required");
  require(!bimanual || !a.clips.empty(),
          "--clips is required for dexterous-bimanual");
  a.jobs = integer(a.get("--jobs", "1"));
  a.threads = integer(a.get("--threads", "1"));
  a.width = integer(a.get("--width", bimanual ? "560" : "480"));
  a.height = integer(a.get("--height", bimanual ? "400" : "360"));
  a.fov = number(a.get("--fov", "35"));
  a.speed = number(a.get("--speed", "1"));
  if (a.values.count("--max-frames")) {
    a.max_frames = integer(a.get("--max-frames"));
    require(a.max_frames > 0, "--max-frames must be positive");
  }
  require(a.jobs > 0 && a.threads > 0, "--jobs and --threads must be positive");
  require(a.width > 0 && a.height > 0, "panel dimensions must be positive");
  require(a.fov > 0 && a.fov < 180 && a.speed > 0, "invalid fov or speed");
  require(a.get("--device", "cpu") == "cpu",
          "native visualization supports --device cpu");
  a.repo = environment_root("HTMR_EMR_ROOT",
                            cli_repository_root(fs::canonical("/proc/self/exe"),
                                                HTMR_EMR_SOURCE_ROOT),
                            fs::current_path());
  a.run = a.resolve(a.get("--run-dir"));
  a.out = a.resolve(
      a.get("--out-dir", bimanual ? "outputs/videos/bimanual"
                                  : "outputs/videos/grab_to_robot_hand"));
  return a;
}
std::string joined(const std::vector<std::string> &xs) {
  std::string s;
  for (const auto &x : xs) {
    if (!s.empty())
      s += '_';
    s += x;
  }
  return s;
}
fs::path output_path(const Options &a, const std::string &label) {
  return a.out / (label + (a.bimanual ? "_bimanual_" : "_") +
                  joined(a.methods) + ".mp4");
}
std::string show(const fs::path &p, const fs::path &repo) {
  auto rel = p.lexically_normal().lexically_relative(repo.lexically_normal());
  return !rel.empty() && *rel.begin() != ".." ? rel.generic_string()
                                              : p.filename().string();
}
Matrix points(const HandPoints &p) {
  Matrix v(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    v.row(i) = p[i].transpose();
  return v;
}
Faces triangles(const std::vector<Eigen::Vector3i> &p) {
  Faces f(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    f.row(i) = p[i].transpose();
  return f;
}
Matrix moved(const Matrix &v, const Eigen::Matrix4d &pose) {
  return (v * pose.topLeftCorner<3, 3>().transpose()).rowwise() +
         pose.topRightCorner<3, 1>().transpose();
}
void reflect(hoi::NativeManoSequence &hand) {
  for (auto &frame : hand.vertices)
    for (auto &v : frame)
      v.x() = -v.x();
  for (auto &frame : hand.keypoints)
    for (auto &v : frame)
      v.x() = -v.x();
  for (auto &f : hand.faces)
    std::swap(f[0], f[2]);
  hand.right = true;
}
struct Episode {
  hoi::NativeManoSequence hand;
  std::vector<HandObjectBody> bodies;
  std::string hand_template;
  double fps = 30.;
};
// These loaders return world-space hands. Only the single-hand left OakInk
// episode needs conversion into the canonical mirrored right-hand scene.
Episode load_episode(const Options &a, const Json &row, const std::string &seq,
                     int side) {
  auto roots = emr_roots(a.repo);
  const auto st = row.value("settings", Json::object());
  std::string dataset = st.value("dataset", "grab");
  auto path = [&](const std::string &arg, const char *env,
                  const fs::path &fallback) {
    return a.values.count(arg) ? a.resolve(a.get(arg))
                               : environment_root(env, fallback, a.repo);
  };
  auto mano = path("--mano-dir", "EMR_MANO_DIR", roots.data / "body_models");
  const char *env = dataset == "grab"     ? "EMR_GRAB_DIR"
                    : dataset == "arctic" ? "EMR_ARCTIC_DIR"
                                          : "EMR_OAKINK2_DIR";
  auto root = path("--" + dataset + "-root", env,
                   roots.data / "raw_datasets/dexterous" / dataset);
  Episode ep;
  ep.fps = st.value("fps", 30.);
  std::string crop = st.value("crop", "contact");
  std::string hands = a.bimanual ? "both" : (side ? "left" : "right");
  if (st.contains("contact_hands") && !st["contact_hands"].is_null())
    hands = st["contact_hands"].get<std::string>();
  if (dataset == "grab") {
    hoi::GrabInputOptions o;
    o.fps = ep.fps;
    o.contact_pad_s = st.value("contact_pad_s", .5);
    o.load_body = false;
    o.load_table = false;
    o.hand_side = side;
    o.crop = crop;
    // Single-hand reference load_grab_sequence does not pass contact_hands.
    o.contact_hands = a.bimanual ? hands : "right";
    std::string templ = st.value("hand_template", "subject");
    require(templ == "subject" || templ == "mean" || templ == "auto",
            "invalid hand_template");
    o.hand_template = templ == "subject" ? hoi::HandTemplate::Subject
                      : templ == "mean"  ? hoi::HandTemplate::Mean
                                         : hoi::HandTemplate::Auto;
    auto input = hoi::load_grab_hoi_input(seq, root, {}, mano, o);
    ep.hand = std::move(input.hands[side]);
    ep.hand_template = input.hand_template[side];
    ep.bodies.push_back({{std::move(input.object_mesh.vertices),
                          std::move(input.object_mesh.faces)},
                         std::move(input.object.object_poses),
                         {}});
  } else {
    hoi::NativeHoiInputOptions o;
    o.fps = ep.fps;
    o.contact_pad_s = st.value("contact_pad_s", .5);
    o.mano_models = mano;
    o.load_body = false;
    o.hand_side = side;
    o.crop = crop;
    o.contact_hands = hands;
    hoi::NativeHoiInput input;
    if (dataset == "arctic")
      input = hoi::load_arctic_hoi_input(root, seq, o);
    else if (dataset == "oakink2") {
      auto manifest = a.values.count("--oakink2-manifest")
                          ? a.resolve(a.get("--oakink2-manifest"))
                          : dataset_manifest(roots, "oakink2_sub48");
      if (!fs::exists(manifest) && !a.values.count("--oakink2-manifest"))
        manifest = roots.config / "datasets/oakink2_sub48.json";
      auto data = eval::hoi_eval::read_json(manifest);
      auto entries = data.is_array() ? data : data.at("clips");
      bool found = false;
      hoi::OakInk2Primitive clip;
      for (const auto &entry : entries)
        if (entry.at("id").get<std::string>() == seq) {
          clip.id = seq;
          clip.sequence = entry.at("sequence").get<std::string>();
          clip.object = entry.at("object").get<std::string>();
          clip.start = entry.at("start").get<int64_t>();
          clip.stop = entry.at("stop").get<int64_t>();
          clip.metadata = eval::hoi_eval::to_value(entry);
          found = true;
          break;
        }
      require(found, "OakInk2 manifest has no clip " + seq);
      input = hoi::load_oakink2_hoi_input(root, clip, o);
    } else
      throw std::invalid_argument("unsupported dexterous dataset: " + dataset);
    ep.hand = std::move(input.hands[side].world);
    ep.hand_template = input.hands[side].template_name;
    for (auto id : input.selected_bodies) {
      auto &b = input.raw_bodies.at(id);
      ep.bodies.push_back(
          {{std::move(b.mesh.vertices), std::move(b.mesh.faces)},
           std::move(b.poses),
           {}});
    }
  }
  if (!a.bimanual && side) {
    reflect(ep.hand);
    Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
    m(0, 0) = -1;
    for (auto &b : ep.bodies) {
      for (auto &v : b.mesh.vertices)
        v.x() = -v.x();
      for (auto &f : b.mesh.faces)
        std::swap(f[0], f[2]);
      for (auto &p : b.poses)
        p = m * p * m;
    }
    if (!ep.hand_template.ends_with(" (mirrored)"))
      ep.hand_template += " (mirrored)";
  }
  require(!ep.hand.vertices.empty() && !ep.bodies.empty(),
          "empty dexterous episode");
  return ep;
}
const umr::Array *find(const umr::Cache &c, const std::string &key) {
  for (const auto &[k, v] : c)
    if (k == key)
      return &v;
  return nullptr;
}
const umr::Array &field(const umr::Cache &c, const std::string &key) {
  auto p = find(c, key);
  require(p, "stored run missing " + key);
  return *p;
}
// Reuse the result reader's endian/dtype conversion after making arbitrary
// ranked numeric arrays contiguous and flattening to a column.
Eigen::MatrixXd numeric(const umr::Array &input) {
  auto a = umr::contiguous_array(input);
  size_t n = 1;
  for (auto d : a.shape)
    n *= d;
  a.shape = {n, 1};
  a.fortran = false;
  a.strides.clear();
  return eval::hoi_eval::result_matrix(a);
}
struct Stored {
  std::map<std::string, Eigen::MatrixXd> q;
  std::map<std::string, std::vector<int>> counts;
  Matrix c, d, active;
  std::vector<int> regions;
  size_t frames = 0, anchors = 0;
};
Stored load_stored(const fs::path &path,
                   const std::vector<std::string> &methods) {
  auto data = umr::load_cache(path);
  Stored out;
  const auto active = field(data, "anchors_active");
  require(active.shape.size() == 2, "anchors_active must have shape (T,K)");
  out.frames = active.shape[0];
  out.anchors = active.shape[1];
  require(out.frames > 0, "stored run has no frames");
  out.active = eval::hoi_eval::result_matrix(active);
  const auto c = field(data, "anchors_c"), d = field(data, "anchors_d");
  require(c.shape == std::vector<size_t>{out.frames, out.anchors, 3} &&
              d.shape == c.shape,
          "anchor point/direction shape mismatch");
  auto cv = numeric(c), dv = numeric(d);
  out.c.resize(out.frames * out.anchors, 3);
  out.d.resizeLike(out.c);
  for (Eigen::Index i = 0; i < out.c.rows(); ++i)
    for (int j = 0; j < 3; ++j) {
      out.c(i, j) = cv(3 * i + j, 0);
      out.d(i, j) = dv(3 * i + j, 0);
    }
  const auto force = field(data, "anchors_F");
  require(force.shape == active.shape, "anchor force shape mismatch");
  auto forces = numeric(force);
  require(out.c.allFinite() && out.d.allFinite() && forces.allFinite() &&
              (forces.array() >= 0).all(),
          "anchors must be finite with nonnegative force");
  for (size_t t = 0; t < out.frames; ++t)
    for (size_t k = 0; k < out.anchors; ++k) {
      auto i = t * out.anchors + k;
      if (out.active(t, k) != 0) {
        double n = out.d.row(i).norm();
        require(n >= 1e-9, "active anchor direction missing");
        out.d.row(i) /= std::max(n, 1e-12);
      } else {
        out.c.row(i).setZero();
        out.d.row(i).setZero();
      }
    }
  auto names = umr::array_item_strings(field(data, "anchors_region_names"));
  require(std::set<std::string>(names.begin(), names.end()).size() ==
              names.size(),
          "anchor region names must be unique");
  require(names.size() == out.anchors, "anchor region name count mismatch");
  std::vector<std::string> regions;
  for (auto f : {"thumb", "index", "middle", "ring", "pinky"})
    for (auto s : {"proximal", "middle", "distal"})
      regions.push_back(std::string(f) + "_" + s);
  for (auto p : {"palm", "upper_palm", "pinky_base"})
    regions.emplace_back(p);
  for (const auto &name : names) {
    auto it = std::find(regions.begin(), regions.end(), name);
    require(it != regions.end(), "unknown anchor region " + name);
    out.regions.push_back(int(it - regions.begin()));
  }
  for (const auto &m : methods) {
    out.q[m] = eval::hoi_eval::result_matrix(field(data, "q_" + m));
    const auto *fr = find(data, "metrics_" + m + "_records_frame"),
               *est = find(data, "metrics_" + m + "_records_established");
    if (fr && est) {
      auto f = numeric(*fr), e = numeric(*est);
      require(f.rows() == e.rows(), "metric record size mismatch");
      auto &counts = out.counts[m];
      counts.assign(out.frames, 0);
      for (Eigen::Index i = 0; i < f.rows(); ++i)
        if (e(i, 0) != 0) {
          require(std::isfinite(f(i, 0)) && f(i, 0) >= 0 &&
                      std::floor(f(i, 0)) == f(i, 0) &&
                      f(i, 0) < double(out.frames),
                  "metric frame outside stored run");
          ++counts[size_t(f(i, 0))];
        }
    }
  }
  return out;
}
Color region_color(int k) {
  double h = std::fmod(k * .61803398875, 1.) * 6, f = h - std::floor(h),
         v = .95, p = v * .25, q = v * (1 - .75 * f),
         t = v * (1 - .75 * (1 - f));
  switch (int(h) % 6) {
  case 0:
    return Color(v, t, p);
  case 1:
    return Color(q, v, p);
  case 2:
    return Color(p, v, t);
  case 3:
    return Color(p, q, v);
  case 4:
    return Color(t, p, v);
  default:
    return Color(v, p, q);
  }
}
struct LinkMesh {
  int link;
  Matrix vertices;
  Faces faces;
  bool pad;
};
V xyz(const std::string &s) {
  std::istringstream in(s);
  V v;
  require(bool(in >> v.x() >> v.y() >> v.z()), "invalid URDF xyz");
  return v;
}
std::vector<LinkMesh> visual_meshes(const HandRobotSpec &spec,
                                    const DexterousHandGeometry &g) {
  boost::property_tree::ptree doc;
  read_xml(spec.urdf.string(), doc);
  std::vector<std::pair<std::string, boost::property_tree::ptree>> nodes;
  for (const auto &[tag, node] : doc.get_child("robot"))
    if (tag == "link")
      nodes.emplace_back(node.get<std::string>("<xmlattr>.name"), node);
  std::vector<LinkMesh> out;
  // The visual dictionary retains URDF link order, independently of the
  // breadth-first FK pose axis. Concatenate each link's visuals in XML order.
  for (const auto &[name, link_node] : nodes) {
    auto found = std::find(g.link_names.begin(), g.link_names.end(), name);
    require(found != g.link_names.end(), "unknown visual link " + name);
    size_t li = found - g.link_names.begin();
    HandMesh combined;
    for (const auto &[tag, node] : link_node)
      if (tag == "visual") {
        auto mesh = node.get_child_optional("geometry.mesh");
        require(bool(mesh), "hand visual requires mesh geometry");
        auto filename = mesh->get<std::string>("<xmlattr>.filename");
        if (filename.starts_with("package://")) {
          filename = filename.substr(10);
          auto slash = filename.find('/');
          require(slash != std::string::npos, "invalid package mesh URI");
          filename = filename.substr(slash + 1);
        }
        auto part = load_hand_mesh(spec.urdf.parent_path() / filename);
        V scale = xyz(mesh->get<std::string>("<xmlattr>.scale", "1 1 1"));
        V tr = xyz(node.get<std::string>("origin.<xmlattr>.xyz", "0 0 0"));
        V rpy = xyz(node.get<std::string>("origin.<xmlattr>.rpy", "0 0 0"));
        Eigen::Matrix3d r = (Eigen::AngleAxisd(rpy.z(), V::UnitZ()) *
                             Eigen::AngleAxisd(rpy.y(), V::UnitY()) *
                             Eigen::AngleAxisd(rpy.x(), V::UnitX()))
                                .toRotationMatrix();
        int offset = combined.vertices.size();
        for (const auto &v : part.vertices)
          combined.vertices.push_back(r * v.cwiseProduct(scale) + tr);
        for (auto f : part.faces) {
          f.array() += offset;
          if (scale.prod() < 0)
            std::swap(f[0], f[2]);
          combined.faces.push_back(f);
        }
      }
    if (!combined.vertices.empty())
      out.push_back({int(li), points(combined.vertices),
                     triangles(combined.faces),
                     name.find("elastomer") != std::string::npos});
  }
  return out;
}
std::vector<V> smoothed(const std::vector<V> &x) {
  auto y = x;
  for (size_t t = 0; t < x.size(); ++t) {
    y[t].setZero();
    for (int j = -7; j <= 7; ++j)
      y[t] += x[size_t(std::clamp<int64_t>(int64_t(t) + j, 0,
                                           int64_t(x.size()) - 1))] /
              15.;
  }
  return y;
}
V centroid(const HandPoints &v) {
  require(!v.empty(), "empty hand surface");
  V c = V::Zero();
  for (const auto &p : v)
    c += p;
  return c / double(v.size());
}
V normalized(const V &v) {
  require(v.allFinite() && v.norm() > 1e-12, "degenerate camera direction");
  return v.normalized();
}
std::string method_title(const std::string &m, bool bi, bool parts) {
  if (bi && parts && m == "contact_frax")
    return "EMR (fast preset + object parts)";
  if (m == "contact_frax")
    return bi ? "EMR (Hand mesh only)" : "Hand mesh only";
  if (m == "contact_surface")
    return bi ? "EMR (Hand mesh + Object mesh)" : "Hand mesh + Object mesh";
  if (m == "contact_surface_strict")
    return bi ? "EMR (Hand mesh + Object mesh, strict)"
              : "Hand mesh + Object mesh (strict)";
  if (m == "interaction_mesh")
    return bi ? "EMR (Keypoints + Object mesh)" : "Keypoints + Object mesh";
  return m;
}
fs::path render_clip(const Options &a, const std::string &label,
                     const FrameObserver &observer,
                     std::mutex &observer_mutex) {
  const auto row = eval::hoi_eval::read_json(a.run / (label + ".json"));
  const auto st = row.value("settings", Json::object());
  std::string seq;
  if (row.contains("sequence") && !row["sequence"].is_null())
    seq = row["sequence"].get<std::string>();
  if (seq.empty()) {
    seq = label;
    auto at = seq.find('_');
    if (at != std::string::npos)
      seq[at] = '/';
    seq += ".npz";
  }
  std::string dataset = st.value("dataset", "grab");
  int sides = a.bimanual ? 2 : 1;
  std::vector<Episode> episodes;
  std::vector<Stored> stored;
  for (int sd = 0; sd < sides; ++sd) {
    int source_side = a.bimanual ? sd
                                 : (dataset == "oakink2" &&
                                            row.value("side", "right") == "left"
                                        ? 1
                                        : 0);
    episodes.push_back(load_episode(a, row, seq, source_side));
    stored.push_back(
        load_stored(a.run / (label + (sd ? "_left" : "") + ".npz"), a.methods));
    require(stored.back().frames == episodes.back().hand.vertices.size(),
            "stored run/episode frame count mismatch");
  }
  size_t T = episodes[0].hand.vertices.size();
  if (a.max_frames >= 0)
    T = std::min(T, size_t(a.max_frames));
  require(T > 0, "no frames to render");
  if (a.bimanual)
    require(episodes[1].hand.vertices.size() >= T,
            "left episode shorter than right episode");
  auto roots = emr_roots(a.repo);
  std::string robot = st.value("robot", "");
  if (robot.empty() && !a.bimanual && st.contains("task_config") &&
      !st["task_config"].is_null()) {
    auto task = a.resolve(st["task_config"].get<std::string>());
    // Original package configs have moved into configs/emr in the native tree.
    if (!fs::exists(task)) {
      std::string s = st["task_config"].get<std::string>(),
                  prefix = "extreme_motion_retargeting/configs/";
      if (s.starts_with(prefix))
        task = roots.config / s.substr(prefix.size());
    }
    robot = eval::hoi_eval::read_json(task).at("robot").get<std::string>();
  }
  if (robot.empty())
    robot = "sharpa_wave";
  auto robot_config = fs::path(robot).extension() == ".json"
                          ? a.resolve(robot)
                          : roots.config / "robots" / (robot + ".json");
  auto spec = load_hand_robot_spec(robot_config, roots.assets);
  auto geometry = derive_hand_production_geometry(spec);
  DexterousHandModel model(geometry.solver, spec.urdf.string());
  auto links = visual_meshes(spec, geometry.solver);
  using Poses = std::vector<std::vector<Eigen::Matrix4d>>;
  std::vector<std::map<std::string, Poses>> poses(sides);
  for (int sd = 0; sd < sides; ++sd)
    for (const auto &m : a.methods) {
      const auto &q = stored[sd].q.at(m);
      require(q.rows() >= Eigen::Index(T),
              "trajectory shorter than rendered episode: " + m);
      hand_float_capsules(model, q.topRows(T), false, &poses[sd][m]);
    }
  std::vector<Eigen::MatrixXd> weights;
  for (int sd = 0; sd < sides; ++sd) {
    const auto &ep = episodes[sd];
    // ProximityContact.grab is the single rigid GRAB mesh at 4.5 mm;
    // generic proximity_contact unions per-body masks for articulated scenes.
    if (!a.bimanual && dataset == "grab") {
      require(ep.bodies.size() == 1, "GRAB requires one rigid object");
      weights.push_back(
          hand_proximity_contact(ep.hand.vertices, {ep.bodies.front()}, .0045)
              .weights);
    } else
      weights.push_back(
          hand_proximity_contact(ep.hand.vertices, ep.bodies, .0045).weights);
  }
  std::vector<V> center(T);
  V axis = V::Zero(), normal = V::Zero();
  for (size_t t = 0; t < T; ++t) {
    V r = centroid(episodes[0].hand.vertices[t]);
    center[t] = r;
    if (a.bimanual) {
      V l = centroid(episodes[1].hand.vertices[t]);
      center[t] = .5 * (r + l);
      axis += l - r;
    } else {
      const auto &kp = episodes[0].hand.keypoints.at(t);
      V f = normalized(kp[9] - kp[0]), across = kp[17] - kp[5];
      across = normalized(across - across.dot(f) * f);
      normal += f.cross(across);
    }
  }
  center = smoothed(center);
  V up = V::UnitZ(), side;
  std::vector<V> views;
  if (a.bimanual) {
    side = normalized(axis.cross(up));
    views = {normalized(side + .45 * up), normalized(-side + .45 * up)};
  } else {
    normal = normalized(normal);
    if (std::abs(normal.dot(up)) > .9)
      up = V::UnitX();
    side = normalized(normal.cross(up));
    views = {normalized(normal + .35 * side + .25 * up),
             normalized(-normal + .35 * side + .35 * up)};
  }
  auto objects = [&](size_t t) {
    std::vector<Mesh> meshes;
    for (const auto &b : episodes[0].bodies) {
      Matrix v = points(b.mesh.vertices);
      if (!b.poses.empty())
        v = moved(v, b.poses.at(t));
      meshes.push_back({std::move(v), triangles(b.mesh.faces)});
    }
    return meshes;
  };
  double radius = 0.;
  for (size_t t = 0; t < T; t += std::max<size_t>(1, T / 30)) {
    std::vector<double> distances;
    for (const auto &ep : episodes)
      for (const auto &v : ep.hand.vertices[t])
        distances.push_back((v - center[t]).norm());
    for (const auto &mesh : objects(t))
      for (Eigen::Index i = 0; i < mesh.vertices.rows(); ++i)
        distances.push_back(
            (mesh.vertices.row(i).transpose() - center[t]).norm());
    std::sort(distances.begin(), distances.end());
    double rank = (distances.size() - 1) * (a.bimanual ? .92 : .90);
    auto lo = size_t(std::floor(rank)), hi = size_t(std::ceil(rank));
    radius = std::max(
        radius, distances[lo] + (rank - lo) * (distances[hi] - distances[lo]));
  }
  radius = std::clamp(radius, a.bimanual ? .1 : .08, a.bimanual ? .35 : .15);
  double distance =
      1.05 * radius / std::sin(a.fov * .5 * std::acos(-1.) / 180.);
  std::string upper = dataset;
  std::transform(upper.begin(), upper.end(), upper.begin(),
                 [](unsigned char c) { return char(std::toupper(c)); });
  std::vector<std::string> titles{"Human (" + upper +
                                  (a.bimanual ? ", both hands)" : ", MANO)")};
  bool parts = st.contains("object_parts") && !st["object_parts"].is_null() &&
               st["object_parts"] != false && st["object_parts"] != "";
  for (const auto &m : a.methods)
    titles.push_back(method_title(m, a.bimanual, parts) + "  |  " + label);
  auto tile_titles = titles;
  tile_titles.resize(titles.size() * 2, "");
  auto out = output_path(a, label);
  fs::create_directories(out.parent_path());
  VideoWriter writer(out, episodes[0].fps * a.speed);
  for (size_t t = 0; t < T; ++t) {
    auto objs = objects(t);
    std::vector<int> active(sides, 0);
    for (int sd = 0; sd < sides; ++sd)
      for (size_t k = 0; k < stored[sd].anchors; ++k)
        active[sd] += stored[sd].active(t, k) != 0;
    auto base = [&]() {
      Scene scene(background);
      for (const auto &mesh : objs)
        scene.add_mesh(mesh, object_color);
      for (int sd = 0; sd < sides; ++sd) {
        const auto &an = stored[sd];
        for (size_t k = 0; k < an.anchors; ++k)
          if (an.active(t, k) != 0) {
            Matrix c = an.c.middleRows(t * an.anchors + k, 1),
                   d = an.d.middleRows(t * an.anchors + k, 1);
            if (sd) {
              c.col(0) *= -1;
              d.col(0) *= -1;
            }
            auto color = region_color(an.regions[k]);
            scene.add_spheres(c, .0035, color);
            scene.add_segments(c, c + .015 * d, .0012, color);
          }
      }
      return scene;
    };
    std::vector<Scene> scenes;
    scenes.push_back(base());
    for (int sd = 0; sd < sides; ++sd) {
      const auto &h = episodes[sd].hand;
      Matrix v = points(h.vertices[t]), colors(v.rows(), 3);
      for (Eigen::Index i = 0; i < v.rows(); ++i)
        colors.row(i) =
            (weights[sd](t, i) > 0 ? contact : (sd ? left_skin : skin))
                .head<3>()
                .transpose();
      // Native dataset inputs already restore world geometry and reverse left
      // MANO winding. Robot/anchor arrays below remain in the mirrored scene.
      scenes[0].add_mesh(v, triangles(h.faces), skin, colors);
    }
    std::ostringstream human_text;
    human_text << "t = " << std::fixed << std::setw(5) << std::setprecision(2)
               << t / episodes[0].fps << " s   anchors ";
    if (a.bimanual)
      human_text << "R " << active[0] << " / L " << active[1];
    else
      human_text << active[0];
    std::vector<std::string> texts{human_text.str()};
    for (const auto &m : a.methods) {
      Scene scene = base();
      std::vector<std::string> counts;
      for (int sd = 0; sd < sides; ++sd) {
        for (const auto &link : links) {
          Matrix v = moved(link.vertices, poses[sd].at(m).at(t).at(link.link));
          Faces f = link.faces;
          if (sd) {
            v.col(0) *= -1;
            f = f.rowwise().reverse().eval();
          }
          scene.add_mesh(v, f, link.pad ? pad_color : robot_color, {}, false);
        }
        auto it = stored[sd].counts.find(m);
        int count = it == stored[sd].counts.end() ? -1 : it->second.at(t);
        counts.push_back(std::to_string(count) + "/" +
                         std::to_string(active[sd]));
      }
      scenes.push_back(std::move(scene));
      texts.push_back(
          a.bimanual
              ? "contact R " + counts[0] + "  L " + counts[1]
              : (stored[0].counts.count(m) ? "contact " + counts[0] : ""));
    }
    std::vector<Image> tiles;
    for (const auto &view : views) {
      auto cam = look_at(center[t] + distance * view, center[t], up, a.fov);
      for (size_t i = 0; i < scenes.size(); ++i)
        tiles.push_back(draw_text(scenes[i].render(cam, a.width, a.height),
                                  texts[i], {8, 8}, {0, 0, 0}, 15));
    }
    auto frame = compose_panels(tiles, tile_titles, int(titles.size()));
    if (observer) {
      std::lock_guard<std::mutex> lock(observer_mutex);
      observer(frame);
    }
    writer.append(frame);
  }
  writer.close();
  if (!a.bimanual) {
    Json meta = {
        {"sequence", seq},
        {"methods", a.methods},
        {"panels", std::vector<std::string>(titles.begin() + 1, titles.end())},
        {"frames", T},
        {"fps", episodes[0].fps},
        {"speed", a.speed},
        {"hand_template", episodes[0].hand_template},
        {"run_dir", show(a.run, a.repo)}};
    auto path = out;
    path.replace_extension(".json");
    eval::hoi_eval::write_json(path, meta);
  }
  return out;
}
} // namespace
int dexterous_visualize_main(int argc, char **argv, bool bimanual,
                             FrameObserver observer) {
  try {
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--help" || std::string(argv[i]) == "-h") {
        std::cout
            << "Usage: emr-native visualize "
            << (bimanual ? "dexterous-bimanual" : "dexterous")
            << " --run-dir DIR [--out-dir DIR] [--methods METHOD ...] "
            << (bimanual ? "--clips LABEL ..." : "[--clips LABEL ...]")
            << "\n  --grab-root DIR --arctic-root DIR --oakink2-root DIR "
               "--oakink2-manifest FILE\n"
            << "  --mano-dir DIR --jobs N --threads N --device cpu --width W "
               "--height H\n"
            << "  --fov DEGREES --speed FACTOR --max-frames N --concat FILE\n";
        return 0;
      }
    auto a = parse(argc, argv, bimanual);
    at::set_num_threads(a.threads);
    if (a.clips.empty()) {
      if (fs::is_directory(a.run))
        for (const auto &entry : fs::directory_iterator(a.run))
          if (entry.is_regular_file() && entry.path().extension() == ".npz")
            a.clips.push_back(entry.path().stem().string());
      std::sort(a.clips.begin(), a.clips.end());
    }
    fs::create_directories(a.out);
    std::vector<std::string> todo;
    for (const auto &label : a.clips)
      if (bimanual || !fs::is_regular_file(output_path(a, label)))
        todo.push_back(label);
    if (!bimanual)
      std::cout << a.clips.size() << " clips, " << a.clips.size() - todo.size()
                << " already rendered, " << todo.size() << " to render\n";
    struct Result {
      bool ok = false;
      double seconds = 0.;
      std::string error;
    };
    std::vector<Result> results(todo.size());
    std::atomic<size_t> next{0};
    std::mutex observer_mutex;
    // Bounded worker lifetime; no persistent/background pool. Each worker owns
    // its episode, robot and writer. Observer calls are serialized.
    auto start = Clock::now();
    std::vector<std::future<void>> workers;
    for (size_t job = 0; job < std::min(size_t(a.jobs), todo.size()); ++job)
      workers.push_back(std::async(std::launch::async, [&] {
        at::set_num_threads(a.threads);
        for (size_t i = next.fetch_add(1); i < todo.size();
             i = next.fetch_add(1)) {
          auto begin = Clock::now();
          try {
            render_clip(a, todo[i], observer, observer_mutex);
            results[i].ok = true;
          } catch (const std::exception &e) {
            results[i].error = e.what();
          }
          results[i].seconds =
              std::chrono::duration<double>(Clock::now() - begin).count();
        }
      }));
    for (auto &worker : workers)
      worker.get();
    size_t failed = 0;
    std::vector<fs::path> done;
    for (size_t i = 0; i < todo.size(); ++i) {
      const auto &r = results[i];
      failed += !r.ok;
      std::cout << "[" << std::fixed << std::setw(7) << std::setprecision(1)
                << std::chrono::duration<double>(Clock::now() - start).count()
                << "s] " << i + 1 << "/" << todo.size() << " " << todo[i]
                << ": " << r.seconds << "s ";
      if (!r.ok)
        std::cout << "ERROR " << r.error;
      else if (bimanual) {
        done.push_back(output_path(a, todo[i]));
        std::cout << show(done.back(), a.repo);
      }
      std::cout << std::endl;
    }
    if (failed && !bimanual)
      std::cerr << failed << " clips failed\n";
    if (!bimanual)
      for (const auto &label : a.clips)
        if (fs::is_regular_file(output_path(a, label)))
          done.push_back(output_path(a, label));
    if (a.values.count("--concat") && (!bimanual || !done.empty())) {
      auto out = a.out / a.get("--concat");
      concat_mp4(out, done);
      std::cout << "concatenated " << done.size() << " clips into "
                << show(out, a.repo) << '\n';
    }
    // Both reference batch commands report individual clip failures and keep
    // their successful process status; parser/concat failures are fatal.
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "emr-native visualize "
              << (bimanual ? "dexterous-bimanual" : "dexterous") << ": "
              << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr
