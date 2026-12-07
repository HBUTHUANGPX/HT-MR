#include "hoi_compare_cli.hpp"
#include "emr/eval/hoi_geometry.hpp"
#include "emr/eval/hoi_humoto_input.hpp"
#include "emr/eval/hoi_io.hpp"
#include "emr/eval/hoi_reports.hpp"
#include "emr/hoi/hoi_clips.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "input.hpp"
#include "robot.hpp"
#include "video.hpp"
#include <ATen/Parallel.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mujoco/mujoco.h>
#include <sched.h>
#include <set>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <sys/wait.h>
#include <system_error>
#include <thread>
#include <unistd.h>
extern char **environ;

namespace htmr::emr {
namespace {
namespace fs = std::filesystem;
namespace he = eval::hoi_eval;
using namespace vis;
using V3 = Eigen::Vector3d;
using Pose = hoi::Pose;
constexpr double inf = std::numeric_limits<double>::infinity();
const Color object_color(.85, .55, .25), table_color(.75, .68, .58),
    hand_color(.93, .76, .66), gate_color(.9, .12, .12),
    hover_color(.95, .9, .1);
const std::array<Color, 2> anchor_colors{Color(0, .8, 1), Color(1, .1, .85)};

int integer(const std::string &s) {
  size_t end;
  int n = std::stoi(s, &end);
  if (end != s.size())
    throw std::invalid_argument("invalid integer: " + s);
  return n;
}
double real(const std::string &s) {
  size_t end;
  double n = std::stod(s, &end);
  if (end != s.size() || !std::isfinite(n))
    throw std::invalid_argument("invalid number: " + s);
  return n;
}
struct Options {
  std::vector<std::string> runs, clips;
  std::vector<int> still, cores;
  std::string out = "hoi/videos/compare", memory;
  int stride = 3, width = 400, height = 340, sheet_frames = 6;
  double distance = 2.8, close = .75, sheet_scale = .6;
  bool single = false, sheet_only = false, overwrite = false, worker = false;
};
std::vector<int> parse_cores(const std::string &s) {
  std::vector<int> out;
  std::istringstream stream(s);
  std::string part;
  while (std::getline(stream, part, ',')) {
    if (part.empty())
      continue;
    auto dash = part.find('-');
    int first = integer(part.substr(0, dash));
    int last =
        dash == std::string::npos ? first : integer(part.substr(dash + 1));
    if (first < 0 || last < first || last >= CPU_SETSIZE)
      throw std::invalid_argument("invalid --cores: " + s);
    for (int core = first; core <= last; ++core)
      if (std::find(out.begin(), out.end(), core) == out.end())
        out.push_back(core);
  }
  return out;
}
Options parse(int argc, char **argv) {
  Options a;
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], value;
    auto eq = key.find('=');
    bool attached = eq != std::string::npos;
    if (attached) {
      value = key.substr(eq + 1);
      key.resize(eq);
    }
    auto take = [&]() {
      if (attached)
        return value;
      if (++i == argc || std::string(argv[i]).rfind("--", 0) == 0)
        throw std::invalid_argument("missing value for " + key);
      return std::string(argv[i]);
    };
    if (key == "--clips" || key == "--still") {
      if (key == "--clips")
        a.clips.clear();
      else
        a.still.clear();
      if (attached) {
        if (key == "--clips")
          a.clips.push_back(value);
        else
          a.still.push_back(integer(value));
      } else
        while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
          if (key == "--clips")
            a.clips.emplace_back(argv[++i]);
          else
            a.still.push_back(integer(argv[++i]));
        }
      if (key == "--clips" && a.clips.empty())
        throw std::invalid_argument("--clips requires values");
    } else if (key == "--single-view" || key == "--sheet-only" ||
               key == "--overwrite" || key == "--worker") {
      if (attached)
        throw std::invalid_argument("flag takes no value: " + key);
      if (key == "--single-view")
        a.single = true;
      if (key == "--sheet-only")
        a.sheet_only = true;
      if (key == "--overwrite")
        a.overwrite = true;
      if (key == "--worker")
        a.worker = true;
    } else if (key == "--run")
      a.runs.push_back(take());
    else if (key == "--out")
      a.out = take();
    else if (key == "--cores")
      a.cores = parse_cores(take());
    else if (key == "--memory-max")
      a.memory = take();
    else if (key == "--stride")
      a.stride = integer(take());
    else if (key == "--width")
      a.width = integer(take());
    else if (key == "--height")
      a.height = integer(take());
    else if (key == "--sheet-frames")
      a.sheet_frames = integer(take());
    else if (key == "--distance")
      a.distance = real(take());
    else if (key == "--close")
      a.close = real(take());
    else if (key == "--sheet-scale")
      a.sheet_scale = real(take());
    else
      throw std::invalid_argument("unknown option: " + key);
  }
  if (a.runs.empty())
    throw std::invalid_argument("--run is required");
  if (a.stride <= 0 || a.width <= 0 || a.height <= 0 || a.sheet_frames < 0 ||
      a.distance <= 0 || a.close <= 0 || a.sheet_scale <= 0 ||
      a.width * a.sheet_scale < 1 || a.height * a.sheet_scale < 1 ||
      a.width * a.sheet_scale > std::numeric_limits<int>::max() ||
      a.height * a.sheet_scale > std::numeric_limits<int>::max())
    throw std::invalid_argument(
        "positive dimensions, stride, distances and sheet scale required; "
        "sheet frames must be nonnegative");
  for (auto &run : a.runs) {
    auto eq = run.find('=');
    if (eq == std::string::npos || eq + 1 == run.size())
      throw std::invalid_argument("--run " + run + ": expected label=path");
  }
  return a;
}
Matrix points(const std::vector<V3> &p) {
  Matrix m(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    m.row(i) = p[i].transpose();
  return m;
}
Faces faces(const std::vector<Eigen::Vector3i> &p) {
  Faces m(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    m.row(i) = p[i].transpose();
  return m;
}
void rigid(Scene &s, const hoi::RawMesh &m, const Pose &p, double scale,
           Color c) {
  Matrix v = (scale * points(m.vertices) * p.topLeftCorner<3, 3>().transpose())
                 .rowwise() +
             p.topRightCorner<3, 1>().transpose();
  s.add_mesh(v, faces(m.faces), c, {}, false);
}
void floor(Scene &s, const V3 &p) {
  auto f = floor_mesh(p);
  s.add_mesh(f.vertices, f.faces, Color(1, 1, 1), f.colors, false);
}
V3 side_dir(const V3 &pelvis, const V3 &obj, bool back) {
  Eigen::Vector2d f = obj.head<2>() - pelvis.head<2>();
  f /= std::max(f.norm(), 1e-6);
  V3 f3(f.x(), f.y(), 0), n = V3::UnitZ().cross(f3) * (back ? -1. : 1.);
  return (-.35 * f3 + .95 * n + V3(0, 0, .35)).normalized();
}
struct Views {
  Camera body;
  std::array<V3, 2> directions;
  std::vector<V3> smoothed;
};
Views views(const V3 &pelvis, const std::vector<V3> &object, double distance) {
  V3 mean = V3::Zero();
  for (auto &p : object)
    mean += p;
  mean /= double(object.size());
  Views v;
  v.directions = {side_dir(pelvis, mean, false), side_dir(pelvis, mean, true)};
  V3 target = .5 * (pelvis + mean);
  v.body = look_at(target + distance * v.directions[0], target, V3::UnitZ(), 40,
                   .05);
  for (int t = 0; t < int(object.size()); ++t) {
    V3 sum = V3::Zero();
    for (int d = -7; d <= 7; ++d)
      sum += object[std::clamp(t + d, 0, int(object.size()) - 1)] / 15.;
    v.smoothed.push_back(sum);
  }
  return v;
}
Image vertical(const std::vector<Image> &rows) {
  if (rows.empty())
    throw std::invalid_argument("no contact sheet frames selected");
  Image out;
  out.width = rows.front().width;
  for (auto &r : rows) {
    if (r.width != out.width || r.height < 0 ||
        r.height > std::numeric_limits<int>::max() - out.height)
      throw std::invalid_argument("invalid stacked image dimensions");
    out.height += r.height;
    out.pixels.insert(out.pixels.end(), r.pixels.begin(), r.pixels.end());
  }
  return out;
}
Image blank(int width, int height, uint8_t c) {
  return {width, height, std::vector<uint8_t>(size_t(width) * height * 3, c)};
}
Image label(Image image, const std::array<double, 2> &distance) {
  std::ostringstream text;
  text << "hand to object: " << std::fixed << std::setprecision(0) << "R "
       << 1000 * distance[0] << " mm   L " << 1000 * distance[1] << " mm";
  // NumPy's h-22:h slice normalizes its negative start for tiny panels too.
  int start = image.height - 22;
  if (start < 0)
    start = std::max(0, image.height + start);
  for (size_t i = size_t(start) * image.width * 3; i < image.pixels.size(); ++i)
    image.pixels[i] = uint8_t(255 * .92 + image.pixels[i] * .08);
  return draw_text(image, text.str(), {6, image.height - 20}, {20, 20, 20}, 14);
}
Matrix ordered_q(const hoi::HoiResult &r, const eval::RobotModel &model) {
  if (r.q.cols() != 7 + Eigen::Index(r.joint_names.size()))
    throw std::invalid_argument("result joint shape mismatch");
  Matrix q(r.q.rows(), 7 + model.joint_names.size());
  q.leftCols(7) = r.q.leftCols(7);
  for (size_t j = 0; j < model.joint_names.size(); ++j) {
    auto i = std::find(r.joint_names.begin(), r.joint_names.end(),
                       model.joint_names[j]);
    if (i == r.joint_names.end())
      throw std::invalid_argument("missing result joint " +
                                  model.joint_names[j]);
    q.col(7 + j) = r.q.col(7 + std::distance(r.joint_names.begin(), i));
  }
  return q;
}
struct Anchor {
  int side;
  size_t part;
  V3 local;
};
struct Run {
  std::string label;
  hoi::HoiResult result;
  he::Json evaluation;
  Matrix q;
  Views cameras;
  std::vector<bool> gate, hover;
};
struct Robot {
  std::shared_ptr<eval::RobotModel> model;
  RobotRenderer renderer;
  std::optional<he::RobotContext> context;
  Robot(const EmrRoots &roots, const std::string &name, int w, int h)
      : model(std::make_shared<eval::RobotModel>(roots.config, roots.assets,
                                                 name)),
        renderer(*model, w, h, "visual") {}
};

// Comparison-only enrichment keeps the lightweight single-run loader intact.
// The bench APIs return left-hand anchors in mirrored space; reflect them back.
std::array<HandAnchors, 2> contacts(const hoi::HoiResult &r,
                                    const EmrRoots &roots, const fs::path &repo,
                                    bool &cavity) {
  auto meta = he::from_value(r.meta);
  std::string id = r.clip;
  if (meta.contains("input") && meta["input"].contains("clip_id") &&
      meta["input"]["clip_id"].is_string() &&
      !meta["input"]["clip_id"].get<std::string>().empty())
    id = meta["input"]["clip_id"].get<std::string>();
  auto entry = hoi::parse_clip_id(id);
  std::optional<size_t> max;
  if (meta.contains("max_frames") && !meta["max_frames"].is_null())
    max = meta["max_frames"].get<size_t>();
  auto mano =
      environment_root("EMR_MANO_DIR", roots.data / "body_models", repo);
  std::array<HandAnchors, 2> out;
  if (entry.dataset == "humoto") {
    he::HumotoMetricInputOptions a;
    a.converted_root = roots.data / "datasets/hoi/humoto_smplx";
    a.body_models = environment_root("EMR_BODY_MODELS_DIR",
                                     roots.data / "body_models", repo);
    a.mano_models = mano;
    a.cache_root = roots.cache;
    a.window = entry.window;
    a.max_frames = max;
    auto input = he::load_humoto_metric_input(entry.sequence, a);
    cavity =
        he::from_value(input.input.meta).value("object_open_cavity", false);
    for (int s = 0; s < 2; ++s)
      out[s] = std::move(input.dexterous[s]->grading_anchors);
  } else {
    std::vector<int64_t> source_frames;
    for (int side = 0; side < 2; ++side) {
      DexterousBenchInputOptions a;
      a.dataset = entry.dataset;
      a.repository_root = repo;
      a.root = environment_root(
          entry.dataset == "grab" ? "EMR_GRAB_DIR" : "EMR_ARCTIC_DIR",
          roots.data / "raw_datasets/dexterous" / entry.dataset, repo);
      a.mano_models = mano;
      a.cache_dir = roots.cache / "grab_anchors";
      a.window = entry.window;
      a.max_frames = max;
      a.contact_hands = "both";
      a.crop = entry.window ? "none" : "contact";
      a.side = side ? "left" : "right";
      auto input = prepare_dexterous_bench_input(entry.sequence, a);
      auto metadata = he::from_value(input.metadata);
      auto frames = metadata.at("source_frames").get<std::vector<int64_t>>();
      if (!side)
        source_frames = frames;
      else if (source_frames != frames)
        throw std::runtime_error("the two hands' crops differ");
      if (!side)
        cavity = entry.dataset != "arctic" &&
                 metadata.value("object_open_cavity", false);
      out[side] = std::move(input.grading_anchors);
    }
  }
  for (auto &frame : out[1])
    for (auto &a : frame)
      a.point.x() *= -1;
  return out;
}

class Comparison {
  EmrRoots roots_;
  Options options_;
  HoiDisplayInput clip_;
  HumanSkeleton human_;
  std::map<std::string, std::unique_ptr<Robot>> robots_;
  std::vector<he::ObjectSDF> sdfs_;
  std::map<size_t, std::vector<Anchor>> anchors_;
  Views human_views_;
  std::vector<size_t> frames_;
  std::vector<std::array<double, 2>> human_dist_;

  std::vector<Pose> part_poses(const Run &run, size_t t) const {
    std::vector<Pose> poses;
    const auto &r = run.result;
    for (size_t p = 0; p < clip_.parts.size(); ++p)
      poses.push_back(
          r.part_names.size() == clip_.parts.size()
              ? r.part_poses.at(p).at(t)
              : Pose(r.object_poses.at(t) *
                     clip_.object_poses.at(frames_.at(t)).inverse() *
                     clip_.parts[p].poses.at(frames_.at(t))));
    return poses;
  }
  void dots(Scene &scene, size_t t, const std::vector<Pose> &poses,
            double scale) const {
    auto found = anchors_.find(frames_.at(t));
    if (found == anchors_.end())
      return;
    // Preserve reference grouping: right then left, ascending nearest part.
    for (int side = 0; side < 2; ++side)
      for (size_t p = 0; p < poses.size(); ++p) {
        std::vector<V3> world;
        for (auto &a : found->second)
          if (a.side == side && a.part == p)
            world.push_back(poses[p].topLeftCorner<3, 3>() * (scale * a.local) +
                            poses[p].topRightCorner<3, 1>());
        if (!world.empty())
          scene.add_spheres(points(world), .005, anchor_colors[side], 1);
      }
  }
  std::array<double, 2> distances(const std::array<Matrix, 2> &hands,
                                  const std::vector<Pose> &poses,
                                  double scale) const {
    std::array<double, 2> out{inf, inf};
    for (int s = 0; s < 2; ++s) {
      if (!hands[s].rows())
        continue;
      for (size_t p = 0; p < poses.size(); ++p) {
        Matrix local =
            (hands[s].rowwise() - poses[p].topRightCorner<3, 1>().transpose()) *
            poses[p].topLeftCorner<3, 3>() / scale;
        out[s] = std::min(out[s], sdfs_[p](local).minCoeff() * scale);
      }
    }
    return out;
  }
  Scene human_scene(size_t t) const {
    size_t ft = frames_.at(t);
    Scene scene;
    floor(scene, clip_.body.positions.at(ft * clip_.body.joint_names.size()));
    const auto &p = human_.points.at(ft);
    std::vector<V3> starts, ends;
    for (size_t j = 0; j < human_.parents.size(); ++j)
      if (human_.parents[j] >= 0) {
        starts.emplace_back(p.row(human_.parents[j]).transpose());
        ends.emplace_back(p.row(j).transpose());
      }
    scene.add_segments(points(starts), points(ends), .012, Color(HUMAN_COLOR));
    scene.add_spheres(p, .02, Color(HUMAN_COLOR), 1);
    for (auto &h : clip_.hands)
      scene.add_mesh(points(h.vertices.at(ft)), faces(h.faces), hand_color);
    std::vector<Pose> poses;
    for (auto &p : clip_.parts) {
      poses.push_back(p.poses.at(ft));
      rigid(scene, p.mesh, poses.back(), 1, object_color);
    }
    if (clip_.table_mesh && clip_.table_poses)
      rigid(scene, *clip_.table_mesh, clip_.table_poses->at(ft), 1,
            table_color);
    dots(scene, t, poses, 1);
    return scene;
  }
  Scene robot_scene(size_t k, size_t t) {
    auto &run = runs[k];
    auto &r = run.result;
    auto &robot = *robots_.at(r.robot);
    robot.model->set_qpos(run.q.row(t).transpose());
    Scene scene;
    floor(scene, r.q.row(t).head<3>().transpose());
    auto vertices = robot.renderer.geom_vertices();
    for (size_t g = 0; g < vertices.size(); ++g)
      scene.add_mesh(vertices[g], robot.renderer.geoms[g].faces,
                     Color(robot.renderer.colors[g]), {}, false);
    auto poses = part_poses(run, t);
    Color c = run.gate[t]    ? gate_color
              : run.hover[t] ? hover_color
                             : object_color;
    for (size_t p = 0; p < poses.size(); ++p)
      rigid(scene, clip_.parts[p].mesh, poses[p], r.object_scale, c);
    if (clip_.table_mesh && r.table_poses)
      rigid(scene, *clip_.table_mesh, r.table_poses->at(t), r.table_scale,
            table_color);
    dots(scene, t, poses, r.object_scale);
    return scene;
  }
  std::array<double, 2> robot_distance(size_t k, size_t t) {
    auto &run = runs[k];
    auto &robot = *robots_.at(run.result.robot);
    if (!robot.context)
      robot.context = he::build_context(roots_.config, roots_.assets,
                                        run.result.robot, robot.model);
    auto &ctx = *robot.context;
    ctx.mj->set_qpos(run.q.row(t).transpose());
    auto &d = ctx.mj->mj_data();
    std::array<std::vector<V3>, 2> samples;
    for (Eigen::Index i = 0; i < ctx.samples_local.rows(); ++i) {
      int side = ctx.sample_kind[i] - 1;
      if (side < 0 || side > 1)
        continue;
      int g = ctx.samples_geom[i];
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> rotation(
          d.geom_xmat + 9 * g);
      Eigen::Map<const V3> translation(d.geom_xpos + 3 * g);
      samples[side].push_back(rotation * ctx.samples_local.row(i).transpose() +
                              translation);
    }
    return distances({points(samples[0]), points(samples[1])},
                     part_poses(run, t), run.result.object_scale);
  }

public:
  std::vector<Run> runs;
  std::string name;
  size_t n = 0;
  Comparison(const std::string &clip_id, const std::string &clip_name,
             const Options &options, const EmrRoots &roots,
             const fs::path &repo)
      : roots_(roots), options_(options) {
    for (auto &spec : options.runs) {
      auto eq = spec.find('=');
      Run run;
      run.label = spec.substr(0, eq);
      auto path = roots.outputs / spec.substr(eq + 1);
      if (path.extension() != ".npz") {
        if (clip_name.empty())
          throw std::invalid_argument("--run directory requires --clips");
        path /= clip_name + ".npz";
      }
      if (!fs::is_regular_file(path))
        throw std::runtime_error(run.label + ": no result " + path.string());
      run.result = he::load_hoi_result(path);
      auto ev = path.parent_path() / "eval" / (path.stem().string() + ".json");
      if (fs::is_regular_file(ev)) {
        std::ifstream in(ev);
        in >> run.evaluation;
        if (!run.evaluation.is_object())
          throw std::invalid_argument("evaluation must be an object: " +
                                      ev.string());
      }
      if (!runs.empty() && run.result.frames != runs.front().result.frames)
        throw std::invalid_argument(run.label + ": other frames than " +
                                    runs.front().label + " on " +
                                    runs.front().result.clip);
      if (run.result.frames.empty() ||
          run.result.q.rows() != Eigen::Index(run.result.frames.size()))
        throw std::invalid_argument("empty or inconsistent result trajectory");
      if (!std::isfinite(run.result.object_scale) ||
          run.result.object_scale <= 0)
        throw std::invalid_argument("object scale must be positive");
      runs.push_back(std::move(run));
    }
    auto source = runs.front().result;
    if (!clip_id.empty()) {
      auto metadata = he::from_value(source.meta);
      metadata["input"]["clip_id"] = clip_id;
      source.meta = he::to_value(metadata);
    }
    name = runs.front().result.clip;
    n = source.frames.size();
    clip_ = load_hoi_display(source, roots, repo);
    if (clip_.parts.empty())
      throw std::invalid_argument("source clip has no object parts");
    std::vector<std::string> joints(
        clip_.body.joint_names.begin(),
        clip_.body.joint_names.begin() +
            std::min<size_t>(22, clip_.body.joint_names.size()));
    human_ = human_skeleton(clip_.body, 1, 0, joints);
    V3 pelvis = V3::Zero();
    std::vector<V3> objects;
    for (auto frame : source.frames) {
      if (frame < 0)
        frame += clip_.body.num_frames();
      if (frame < 0 || size_t(frame) >= clip_.body.num_frames())
        throw std::out_of_range("source frame outside clip");
      frames_.push_back(size_t(frame));
      pelvis += clip_.body.positions.at(size_t(frame) *
                                            clip_.body.joint_names.size() +
                                        clip_.body.index("pelvis"));
      objects.push_back(clip_.object_poses.at(frame).topRightCorner<3, 1>());
    }
    human_views_ = views(pelvis / double(n), objects, options.distance);
    bool cavity = false;
    auto anchors = contacts(source, roots, repo, cavity);
    for (size_t p = 0; p < clip_.parts.size(); ++p) {
      auto &mesh = clip_.parts[p].mesh;
      sdfs_.push_back(he::ObjectSDF::build({mesh.vertices, mesh.faces}, cavity,
                                           name + "_" + std::to_string(p),
                                           roots.cache));
    }
    for (size_t ft : std::set<size_t>(frames_.begin(), frames_.end())) {
      for (int side = 0; side < 2; ++side) {
        if (ft >= anchors[side].size())
          continue;
        for (auto &a : anchors[side][ft])
          if (a.active) {
            Anchor best{side, 0, V3::Zero()};
            double distance = inf;
            // Only 18 regions/hand: exact nearest-vertex assignment, stable on
            // ties.
            for (size_t p = 0; p < clip_.parts.size(); ++p) {
              const auto &part = clip_.parts[p];
              const auto &pose = part.poses.at(ft);
              V3 local = pose.topLeftCorner<3, 3>().transpose() *
                         (a.point - pose.topRightCorner<3, 1>());
              for (auto &v : part.mesh.vertices) {
                double d = (local - v).squaredNorm();
                if (d < distance) {
                  distance = d;
                  best.part = p;
                  best.local = local;
                }
              }
            }
            anchors_[ft].push_back(best);
          }
      }
    }
    for (size_t ft : frames_) {
      std::vector<Pose> poses;
      for (auto &p : clip_.parts)
        poses.push_back(p.poses.at(ft));
      human_dist_.push_back(distances({points(clip_.hands[0].vertices.at(ft)),
                                       points(clip_.hands[1].vertices.at(ft))},
                                      poses, 1));
    }
    for (auto &run : runs) {
      auto &r = run.result;
      if (!robots_.count(r.robot))
        robots_[r.robot] = std::make_unique<Robot>(
            roots, r.robot, options.width, options.height);
      run.q = ordered_q(r, *robots_.at(r.robot)->model);
      objects.clear();
      for (auto &pose : r.object_poses)
        objects.push_back(pose.topRightCorner<3, 1>());
      run.cameras = views(r.q.leftCols(3).colwise().mean().transpose(), objects,
                          options.distance * .8);
      run.gate.assign(n, false);
      run.hover.assign(n, false);
      for (auto kind : {"hand_obj_gt5_list", "hover_break_list"}) {
        auto &mask =
            std::string(kind) == "hand_obj_gt5_list" ? run.gate : run.hover;
        for (auto side : {"right", "left"}) {
          auto key = std::string(side) + "_" + kind;
          if (!run.evaluation.contains(key) || run.evaluation[key].is_null())
            continue;
          for (auto &value : run.evaluation[key]) {
            auto index = value.get<int64_t>();
            if (index >= int64_t(n))
              continue;
            if (index < 0)
              index += int64_t(n);
            if (index < 0)
              throw std::out_of_range("evaluation frame outside result");
            mask[size_t(index)] = true;
          }
        }
      }
    }
  }
  Image frame(size_t t, int w, int h) {
    std::vector<std::vector<Image>> rows(options_.single ? 2 : 3);
    auto render = [&](const Scene &s, const Views &v, double close,
                      const std::array<double, 2> &dist) {
      rows[0].push_back(label(s.render(v.body, w, h), dist));
      for (size_t side = 0; side + 1 < rows.size(); ++side) {
        auto target = v.smoothed.at(t);
        auto camera = look_at(target + close * v.directions[side], target,
                              V3::UnitZ(), 40, .02);
        rows[side + 1].push_back(label(s.render(camera, w, h), dist));
      }
    };
    render(human_scene(t), human_views_, options_.close, human_dist_.at(t));
    std::vector<std::string> titles{"human  frame " + std::to_string(t)};
    for (size_t k = 0; k < runs.size(); ++k) {
      auto scene = robot_scene(k, t);
      auto distance = robot_distance(k, t);
      render(scene, runs[k].cameras, options_.close * .9, distance);
      titles.push_back(runs[k].label + " (" + runs[k].result.method + ")" +
                       (runs[k].gate[t] ? "  > 5 mm" : "") +
                       (runs[k].hover[t] ? "  hover" : ""));
    }
    std::vector<Image> stacked{compose_panels(rows[0], titles)};
    titles.assign(runs.size() + 1, "");
    titles[0] = name + "  close-up";
    stacked.push_back(compose_panels(rows[1], titles));
    if (!options_.single) {
      titles[0] = "close-up, opposite side";
      stacked.push_back(compose_panels(rows[2], titles));
    }
    return vertical(stacked);
  }
  std::map<size_t, std::string> sheet_frames(int even) const {
    std::map<size_t, std::string> picks;
    for (int i = 0; i < even; ++i) {
      // NumPy round uses ties-to-even, unlike std::round.
      double x = even == 1 ? 0 : double(i) * double(n - 1) / double(even - 1);
      picks[size_t(std::nearbyint(x))];
    }
    for (auto &run : runs)
      for (auto key : {"hand_obj", "wrist_rot_obj"}) {
        double best = -inf;
        int64_t frame = -1;
        std::string side;
        for (auto s : {"right", "left"}) {
          auto prefix = std::string(s) + "_" + key;
          auto &ev = run.evaluation;
          if (!ev.contains(prefix + "_max") ||
              !ev.contains(prefix + "_worst_frame") ||
              ev[prefix + "_max"].is_null() ||
              ev[prefix + "_worst_frame"].is_null())
            continue;
          double v = ev[prefix + "_max"].get<double>();
          auto f = ev[prefix + "_worst_frame"].get<int64_t>();
          if (f >= 0 && f < int64_t(n) && v > best) {
            best = v;
            frame = f;
            side = s;
          }
        }
        if (frame >= 0) {
          std::ostringstream note;
          bool depth = std::string(key) == "hand_obj";
          note << run.label << " worst "
               << (depth ? "hand-object depth " : "palm orientation ")
               << std::fixed << std::setprecision(1) << best
               << (depth ? " mm (" : " deg (") << side << ')';
          auto &text = picks[size_t(frame)];
          if (!text.empty())
            text += "; ";
          text += note.str();
        }
      }
    return picks;
  }
};

void render_clip(const std::string &id, const std::string &name,
                 const Options &a, const EmrRoots &roots, const fs::path &repo,
                 const FrameObserver &observer) {
  Comparison cmp(id, name, a, roots, repo);
  fs::path out = roots.outputs / a.out;
  fs::create_directories(out);
  auto frame = [&](size_t t, int w, int h) {
    auto image = cmp.frame(t, w, h);
    if (observer)
      observer(image);
    return image;
  };
  if (!a.sheet_only) {
    VideoWriter writer(out / (cmp.name + ".mp4"),
                       cmp.runs.front().result.fps / a.stride);
    for (size_t t = 0; t < cmp.n; t += size_t(a.stride))
      writer.append(frame(t, a.width, a.height));
    writer.close();
  }
  std::vector<Image> sheet;
  for (auto &[t, why] : cmp.sheet_frames(a.sheet_frames)) {
    auto img =
        frame(t, int(a.width * a.sheet_scale), int(a.height * a.sheet_scale));
    auto strip = blank(img.width, 22, 235);
    if (!why.empty())
      strip = draw_text(strip, why, {6, 3}, {160, 0, 0}, 14);
    sheet.push_back(std::move(strip));
    int width = img.width;
    sheet.push_back(std::move(img));
    sheet.push_back(blank(width, 6, 255));
  }
  auto sheet_path = out / (cmp.name + "_sheet.png");
  write_png(sheet_path, vertical(sheet));
  for (int s : a.still) {
    int64_t t = std::min<int64_t>(s, cmp.n - 1);
    if (t < 0)
      t += int64_t(cmp.n);
    if (t < 0)
      throw std::out_of_range("still frame outside result");
    std::ostringstream suffix;
    // Python's :04d counts a negative sign toward the field width.
    if (s < 0)
      suffix << '-' << std::setfill('0') << std::setw(3) << -int64_t(s);
    else
      suffix << std::setfill('0') << std::setw(4) << s;
    write_png(out / (cmp.name + "_f" + suffix.str() + ".png"),
              frame(size_t(t), a.width, a.height));
  }
  std::cout << "wrote ";
  if (!a.sheet_only)
    std::cout << (out / (cmp.name + ".mp4")).string() << ", ";
  std::cout << sheet_path.string() << std::endl;
}

// Fresh native exec per clip. Reap only our own PIDs (embedding callers may
// have unrelated children), and keep no more than one worker per selected CPU.
int workers(const std::vector<hoi::ClipEntry> &todo, const Options &a, int argc,
            char **argv) {
  std::vector<std::string> keep;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    auto eq = arg.find('=');
    auto key = arg.substr(0, eq);
    if (key == "--clips" || key == "--cores") {
      if (eq == std::string::npos)
        while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0)
          ++i;
    } else
      keep.push_back(arg);
  }
  struct Child {
    pid_t pid;
    size_t slot;
    std::string name;
  };
  std::vector<Child> running;
  std::vector<bool> busy(std::max<size_t>(1, a.cores.size()), false);
  size_t next = 0;
  int failed = 0;
  while (next < todo.size() || !running.empty()) {
    for (size_t slot = 0; next < todo.size() && slot < busy.size(); ++slot) {
      if (busy[slot])
        continue;
      const auto &entry = todo[next++];
      std::vector<std::string> command;
      if (!a.memory.empty())
        command = {"systemd-run", "--user", "--scope",
                   "-q",          "-p",     "MemoryMax=" + a.memory};
      if (!a.cores.empty())
        command.insert(command.end(),
                       {"taskset", "-c", std::to_string(a.cores[slot])});
      command.insert(command.end(), {fs::canonical("/proc/self/exe").string(),
                                     "visualize", "hoi-compare"});
      command.insert(command.end(), keep.begin(), keep.end());
      command.insert(command.end(),
                     {"--worker", "--clips", entry.id(), "--overwrite"});
      std::vector<char *> args;
      for (auto &s : command)
        args.push_back(s.data());
      args.push_back(nullptr);
      pid_t pid;
      int error =
          posix_spawnp(&pid, args[0], nullptr, nullptr, args.data(), environ);
      if (error) {
        ++failed;
        std::cerr << entry.name() << ": worker spawn failed: "
                  << std::system_category().message(error) << '\n';
      } else {
        running.push_back({pid, slot, entry.name()});
        busy[slot] = true;
      }
    }
    if (running.empty())
      continue;
    // Poll every owned PID so any completed worker frees its slot, even
    // while an earlier worker is still rendering a slower clip.
    bool completed = false;
    for (size_t i = 0; i < running.size();) {
      int status = 0;
      pid_t done;
      do {
        done = waitpid(running[i].pid, &status, WNOHANG);
      } while (done < 0 && errno == EINTR);
      if (!done) {
        ++i;
        continue;
      }
      if (done < 0 || !WIFEXITED(status) || WEXITSTATUS(status)) {
        ++failed;
        std::cerr << running[i].name << ": worker failed" << std::endl;
      }
      completed = true;
      busy[running[i].slot] = false;
      running.erase(running.begin() + i);
    }
    if (!completed)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::cout << todo.size() - size_t(failed) << " of " << todo.size()
            << " clips rendered to " << a.out << '\n';
  return failed ? 1 : 0;
}
} // namespace

int hoi_compare_visualize_main(int argc, char **argv, FrameObserver observer) {
  try {
    for (int i = 1; i < argc; ++i)
      if (std::string(argv[i]) == "--help" || std::string(argv[i]) == "-h") {
        std::cout
            << "Usage: emr-native visualize hoi-compare --run "
               "LABEL=DIR|FILE.npz [--run ...]\n"
               "  --clips LIST_OR_ID ...  --out DIR (hoi/videos/compare)\n"
               "  --stride N (3) --width W (400) --height H (340)\n"
               "  --distance D (2.8) --close D (0.75) --single-view\n"
               "  --sheet-only --sheet-frames N (6) --sheet-scale S (0.6)\n"
               "  --still [FRAME ...] --cores CORES --memory-max LIMIT "
               "--overwrite\n"
               "Human and run whole-body panels, object-following close-ups, "
               "contact anchors,\n"
               "evaluation gate/hover colors, signed hand distances and "
               "worst-frame sheets.\n";
        return 0;
      }
    auto a = parse(argc, argv);
    at::set_num_threads(1);
    auto repo =
        environment_root("HTMR_EMR_ROOT",
                         cli_repository_root(fs::canonical("/proc/self/exe"),
                                             HTMR_EMR_SOURCE_ROOT),
                         fs::current_path());
    auto roots = emr_roots(repo);
    if (a.clips.empty()) {
      for (auto &run : a.runs)
        if (fs::path(run.substr(run.find('=') + 1)).extension() != ".npz")
          throw std::invalid_argument(
              "give --clips (a clip list or clip ids) with --run label=DIR");
      render_clip("", "", a, roots, repo, observer);
      return 0;
    }
    auto entries = hoi::expand(a.clips, roots.config);
    std::vector<hoi::ClipEntry> todo;
    auto out = roots.outputs / a.out;
    for (auto &e : entries)
      if (a.overwrite ||
          !fs::is_regular_file(out / (e.name() + "_sheet.png")) ||
          (!a.sheet_only && !fs::is_regular_file(out / (e.name() + ".mp4"))))
        todo.push_back(e);
    if (!a.worker && (a.cores.size() > 1 || !a.memory.empty()))
      return workers(todo, a, argc, argv);
    if (a.cores.size() == 1) {
      cpu_set_t mask;
      CPU_ZERO(&mask);
      CPU_SET(a.cores.front(), &mask);
      if (sched_setaffinity(0, sizeof(mask), &mask))
        throw std::system_error(errno, std::generic_category(),
                                "set CPU affinity");
    }
    int failed = 0;
    for (auto &e : todo) {
      try {
        render_clip(e.id(), e.name(), a, roots, repo, observer);
      } catch (const std::exception &error) {
        ++failed;
        std::cerr << e.name() << ": FAILED " << error.what() << std::endl;
      }
    }
    return failed ? 1 : 0;
  } catch (const std::exception &error) {
    std::cerr << "emr-native visualize hoi-compare: " << error.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr
