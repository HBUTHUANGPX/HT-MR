#include "cli.hpp"
#include "emr/eval/hoi_io.hpp"
#include "emr/eval/hoi_reports.hpp"
#include "emr/locomotion/cli_options.hpp"
#include "input.hpp"
#include "robot.hpp"
#include "video.hpp"
#include <ATen/Parallel.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <iostream>
#include <map>
#include <set>
namespace htmr::emr {
namespace {
namespace fs = std::filesystem;
using namespace vis;
using eval::hoi_eval::from_value;
struct Options {
  std::map<std::string, std::string> values;
  std::set<std::string> flags;
  int integer(const std::string &name, int fallback) const {
    auto it = values.find(name);
    if (it == values.end())
      return fallback;
    size_t n = 0;
    int x = std::stoi(it->second, &n);
    if (n != it->second.size())
      throw std::invalid_argument("invalid integer for " + name);
    return x;
  }
};
Options parse(int argc, char **argv, bool hoi) {
  Options a;
  std::set<std::string> values{"--result", "--out",   "--start", "--frames",
                               "--stride", "--width", "--height"};
  if (hoi) {
    values.insert("--distance");
    values.insert("--still");
  } else
    values.insert("--body-models");
  for (int i = 1; i < argc; ++i) {
    std::string k = argv[i], v;
    auto eq = k.find('=');
    bool attached = eq != std::string::npos;
    if (attached) {
      v = k.substr(eq + 1);
      k.resize(eq);
    }
    if (k == "--collision" || (!hoi && k == "--human")) {
      if (attached)
        throw std::invalid_argument("flag takes no value: " + k);
      a.flags.insert(k);
    } else if (values.count(k)) {
      if (!attached) {
        if (++i == argc)
          throw std::invalid_argument("missing value for " + k);
        v = argv[i];
      }
      a.values[k] = v;
    } else
      throw std::invalid_argument("unknown option: " + k);
  }
  if (!a.values.count("--result"))
    throw std::invalid_argument("--result is required");
  if (!hoi && !a.values.count("--out"))
    throw std::invalid_argument("--out is required");
  return a;
}
bool help(int argc, char **argv, bool hoi) {
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--help" || std::string(argv[i]) == "-h") {
      std::cout << "Usage: emr-native visualize "
                << (hoi ? "hoi" : "locomotion")
                << " --result FILE [--out FILE] [--start N] [--frames N] "
                   "[--stride N]\n"
                << "  --width W --height H --collision "
                << (hoi ? "--distance D --still FRAME_IDX"
                        : "--human --body-models DIR")
                << '\n';
      return true;
    }
  return false;
}
fs::path repository() {
  return environment_root("HTMR_EMR_ROOT",
                          cli_repository_root(fs::canonical("/proc/self/exe"),
                                              HTMR_EMR_SOURCE_ROOT),
                          fs::current_path());
}
std::string show(const fs::path &p, const fs::path &repo) {
  auto rel = fs::absolute(p).lexically_normal().lexically_relative(
      fs::absolute(repo).lexically_normal());
  return !rel.empty() && *rel.begin() != ".." ? rel.generic_string()
                                              : p.filename().string();
}
Matrix order_q(const Eigen::MatrixXd &q, const std::vector<std::string> &names,
               const eval::RobotModel &model) {
  if (q.cols() != 7 + Eigen::Index(names.size()))
    throw std::invalid_argument("result joint shape mismatch");
  Matrix out(q.rows(), 7 + model.joint_names.size());
  out.leftCols(7) = q.leftCols(7);
  for (size_t i = 0; i < model.joint_names.size(); ++i) {
    auto it = std::find(names.begin(), names.end(), model.joint_names[i]);
    if (it == names.end())
      throw std::invalid_argument("result missing joint " +
                                  model.joint_names[i]);
    out.col(7 + i) = q.col(7 + std::distance(names.begin(), it));
  }
  return out;
}
std::vector<int64_t> indices(const Options &a, int total, bool hoi) {
  int start = a.integer("--start", 0), stride = a.integer("--stride", 1),
      count = a.integer("--frames", hoi ? total : 150);
  if (stride <= 0 || count < 0)
    throw std::invalid_argument(
        "--stride must be positive and --frames nonnegative");
  // Python locomotion slices normalize negative start; HOI range uses raw
  // negative indices which are normalized on access.
  int64_t stop = std::min<int64_t>(total, int64_t(start) + count);
  if (hoi && !a.values.count("--frames"))
    stop = total;
  if (!hoi) {
    if (start < 0)
      start = std::max(0, total + start);
    if (stop < 0)
      stop = std::max<int64_t>(0, total + stop);
  }
  std::vector<int64_t> out;
  for (int64_t i = start; i < stop; i += stride) {
    auto index = i < 0 ? total + i : i;
    if (index < 0 || index >= total)
      throw std::out_of_range("frame index outside trajectory");
    out.push_back(hoi ? i : index);
  }
  if (out.empty())
    throw std::invalid_argument("no frames to write");
  return out;
}
size_t normalized_index(int64_t index, size_t count) {
  if (index < 0)
    index += int64_t(count);
  if (index < 0 || uint64_t(index) >= count)
    throw std::out_of_range("frame index outside trajectory");
  return size_t(index);
}
Matrix points(const std::vector<Eigen::Vector3d> &p) {
  Matrix out(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    out.row(i) = p[i].transpose();
  return out;
}
Faces faces(const std::vector<Eigen::Vector3i> &p) {
  Faces out(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    out.row(i) = p[i].transpose();
  return out;
}
void add_rigid(Scene &scene, const hoi::RawMesh &mesh, const hoi::Pose &pose,
               double scale, const Color &color) {
  Matrix v = points(mesh.vertices);
  v = (scale * v * pose.topLeftCorner<3, 3>().transpose()).rowwise() +
      pose.topRightCorner<3, 1>().transpose();
  scene.add_mesh(v, faces(mesh.faces), color, {}, false);
}
Camera hoi_camera(const Eigen::Vector3d &pelvis, const Eigen::Vector3d &obj,
                  double distance) {
  Eigen::Vector2d f = obj.head<2>() - pelvis.head<2>();
  f /= std::max(f.norm(), 1e-6);
  Eigen::Vector3d f3(f.x(), f.y(), 0), n = Eigen::Vector3d::UnitZ().cross(f3);
  Eigen::Vector3d target = .5 * (pelvis + obj),
                  d = -.35 * f3 + .95 * n + Eigen::Vector3d(0, 0, .35);
  d.normalize();
  return look_at(target + distance * d, target, Eigen::Vector3d::UnitZ(), 40.,
                 .05);
}
} // namespace
int locomotion_visualize_main(int argc, char **argv,
                              const FrameObserver &observer) {
  try {
    if (help(argc, argv, false))
      return 0;
    auto a = parse(argc, argv, false);
    at::set_num_threads(1);
    auto repo = repository();
    auto roots = emr_roots(repo);
    auto result_path = roots.outputs / a.values.at("--result"),
         out = roots.outputs / a.values.at("--out");
    auto res = LocomotionResult::load(result_path);
    int width = a.integer("--width", 480), height = a.integer("--height", 360);
    eval::RobotModel model(roots.config, roots.assets, res.robot);
    RobotRenderer renderer(model, width, height,
                           a.flags.count("--collision") ? "collision"
                                                        : "visual");
    auto q = order_q(res.q, res.joint_names, model);
    auto idx = indices(a, int(q.rows()), false);
    std::optional<HumanSkeleton> human;
    if (a.flags.count("--human")) {
      auto models = a.values.count("--body-models")
                        ? fs::path(a.values.at("--body-models"))
                        : environment_root("EMR_BODY_MODELS_DIR",
                                           roots.data / "body_models", repo);
      auto motion = load_human_source(res, roots, repo, models);
      auto cp = from_value(res.meta).at("clip_params");
      human = human_skeleton(motion, cp.at("leg_scale").get<double>(),
                             cp.at("floor_dz").get<double>());
    }
    // The writer consumes one frame at a time; long clips do not accumulate RGB
    // images.
    VideoWriter writer(out, res.fps / a.integer("--stride", 1));
    for (auto t : idx) {
      const Matrix *hp = human ? &human->points.at(t) : nullptr;
      auto label = res.robot + "  " + result_path.stem().string() + "  frame " +
                   std::to_string(t);
      auto frame = renderer.render_frame(
          q.row(t).transpose(), hp, human ? human->parents : std::vector<int>{},
          label);
      if (observer)
        observer(frame);
      writer.append(frame);
    }
    writer.close();
    std::cout << "wrote " << show(out, repo) << " (" << idx.size()
              << " frames)\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "emr-native visualize locomotion: " << e.what() << '\n';
    return 2;
  }
}
int hoi_visualize_main(int argc, char **argv, const FrameObserver &observer) {
  try {
    if (help(argc, argv, true))
      return 0;
    auto a = parse(argc, argv, true);
    at::set_num_threads(1);
    auto repo = repository();
    auto roots = emr_roots(repo);
    auto res = eval::hoi_eval::load_hoi_result(roots.outputs /
                                               a.values.at("--result"));
    auto clip = load_hoi_display(res, roots, repo);
    auto out = roots.outputs /
               (a.values.count("--out")
                    ? a.values.at("--out")
                    : "hoi/videos/" + res.method + "_" + res.clip + ".mp4");
    int width = a.integer("--width", 480), height = a.integer("--height", 400);
    double distance = 2.8;
    if (a.values.count("--distance")) {
      size_t end;
      distance = std::stod(a.values.at("--distance"), &end);
      if (end != a.values.at("--distance").size())
        throw std::invalid_argument("invalid distance");
    }
    if (!std::isfinite(distance) || distance <= 0)
      throw std::invalid_argument("distance must be positive");
    eval::RobotModel model(roots.config, roots.assets, res.robot);
    RobotRenderer renderer(model, width, height,
                           a.flags.count("--collision") ? "collision"
                                                        : "visual");
    auto q = order_q(res.q, res.joint_names, model);
    auto idx = indices(a, int(q.rows()), true);
    auto human = human_skeleton(clip.body, 1.);
    const size_t joints = clip.body.joint_names.size();
    int pelvis = clip.body.index("pelvis");
    Eigen::Vector3d hp = Eigen::Vector3d::Zero(), ho = hp, rp = hp, ro = hp;
    for (size_t t = 0; t < res.frames.size(); ++t) {
      auto ft = normalized_index(res.frames[t], clip.body.num_frames());
      hp += clip.body.positions.at(size_t(ft) * joints + pelvis);
      ho += clip.object_poses.at(ft).topRightCorner<3, 1>();
      rp += res.q.row(t).head<3>().transpose();
      ro += res.object_poses.at(t).topRightCorner<3, 1>();
    }
    double n = double(res.frames.size());
    if (!n)
      throw std::invalid_argument("empty result");
    auto hcam = hoi_camera(hp / n, ho / n, distance),
         rcam = hoi_camera(rp / n, ro / n, .8 * distance);
    int still = a.integer("--still", 0);
    bool save_still = a.values.count("--still");
    if (still < 0)
      still = int(idx.size()) + still;
    else
      still = std::min(still, int(idx.size()) - 1);
    if (save_still && still < 0)
      throw std::out_of_range("still frame index outside rendered frames");
    VideoWriter writer(out, res.fps / a.integer("--stride", 1));
    const Color object_color(.85, .55, .25), table_color(.75, .68, .58),
        hand_color(.93, .76, .66);
    for (size_t k = 0; k < idx.size(); ++k) {
      auto requested = idx[k];
      auto t = normalized_index(requested, q.rows());
      auto ft = normalized_index(res.frames.at(t), clip.body.num_frames());
      Scene hs;
      auto floor = floor_mesh(clip.body.positions.at(ft * joints));
      hs.add_mesh(floor.vertices, floor.faces, Color(1, 1, 1), floor.colors,
                  false);
      const auto &pts = human.points.at(ft);
      std::vector<Eigen::Vector3d> starts, ends;
      for (size_t j = 0; j < human.parents.size(); ++j)
        if (human.parents[j] >= 0) {
          starts.emplace_back(pts.row(human.parents[j]).transpose());
          ends.emplace_back(pts.row(j).transpose());
        }
      hs.add_segments(points(starts), points(ends), .012, Color(HUMAN_COLOR));
      hs.add_spheres(pts, .02, Color(HUMAN_COLOR), 1);
      for (auto &hand : clip.hands)
        hs.add_mesh(points(hand.vertices.at(ft)), faces(hand.faces),
                    hand_color);
      for (auto &part : clip.parts)
        add_rigid(hs, part.mesh, part.poses.at(ft), 1., object_color);
      if (clip.table_mesh && clip.table_poses)
        add_rigid(hs, *clip.table_mesh, clip.table_poses->at(ft), 1.,
                  table_color);
      auto hi = hs.render(hcam, width, height);
      model.set_qpos(q.row(t).transpose());
      Scene rs;
      floor = floor_mesh(res.q.row(t).head<3>().transpose());
      rs.add_mesh(floor.vertices, floor.faces, Color(1, 1, 1), floor.colors,
                  false);
      auto vertices = renderer.geom_vertices();
      for (size_t g = 0; g < renderer.geoms.size(); ++g)
        rs.add_mesh(vertices[g], renderer.geoms[g].faces,
                    Color(renderer.colors[g]), {}, false);
      for (size_t p = 0; p < clip.parts.size(); ++p) {
        hoi::Pose pose;
        if (res.part_names.size() == clip.parts.size())
          pose = res.part_poses.at(p).at(t);
        else
          pose = res.object_poses.at(t) * clip.object_poses.at(ft).inverse() *
                 clip.parts[p].poses.at(ft);
        add_rigid(rs, clip.parts[p].mesh, pose, res.object_scale, object_color);
      }
      if (clip.table_mesh && res.table_poses)
        add_rigid(rs, *clip.table_mesh, res.table_poses->at(t), res.table_scale,
                  table_color);
      auto ri = rs.render(rcam, width, height);
      auto dataset = clip.dataset;
      std::transform(dataset.begin(), dataset.end(), dataset.begin(),
                     [](unsigned char c) { return std::toupper(c); });
      std::vector<std::string> titles{"human (" + dataset + ")  " + res.clip +
                                          "  frame " +
                                          std::to_string(requested),
                                      res.robot + "  (" + res.method + ")"};
      auto frame = compose_panels({hi, ri}, titles);
      if (save_still && int(k) == still) {
        auto png = out;
        png.replace_extension(".png");
        write_png(png, frame);
      }
      if (observer)
        observer(frame);
      writer.append(frame);
    }
    writer.close();
    std::cout << "wrote " << show(out, repo) << " (" << idx.size()
              << " frames)\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "emr-native visualize hoi: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr
