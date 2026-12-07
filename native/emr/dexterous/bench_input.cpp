#include "bench_input.hpp"
#include "geometry_accelerators.hpp"
#include "bench_penetration.hpp"
#include "hand_mirror.hpp"
#include "object_parts.hpp"
#include "numpy_profile.hpp"
#include "emr/hoi/raw_mesh.hpp"
#include "umr/array.hpp"
#include "umr/kdtree.hpp"
#include "umr/unicode.hpp"
#include <openssl/evp.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <unistd.h>

namespace htmr::emr {
namespace {
using V = Eigen::Vector3d;
using Clock = std::chrono::steady_clock;
using Json = umr::Value;
namespace fs = std::filesystem;
double elapsed(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}
void need(bool ok, const std::string &message) {
  if (!ok) throw std::invalid_argument(message);
}
Json integer(int64_t n) { return Json::integer(std::to_string(n)); }
Json ids(const std::vector<int64_t> &frames) {
  auto out = Json::array();
  for (auto i : frames) out.items.push_back(integer(i));
  return out;
}
Json field(const Json &v, const std::string &key, Json fallback = {}) {
  auto *p = v.find(key);
  return p ? *p : fallback;
}
std::string text(const Json &v, const std::string &key) {
  auto *p = v.find(key);
  need(p && p->kind == Json::Kind::String, "dataset metadata missing " + key);
  return p->text;
}
fs::path repository(const DexterousBenchInputOptions &o) {
  if (!o.repository_root.empty()) return fs::absolute(o.repository_root);
  // Explicit repository_root makes installed callers independent of __FILE__.
  auto cwd = fs::current_path();
  if (fs::is_directory(cwd / "configs/emr")) return cwd;
  return fs::path(__FILE__).parent_path().parent_path().parent_path().parent_path();
}
fs::path env_path(const char *name, const fs::path &fallback,
                  const fs::path &repo) {
  const char *value = std::getenv(name);
  fs::path p = value && *value ? fs::path(value) : fallback;
  return p.is_absolute() ? p : repo / p;
}
fs::path cache_root(const DexterousBenchInputOptions &o) {
  if (!o.cache_dir.empty()) return o.cache_dir;
  return env_path("EMR_CACHE_DIR", "cache", repository(o)) / "grab_anchors";
}
bool fast_prep(const DexterousBenchInputOptions &o) {
  const char *p = std::getenv("EMR_FAST_PREP");
  std::string value = p ? p : "";
  value.erase(0,value.find_first_not_of(" \t\r\n"));
  const auto end = value.find_last_not_of(" \t\r\n");
  if (end != std::string::npos) value.resize(end+1);
  for (auto &c : value) c = char(std::tolower(static_cast<unsigned char>(c)));
  return o.fast_prep || value=="1" || value=="true" || value=="yes" || value=="on";
}
std::string clip_label(std::string sequence) {
  if (sequence.ends_with(".npz")) sequence.resize(sequence.size() - 4);
  std::replace(sequence.begin(), sequence.end(), '/', '_');
  return sequence;
}
std::string safe_label(std::string s) {
  for (auto &c : s)
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
          (c >= '0' && c <= '9') || c == '_' || c == '-')) c = '_';
  return s;
}
// Cache namespace is deliberately versioned separately from Python's cache:
// native floating-point/platform changes must not masquerade as Python data.
struct Hash {
  EVP_MD_CTX *ctx = EVP_MD_CTX_new();
  Hash() {
    if (!ctx || EVP_DigestInit_ex(ctx, EVP_sha1(), nullptr) != 1)
      throw std::runtime_error("bench cache digest initialization failed");
  }
  ~Hash() { EVP_MD_CTX_free(ctx); }
  void bytes(const void *p, size_t size) {
    if (size && EVP_DigestUpdate(ctx, p, size) != 1)
      throw std::runtime_error("bench cache digest failed");
  }
  template<class T> void scalar(T x) { bytes(&x, sizeof(x)); }
  void string(const std::string &s) { scalar(uint64_t(s.size())); bytes(s.data(), s.size()); }
  template<class T> void array(const std::vector<T> &v) {
    scalar(uint64_t(v.size())); bytes(v.data(), v.size() * sizeof(T));
  }
  void points(const HandPoints &v) {
    scalar(uint64_t(v.size()));
    for (const auto &p : v) for (int j = 0; j < 3; ++j) scalar(float(p[j]));
  }
  void mesh(const HandMesh &m) {
    points(m.vertices); scalar(uint64_t(m.faces.size()));
    for (const auto &f : m.faces) for (int j = 0; j < 3; ++j) scalar(int64_t(f[j]));
  }
  void poses(const std::vector<Eigen::Matrix4d> &poses) {
    scalar(uint64_t(poses.size()));
    for (const auto &p : poses)
      for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) scalar(float(p(i,j)));
  }
  std::string finish() {
    unsigned char out[EVP_MAX_MD_SIZE]; unsigned int size = 0;
    if (EVP_DigestFinal_ex(ctx, out, &size) != 1)
      throw std::runtime_error("bench cache digest finalization failed");
    std::ostringstream s;
    for (unsigned int i = 0; i < size; ++i) s << std::hex << std::setw(2) << std::setfill('0') << int(out[i]);
    return s.str();
  }
};
Json cleanup_metadata(const HandContactCleanup &c) {
  auto v = Json::object();
  v.set("min_on", Json::floating(c.min_on));
  v.set("min_off", Json::floating(c.min_off));
  v.set("onset_sync", Json::floating(c.onset_sync));
  v.set("pre_roll", Json::floating(c.pre_roll));
  v.set("onset_sync_mode", Json::string(c.sync_last ? "last" : "first"));
  return v;
}
std::string anchor_key(const HandPairInput &scene, const Json &meta,
                       const HandContactPipeline &p) {
  Hash h; h.string("native-grab-anchors-v2");
  // Only source identity participates: elapsed times/cache-hit flags and fix
  // diagnostics must not invalidate an otherwise identical geometry cache.
  for (const auto *key : {"dataset","sequence","source_frames","hand_template","hand"})
    h.string(field(meta,key).json());
  h.scalar(scene.contact.threshold);
  h.scalar(scene.human.motion.fps); h.scalar(p.smooth_window); h.scalar(p.min_weight);
  h.scalar(p.pressure_scale); h.string(cleanup_metadata(p.cleanup.value_or(HandContactCleanup{})).json());
  const auto &b = p.balance;
  for (auto x : {b.nominal_force, b.deviation_weight, b.smooth_weight,
       b.total_weight, b.force_weight, b.torque_weight, b.torque_length}) h.scalar(x);
  h.scalar(b.force_unit.has_value()); if (b.force_unit) h.scalar(*b.force_unit);
  h.scalar(b.prior_window); h.scalar(b.min_contacts); h.scalar(b.center_iterations);
  for (const auto &v : scene.human.surface.vertices) h.points(v);
  h.mesh({{}, scene.human.surface.faces}); h.array(scene.human.surface.regions);
  if (scene.human.surface.apex_vertices)
    for (auto i : *scene.human.surface.apex_vertices) h.scalar(int64_t(i));
  if (scene.human.surface.palmar)
    for (bool x : *scene.human.surface.palmar) h.scalar(uint8_t(x));
  for (const auto &bdy : scene.contact.bodies) { h.mesh(bdy.mesh); h.poses(bdy.poses); }
  return h.finish();
}
template<class T> umr::Array array(const std::vector<T> &values,
                                  std::vector<size_t> shape,
                                  const std::string &dtype) {
  std::vector<std::byte> bytes(values.size() * sizeof(T));
  if (!bytes.empty()) std::memcpy(bytes.data(), values.data(), bytes.size());
  return umr::make_array(dtype, std::move(shape), false, std::move(bytes));
}
template<class T> std::vector<T> values(const umr::Cache &c, const std::string &name,
                                      const std::string &dtype,
                                      const std::vector<size_t> &shape) {
  for (const auto &[key, a] : c) if (key == name) {
    need(a.dtype == dtype && a.shape == shape && a.nbytes % sizeof(T) == 0,
         "incompatible bench cache field " + name);
    auto packed = umr::contiguous_array(a);
    std::vector<T> v(a.nbytes / sizeof(T));
    if (a.nbytes) std::memcpy(v.data(), packed.data, a.nbytes);
    return v;
  }
  throw std::invalid_argument("bench cache missing " + name);
}
const umr::Array &cache_field(const umr::Cache &c, const std::string &name) {
  for (const auto &[k, a] : c) if (k == name) return a;
  throw std::invalid_argument("bench cache missing " + name);
}
void store(const fs::path &path, const umr::Cache &data) {
  fs::create_directories(path.parent_path());
  static std::atomic<uint64_t> serial{0};
  auto tmp = path; tmp += ".tmp" + std::to_string(getpid()) + "_" + std::to_string(serial++) + ".npz";
  try { umr::save_cache(tmp, data, true); fs::rename(tmp, path); }
  catch (...) { std::error_code ec; fs::remove(tmp, ec); throw; }
}
void reconstruct(HandAnchors &anchors) {
  for (auto &frame : anchors) for (auto &a : frame) {
    need(a.point.allFinite() && a.direction.allFinite() && std::isfinite(a.force) && a.force >= 0,
         "invalid cached anchor");
    if (!a.active) { a = {}; continue; }
    const double n = a.direction.norm();
    need(n >= 1e-9, "active anchor direction missing");
    a.direction /= std::max(n, 1e-12);
  }
}
double numpy_sum(const double *a, size_t n) {
  if (n < 8) {
    double out = -0.;
    for (size_t i = 0; i < n; ++i) out += a[i];
    return out;
  }
  if (n <= 128) {
    double r[8]; std::copy_n(a,8,r);
    size_t i = 8;
    for (; i < n-(n%8); i += 8)
      for (size_t j = 0; j < 8; ++j) r[j] += a[i+j];
    double out = ((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));
    for (; i < n; ++i) out += a[i];
    return out;
  }
  size_t half = n/2; half -= half%8;
  return numpy_sum(a,half)+numpy_sum(a+half,n-half);
}
// Retain the report that the public contact pipeline computes internally but
// does not expose. All extraction, cleanup and balance stages are shared;
// normalization follows each Python ContactAnchors/replace construction.
HandAnchors episode_anchors(const HandPairInput &scene,
    const HandContactPipeline &pipeline, Json &metadata) {
  const auto &input = scene.human;
  auto human = prepare_human_hand(input.motion,input.surface,input.mapping,"right");
  auto hooks = certified::active_accelerators;
  auto weights = hooks && hooks->weights
      ? hooks->weights(human.surface.vertices, scene.contact.bodies, scene.contact.threshold)
      : hand_proximity_contact(human.surface.vertices, scene.contact.bodies,
                               scene.contact.threshold).weights;
  Eigen::MatrixXd regions = Eigen::MatrixXd::Zero(weights.cols(),18);
  for (int v = 0; v < regions.rows(); ++v) regions(v,human.surface.regions[v]) = 1.;
  HandActivity measured = hand_numpy::matmul(weights,regions).array() > pipeline.min_weight;
  const auto clean = pipeline.cleanup.value_or(HandContactCleanup{});
  auto active = postprocess_hand_activity(measured,human.fps,clean);
  auto raw = extract_hand_anchors(human,weights,
      pipeline.smooth_window,pipeline.min_weight,active);
  reconstruct(raw);
  auto balanced = balance_hand_forces(raw,pipeline.balance);
  metadata = Json::object();
  metadata.set("force_unit",Json::string("N"));
  metadata.set("smooth_window",integer(pipeline.smooth_window));
  metadata.set("postprocess",cleanup_metadata(clean));
  if (active.any()) {
    Eigen::MatrixXd weights(raw.size(),18), forces(raw.size(),18);
    for (size_t t = 0; t < raw.size(); ++t) for (int r = 0; r < 18; ++r) {
      weights(t,r) = raw[t][r].force;
      forces(t,r) = balanced.anchors[t][r].force;
    }
    const auto prior = nominal_hand_forces(weights,active,pipeline.balance);
    auto report = Json::object(); report.set("converged",Json::logical(balanced.converged));
    for (bool before : {true,false}) {
      const auto &f = before ? prior : forces;
      std::vector<double> net_force, net_torque;
      for (size_t t = 0; t < raw.size(); ++t) {
        if (active.row(t).count() < pipeline.balance.min_contacts) continue;
        double w[18];
        for (int r = 0; r < 18; ++r) w[r] = raw[t][r].active ? f(t,r) : 0.;
        if (!(numpy_sum(w,18) > 0))
          for (int r = 0; r < 18; ++r) w[r] = raw[t][r].active ? 1. : 0.;
        const double total = std::max(numpy_sum(w,18),1e-300);
        V center = V::Zero(), force = V::Zero(), torque = V::Zero();
        for (int r = 0; r < 18; ++r) center += w[r]*raw[t][r].point;
        center /= total;
        for (int r = 0; r < 18; ++r) {
          V applied = (raw[t][r].active ? f(t,r) : 0.)*raw[t][r].direction;
          force += applied; torque += (raw[t][r].point-center).cross(applied);
        }
        net_force.push_back(std::sqrt((force[0]*force[0]+force[1]*force[1])+force[2]*force[2]));
        net_torque.push_back(std::sqrt((torque[0]*torque[0]+torque[1]*torque[1])+torque[2]*torque[2]));
      }
      const std::string tag = before ? "before" : "after";
      report.set("net_force_"+tag,Json::floating(net_force.empty()?0.:numpy_sum(net_force.data(),net_force.size())/net_force.size()));
      report.set("net_torque_"+tag,Json::floating(net_torque.empty()?0.:numpy_sum(net_torque.data(),net_torque.size())/net_torque.size()));
    }
    metadata.set("balance",std::move(report));
  }
  metadata.set("source_kind",Json::string("proximity"));
  reconstruct(balanced.anchors);
  if (pipeline.episode_metadata) reconstruct(balanced.anchors);
  return std::move(balanced.anchors);
}
umr::Cache anchor_arrays(const HandAnchors &anchors, double fps, double seconds,
                         const Json &meta) {
  std::vector<double> c, d, force; std::vector<uint8_t> active;
  for (const auto &frame : anchors) for (const auto &a : frame) {
    for (int j = 0; j < 3; ++j) { c.push_back(a.point[j]); d.push_back(a.direction[j]); }
    force.push_back(a.force); active.push_back(a.active);
  }
  const size_t n = anchors.size();
  std::vector<std::string> names;
  for(auto finger:{"thumb","index","middle","ring","pinky"})
    for(auto segment:{"proximal","middle","distal"})names.emplace_back(std::string(finger)+"_"+segment);
  for(auto palm:{"palm","upper_palm","pinky_base"})names.emplace_back(palm);
  return {{"anchors_region_names", umr::unicode_strings(names)},
          {"anchors_c", array(c, {n,18,3}, "<f8")},
          {"anchors_d", array(d, {n,18,3}, "<f8")},
          {"anchors_F", array(force, {n,18}, "<f8")},
          {"anchors_active", array(active, {n,18}, "|u1")},
          {"anchors_meta", umr::unicode_scalar(meta.json())},
          {"anchors_fps", array(std::vector<double>{fps}, {}, "<f8")},
          {"anchor_seconds", array(std::vector<double>{seconds}, {}, "<f8")}};
}
bool load_anchors(const fs::path &path, size_t n, HandAnchors &anchors,
                   double &seconds, Json &meta) {
  if (!fs::is_regular_file(path)) return false;
  try {
    const auto cache = umr::load_cache(path);
    auto c = values<double>(cache, "anchors_c", "<f8", {n,18,3});
    auto d = values<double>(cache, "anchors_d", "<f8", {n,18,3});
    auto f = values<double>(cache, "anchors_F", "<f8", {n,18});
    auto act = values<uint8_t>(cache, "anchors_active", "|u1", {n,18});
    seconds = values<double>(cache, "anchor_seconds", "<f8", {})[0];
    need(std::isfinite(seconds) && seconds >= 0, "invalid cached time");
    meta = umr::parse_json(umr::unicode_scalar_text(cache_field(cache, "anchors_meta")));
    anchors.resize(n);
    for (size_t t = 0; t < n; ++t) for (size_t r = 0; r < 18; ++r) {
      auto &a = anchors[t][r]; size_t k = t * 18 + r;
      a.point = Eigen::Map<const V>(&c[k*3]); a.direction = Eigen::Map<const V>(&d[k*3]);
      a.force = f[k]; a.active = act[k];
    }
    reconstruct(anchors); // ContactAnchors.from_npz_dict
    return true;
  } catch (const std::exception &) { anchors.clear(); return false; }
}
void trim_scene(HandPairInput &scene, size_t count) {
  auto &m = scene.human.motion;
  m.positions.resize(count * m.joint_names.size());
  m.rotations.resize(count * m.joint_names.size());
  scene.human.surface.vertices.resize(count);
  if (!scene.human.surface.normals.empty()) scene.human.surface.normals.resize(count);
  for (auto &body : scene.contact.bodies) if (!body.poses.empty()) body.poses.resize(count);
  if (!scene.objects.empty()) scene.objects.resize(count);
  if (scene.contact.anchors) scene.contact.anchors->resize(count);
}
HandCavitySolid cached_solid(const HandMesh &mesh, const fs::path &base,
                             const std::string &label, bool disk, bool memo) {
  Hash hash; hash.string("native-cavity-fill-v1"); hash.scalar(.001); hash.mesh(mesh);
  const auto key = hash.finish();
  static std::mutex mutex;
  static std::map<std::string, HandCavitySolid> mem;
  if (memo) { std::lock_guard lock(mutex); auto p = mem.find(key); if (p != mem.end()) return p->second; }
  HandCavitySolid solid; bool hit = false;
  const auto path = base / "solids" / (label + "_native_" + key.substr(0,20) + ".npz");
  if (disk && fs::is_regular_file(path)) try {
    auto c = umr::load_cache(path);
    auto shape = values<int64_t>(c, "shape", "<i8", {3});
    size_t n = 1;
    for (int j = 0; j < 3; ++j) {
      need(shape[j] > 1 && shape[j] <= INT_MAX && size_t(shape[j]) <= SIZE_MAX/n,
           "invalid cached cavity shape");
      solid.shape[j] = int(shape[j]); n *= size_t(shape[j]);
    }
    auto origin = values<double>(c, "origin", "<f8", {3});
    solid.origin = Eigen::Map<const V>(origin.data());
    solid.pitch = values<double>(c, "pitch", "<f8", {})[0];
    auto counts = values<int64_t>(c, "counts", "<i8", {2});
    need(solid.origin.allFinite() && solid.pitch == .001 && counts[0] >= 0 && counts[1] >= 0,
         "invalid cached cavity data");
    solid.solid_voxels = counts[0]; solid.cavity_voxels = counts[1];
    solid.shell = values<uint8_t>(c, "shell", "|u1", {n});
    solid.filled = values<uint8_t>(c, "filled", "|u1", {n});
    solid.depth = values<float>(c, "depth", "<f4", {n});
    need(size_t(counts[0]) <= n && size_t(counts[1]) <= n &&
      std::all_of(solid.depth.begin(), solid.depth.end(), [](float x){return std::isfinite(x) && x>=0;}),
      "invalid cached cavity depth/counts");
    hit = true;
  } catch (const std::exception &) { hit = false; }
  if (!hit) {
    solid = build_hand_cavity_solid(mesh);
    if (disk) store(path, {{"shape", array(std::vector<int64_t>{solid.shape[0],solid.shape[1],solid.shape[2]}, {3}, "<i8")},
       {"origin", array(std::vector<double>{solid.origin[0],solid.origin[1],solid.origin[2]}, {3}, "<f8")},
       {"pitch", array(std::vector<double>{solid.pitch}, {}, "<f8")},
       {"counts", array(std::vector<int64_t>{int64_t(solid.solid_voxels),int64_t(solid.cavity_voxels)}, {2}, "<i8")},
       {"shell", array(solid.shell, {solid.shell.size()}, "|u1")},
       {"filled", array(solid.filled, {solid.filled.size()}, "|u1")},
       {"depth", array(solid.depth, {solid.depth.size()}, "<f4")}});
  }
  if (memo) { std::lock_guard lock(mutex); if (mem.size() >= 8) mem.erase(mem.begin()); mem.insert_or_assign(key, solid); }
  return solid;
}
void load_parts(HandPairInput &scene, const fs::path &root,
                 const std::string &object, const std::vector<std::string> &names,
                 bool mirrored, int max_planes) {
  std::vector<HandObjectConvexBody> bodies;
  for (size_t b = 0; b < scene.contact.bodies.size(); ++b) {
    auto folder = root / object;
    if (scene.contact.bodies.size() > 1) folder /= names.at(b);
    std::vector<fs::path> paths;
    std::ifstream f(folder / "collision.json");
    if (f) {
      auto cfg = umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
      auto *geoms = cfg.find("geoms");
      need(geoms && geoms->kind == Json::Kind::Array, "object collision.json needs geoms array");
      for (const auto &g : geoms->items) paths.push_back(folder / text(g, "file"));
    } else {
      for (auto name : {"mesh.stl", "mesh.obj"}) if (fs::is_regular_file(folder/name)) {
        paths.push_back(folder/name); break;
      }
    }
    need(!paths.empty(), "no convex object parts under " + folder.string());
    HandObjectConvexBody body; body.poses = scene.contact.bodies[b].poses;
    for (const auto &path : paths) {
      auto points = load_hand_mesh(path).vertices;
      if (mirrored) for (auto &p : points) p.x() = -p.x();
      body.parts.push_back(std::move(points));
    }
    scene.contact.bodies[b].convex_parts = body.parts;
    bodies.push_back(std::move(body));
  }
  HandObjectPartsOptions options; options.max_planes = max_planes; options.near_hand_m.reset();
  scene.objects = prepare_hand_convex_parts(bodies, scene.human.motion.num_frames(), {}, options);
}
} // namespace

HandAnchors hand_anchors_from_keypoints(const std::vector<HandKeypoints> &kp,
    const HandObjectBody &object, double reach, double palm_reach, int samples,
    int surface_samples) {
  need(!kp.empty() && std::isfinite(reach) && reach > 0 &&
       std::isfinite(palm_reach) && palm_reach > 0 && samples > 0 && surface_samples > 0 &&
       (object.poses.empty() || object.poses.size() == kp.size()), "invalid keypoint anchor input");
  const auto surface = hand_sample_surface(object.mesh, surface_samples, 0);
  std::vector<umr::Vec3> points;
  for (const auto &v : surface.points) points.push_back({v[0],v[1],v[2]});
  umr::KDTree tree(points);
  HandAnchors anchors(kp.size());
  std::vector<std::array<double,18>> distance(kp.size());
  for (size_t t = 0; t < kp.size(); ++t) {
    distance[t].fill(INFINITY);
    std::vector<umr::Vec3> queries; std::vector<int> owners;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity(); V translation = V::Zero();
    if (!object.poses.empty()) { R = object.poses[t].topLeftCorner<3,3>(); translation = object.poses[t].topRightCorner<3,1>(); }
    auto query = [&](const V &p, int region) {
      V local = R.transpose() * (p - translation);
      queries.push_back({local[0],local[1],local[2]}); owners.push_back(region);
    };
    for (int finger = 0; finger < 5; ++finger)
      for (int segment = 0; segment < 3; ++segment) {
        int a = 1 + 4*finger + segment;
        for (int i = 0; i < samples; ++i) {
          const double s = samples == 1 ? 0. : double(i)/double(samples-1);
          query(kp[t][a] + s*(kp[t][a+1]-kp[t][a]), finger*3+segment);
        }
      }
    V palm = kp[t][0]; for (int i : {5,9,13,17}) palm += kp[t][i];
    query(palm/5., 15);
    auto nearest = tree.query(queries, 1);
    for (size_t i = 0; i < queries.size(); ++i) {
      const int r = owners[i]; const auto j = size_t(nearest[i]);
      V delta(surface.points[j][0]-queries[i][0], surface.points[j][1]-queries[i][1], surface.points[j][2]-queries[i][2]);
      double d = std::sqrt((delta[0]*delta[0] + delta[1]*delta[1]) + delta[2]*delta[2]);
      if (d < distance[t][r]) {
        distance[t][r] = d; anchors[t][r].point = R*surface.points[j] + translation;
        anchors[t][r].direction = -(R*surface.normals[j]);
      }
    }
  }
  for (size_t t = 0; t < kp.size(); ++t) for (int r = 0; r < 18; ++r) {
    double limit = r == 15 ? palm_reach : reach;
    auto near = [&](size_t i) { return distance[i][r] < limit; };
    auto &a = anchors[t][r];
    a.active = int(near(t ? t-1 : 0)) + int(near(t)) + int(near(std::min(t+1,kp.size()-1))) >= 2;
    a.force = a.active ? std::clamp(1.-std::min(distance[t][r],limit)/limit,.1,1.) : 0.;
  }
  reconstruct(anchors);
  return anchors;
}

Json dexterous_penetration_fix_settings() {
  return DexterousPenetrationFixSettings{}.to_value();
}

DexterousBenchInput prepare_dexterous_bench_input(const std::string &sequence,
    const DexterousBenchInputOptions &o) {
  const auto total_start = Clock::now(), load_start = total_start;
  need(o.dataset == "grab" || o.dataset == "arctic" || o.dataset == "oakink2", "unknown dexterous dataset");
  need(o.side == "right" || o.side == "left", "side must be right or left");
  const auto contact_hands = o.contact_hands.empty() ? o.side : o.contact_hands;
  need(contact_hands == "right" || contact_hands == "left" || contact_hands == "both", "invalid contact_hands");
  need(o.crop == "contact" || o.crop == "none", "crop must be contact or none");
  need(o.hand_template == "auto" || o.hand_template == "subject" || o.hand_template == "mean", "invalid hand_template");
  need(o.pen_fill == "cavity" || o.pen_fill == "none", "invalid pen_fill");
  need(o.onset_sync == "first" || o.onset_sync == "last", "invalid onset sync mode");
  need(o.anchor_source == "mesh" || o.anchor_source == "keypoints", "invalid anchor source");
  need(!o.max_frames || *o.max_frames > 0, "max_frames must be positive");
  need(std::isfinite(o.proximity_threshold) && o.proximity_threshold > 0 &&
       std::isfinite(o.min_cavity_ratio) && o.min_cavity_ratio >= 0, "invalid contact/cavity threshold");
  need(o.dataset == "grab" || (!o.fix_penetration && o.anchor_source == "mesh"),
       "ARCTIC/OakInk2 do not support fix-penetration or keypoint anchors");
  const bool mirror = o.side == "left"; const int side = mirror ? 1 : 0;
  const auto repo = repository(o), data = env_path("EMR_DATA_DIR", "data", repo);
  const char *root_env = o.dataset == "grab" ? "EMR_GRAB_DIR" : o.dataset == "arctic" ? "EMR_ARCTIC_DIR" : "EMR_OAKINK2_DIR";
  const auto root = o.root.empty() ? env_path(root_env, data/"raw_datasets/dexterous"/o.dataset, repo) : o.root;
  const auto mano = o.mano_models.empty() ? env_path("EMR_MANO_DIR", data/"body_models", repo) : o.mano_models;
  DexterousBenchInput out;
  std::vector<int64_t> frames;
  HandMesh rest_object; std::vector<Eigen::Matrix4d> rest_poses;
  if (o.dataset == "grab") {
    hoi::GrabInputOptions options;
    options.fps=o.fps; options.contact_pad_s=o.contact_pad_s; options.window=o.window;
    options.hand_template = o.hand_template == "mean" ? hoi::HandTemplate::Mean : o.hand_template == "subject" ? hoi::HandTemplate::Subject : hoi::HandTemplate::Auto;
    options.load_body=false; options.hand_side=side; options.crop=o.crop;
    options.contact_hands=contact_hands; options.crop_with_window=true;
    auto raw = hoi::load_grab_hoi_input(sequence, root, {}, mano, options);
    frames=raw.source_frames; out.metadata=raw.meta;
    out.mano_input=DexterousBenchManoInput{raw.mano_models[side],raw.mano_templates[side],raw.mano_inputs[side],raw.rest_hands[side]};
    out.scene.human=mano_hand_input(raw.hands[side],raw.rest_hands[side],o.fps);
    out.scene.contact.bodies.push_back({{raw.object_mesh.vertices,raw.object_mesh.faces},raw.object.object_poses,{}});
    rest_object={raw.object_mesh.vertices,raw.object_mesh.faces}; rest_poses=raw.object.object_poses;
    out.metadata.set("hand_template",Json::string(raw.hand_template[side]+(mirror?" (mirrored)":"")));
    out.metadata.set("hand_pose",Json::string("fullpose"));
    out.body_names={"object"};
  } else {
    hoi::NativeHoiInputOptions options;
    options.fps=o.fps; options.contact_pad_s=o.contact_pad_s; options.crop_threshold=o.crop_threshold;
    options.window=o.window; options.mano_models=mano; options.load_body=false; options.hand_side=side;
    options.crop=o.crop; options.contact_hands=contact_hands; options.crop_with_window=true;
    hoi::NativeHoiInput raw;
    if (o.dataset == "arctic") raw=hoi::load_arctic_hoi_input(root,sequence,options);
    else {
      need(o.oakink2_clip.has_value(),"OakInk2 preparation requires its manifest primitive entry");
      raw=hoi::load_oakink2_hoi_input(root,*o.oakink2_clip,options);
    }
    frames=raw.source_frames;
    out.mano_input=DexterousBenchManoInput{raw.hands[side].model,raw.hands[side].template_vertices,raw.hands[side].reposing,raw.hands[side].rest};
    out.scene.human=mano_hand_input(raw.hands[side].world,raw.hands[side].rest,o.fps);
    for (size_t id : raw.selected_bodies) {
      const auto &b=raw.raw_bodies.at(id);
      out.scene.contact.bodies.push_back({{b.mesh.vertices,b.mesh.faces},b.poses,{}});
      out.body_names.push_back(b.name);
    }
    rest_object={raw.object_mesh.vertices,raw.object_mesh.faces}; rest_poses=raw.object.object_poses;
    // Construct the original episode schema, rather than forwarding HOI-only metadata.
    out.metadata=Json::object();
    for (const auto *key : {"dataset","sequence","subject","object"}) out.metadata.set(key,field(raw.metadata,key));
    out.metadata.set("source_fps",Json::floating(raw.source_fps));
    out.metadata.set("stride",integer(int64_t(std::nearbyint(raw.source_fps/o.fps))));
    out.metadata.set("hand_template",Json::string(raw.hands[side].template_name));
    if (o.dataset == "arctic") {
      auto seq=raw.sequence; auto a=seq.find('_'), b=seq.find('_',a+1);
      out.metadata.set("intent",Json::string(seq.substr(a+1,b-a-1)));
      out.metadata.set("source_num_frames",field(raw.metadata,"source_num_frames"));
      out.metadata.set("hand_pose",Json::string("pose + hand_mean"));
      out.metadata.set("object_mesh",Json::string("meta/object_vtemplates/"+text(raw.metadata,"object")+"/mesh.obj"));
      auto range=Json::array(); range.items={Json::floating(raw.articulation.minCoeff()),Json::floating(raw.articulation.maxCoeff())};
      out.metadata.set("articulation_rad",std::move(range));
    } else {
      const auto &clip=*o.oakink2_clip;
      for (const auto *key : {"oakink2_sequence","primitive_range","pad_s","object_mesh"}) out.metadata.set(key,field(raw.metadata,key));
      out.metadata.set("object_mesh",Json::string(
          fs::path(text(raw.metadata,"object_mesh")).lexically_relative(root).generic_string()));
      out.metadata.set("object_name",field(clip.metadata,"object_name"));
      out.metadata.set("intent",field(clip.metadata,"primitive"));
      out.metadata.set("interaction_mode",field(clip.metadata,"mode"));
      out.metadata.set("betas_spread",field(field(raw.metadata,"betas_spread"),o.side));
    }
  }
  if (mirror) {
    out.scene.human=mirror_hand_scene(out.scene.human);
    out.scene.contact=mirror_hand_contacts(out.scene.contact);
    HandContactSourceInput contact; contact.bodies.push_back({rest_object,rest_poses,{}});
    contact=mirror_hand_contacts(contact); rest_object=contact.bodies[0].mesh; rest_poses=contact.bodies[0].poses;
    if(out.mano_input) {
      for(auto &p:out.mano_input->rest.vertices)p.x()=-p.x();
      for(auto &p:out.mano_input->rest.keypoints)p.x()=-p.x();
      for(auto &f:out.mano_input->rest.faces)std::swap(f[0],f[2]);
    }
  }
  out.scene.contact.kind=HandContactKind::Proximity; out.scene.contact.threshold=o.proximity_threshold;
  out.metadata.set("fps",Json::floating(o.fps)); out.metadata.set("source_frames",ids(frames));
  out.metadata.set("hand",Json::string(o.side)); out.metadata.set("mirrored",mirror?Json::string("x"):Json{});
  out.metadata.set("flat_hand_mean",Json::logical(true));
  if (o.dataset != "oakink2") {
    out.metadata.set("crop",Json::string(o.crop));
    out.metadata.set("contact_pad_s",o.crop=="contact"?Json::floating(o.contact_pad_s):Json{});
    out.metadata.set("window",o.window?ids({o.window->first,o.window->second}):Json{});
    if (o.dataset == "arctic") out.metadata.set("crop_threshold",o.crop=="contact"?Json::floating(o.crop_threshold):Json{});
  }
  out.scene.human.motion.meta=out.metadata;
  const auto rel=text(out.metadata,"sequence");
  out.label=clip_label(rel)+(mirror?"_left":"");
  out.name=out.label; // BenchClip.name returns its label override.
  out.load_seconds=elapsed(load_start);
  auto pipeline=o.pipeline;
  auto clean=pipeline.cleanup.value_or(HandContactCleanup{}); clean.sync_last=o.onset_sync=="last";
  pipeline.cleanup=clean; pipeline.episode_metadata=true;
  const auto base=cache_root(o);
  const auto key=anchor_key(out.scene,out.metadata,pipeline);
  const auto anchor_path=base/(safe_label(out.label)+"_native_"+key.substr(0,20)+".npz");
  bool cached=o.anchor_cache && load_anchors(anchor_path,frames.size(),out.grading_anchors,out.anchor_seconds,out.grading_anchor_metadata);
  if(!cached) {
    auto start=Clock::now();
    out.grading_anchors=episode_anchors(out.scene,pipeline,out.grading_anchor_metadata);
    out.anchor_seconds=elapsed(start);
    auto &meta=out.grading_anchor_metadata;
    meta.set("grab_sequence",Json::string(rel)); meta.set("threshold",Json::floating(o.proximity_threshold));
    if(o.anchor_cache)store(anchor_path,anchor_arrays(out.grading_anchors,o.fps,out.anchor_seconds,meta));
  }
  const auto extracted=frames.size();
  if(o.max_frames && *o.max_frames<frames.size()) {
    frames.resize(*o.max_frames); trim_scene(out.scene,frames.size());
    rest_poses.resize(frames.size()); out.grading_anchors.resize(frames.size());
    reconstruct(out.grading_anchors); // bench.cut_clip creates ContactAnchors again
    auto &parameters=out.mano_input->parameters;
    parameters.global_orient=parameters.global_orient.topRows(frames.size()).eval();
    parameters.hand_pose=parameters.hand_pose.topRows(frames.size()).eval();
    parameters.translation=parameters.translation.topRows(frames.size()).eval();
    out.metadata.set("source_frames",ids(frames));
  }
  out.metadata.set("anchor_cache_hit",Json::logical(cached));
  out.metadata.set("anchor_extraction_frames",integer(extracted));
  out.metadata.set("pen_fill",Json::string(o.pen_fill));
  out.metric_solids.resize(out.scene.contact.bodies.size());
  bool open=false;
  if(o.pen_fill=="cavity") {
    auto ratios=Json::object(); double ratio=0.;
    for(size_t b=0;b<out.scene.contact.bodies.size();++b) {
      auto label=safe_label(text(out.metadata,"object"))+(mirror?"_mirrored":"");
      if(out.scene.contact.bodies.size()>1)label+="_"+out.body_names[b];
      auto solid=cached_solid(out.scene.contact.bodies[b].mesh,base,label,o.anchor_cache,fast_prep(o));
      ratio=double(solid.cavity_voxels)/std::max(size_t(1),solid.solid_voxels);
      ratios.set(out.body_names[b],Json::floating(ratio));
      if(ratio>=o.min_cavity_ratio) {out.metric_solids[b]=std::move(solid);open=true;}
    }
    out.metadata.set("object_cavity_ratio",out.scene.contact.bodies.size()>1?ratios:Json::floating(ratio));
  }
  out.metadata.set("object_open_cavity",Json::logical(open));
  out.metadata.set("penetration_source",Json::string(open?"mesh+cavity_fill":"mesh"));
  out.scene.contact.anchors=out.grading_anchors;
  out.solver_anchor_metadata=out.grading_anchor_metadata;
  out.grading_human=out.scene.human;
  if(o.fix_penetration) {
    need(out.mano_input.has_value() && out.scene.contact.bodies.size()==1,
         "penetration correction requires a MANO hand and a rigid object");
    hoi::ManoOptions model_options;
    model_options.right=true; model_options.flat_hand_mean=true;
    model_options.use_pca=false; model_options.template_vertices=out.mano_input->template_vertices;
    model_options.pose_blend_profile=hoi::ManoPoseBlendProfile::Ambient;
    auto fixed=apply_dexterous_penetration_fix(out.mano_input->model,model_options,
        out.mano_input->parameters,out.scene.contact.bodies[0],{},
        o.anchor_cache?base/"sdf":fs::path{},fast_prep(o));
    out.scene.human=mano_hand_input(fixed.sequence,fixed.rest,o.fps);
    out.mano_input->parameters=std::move(fixed.parameters);
    out.mano_input->rest=std::move(fixed.rest);
    out.penetration_fix_report=fixed.report;
    out.metadata.set("penetration_fix",fixed.report);
    out.scene.human.motion.meta=out.metadata;
    rebuild_dexterous_bench_anchors(out,o);
  }
  if(o.anchor_source=="keypoints") {
    std::vector<HandKeypoints> kp(frames.size());
    for(size_t t=0;t<frames.size();++t) for(int k=0;k<21;++k)
      kp[t][k]=out.grading_human.motion.positions[t*21+k];
    out.scene.contact.anchors=hand_anchors_from_keypoints(kp,{rest_object,rest_poses,{}});
    out.solver_anchor_metadata=Json::object();
    out.solver_anchor_metadata.set("source",Json::string("keypoints"));
    out.solver_anchor_metadata.set("reach_m",Json::floating(.012));
    out.solver_anchor_metadata.set("palm_reach_m",Json::floating(.020));
  }
  if(o.fix_penetration) {
    int64_t active=0;
    for(const auto &frame:*out.scene.contact.anchors)for(const auto &a:frame)active+=a.active;
    out.penetration_fix_report.set("solver_anchor_frames",integer(active));
  }
  if(!o.object_parts.empty())load_parts(out.scene,o.object_parts,text(out.metadata,"object"),out.body_names,mirror,o.object_max_planes);
  out.scene.human.motion.meta=out.metadata;
  out.preparation_seconds=elapsed(total_start);
  return out;
}

void rebuild_dexterous_bench_anchors(DexterousBenchInput &input,
    const DexterousBenchInputOptions &options) {
  auto pipeline=options.pipeline;
  auto clean=pipeline.cleanup.value_or(HandContactCleanup{});
  clean.sync_last=options.onset_sync=="last";
  pipeline.cleanup=clean; pipeline.episode_metadata=true;
  const auto key=anchor_key(input.scene,input.metadata,pipeline);
  const auto path=cache_root(options)/(safe_label(input.label)+"_native_"+key.substr(0,20)+".npz");
  HandAnchors anchors; double seconds=0; Json metadata=Json::object();
  bool hit=options.anchor_cache && load_anchors(path,input.scene.human.motion.num_frames(),anchors,seconds,metadata);
  if(!hit) {
    auto start=Clock::now();
    anchors=episode_anchors(input.scene,pipeline,metadata);
    seconds=elapsed(start);
    metadata.set("grab_sequence",field(input.metadata,"sequence"));
    metadata.set("threshold",Json::floating(input.scene.contact.threshold));
    if(options.anchor_cache)store(path,anchor_arrays(anchors,input.scene.human.motion.fps,seconds,metadata));
  }
  input.scene.contact.anchors=std::move(anchors);
  input.solver_anchor_metadata=std::move(metadata);
}
} // namespace htmr::emr
