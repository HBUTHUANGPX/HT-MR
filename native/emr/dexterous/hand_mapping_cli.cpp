#include "emr/human/motion.hpp"
#include "emr/human/numeric.hpp"
#include "hand_mapping.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
namespace {
using namespace htmr::emr;
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
const umr::Array *find(const umr::Cache &c, const std::string &k) {
  for (auto &[name, a] : c)
    if (name == k)
      return &a;
  return nullptr;
}
const umr::Array &array(const umr::Cache &c, const std::string &k) {
  auto *a = find(c, k);
  if (!a)
    throw std::invalid_argument("surface NPZ missing " + k);
  return *a;
}
void shape(const umr::Array &a, std::initializer_list<size_t> dims) {
  need(a.shape == std::vector<size_t>(dims),
       "surface NPZ array shape mismatch");
}
double get(const umr::Array &a, size_t i) {
  return detail::numeric_value(a, i);
}
} // namespace
int main(int argc, char **argv) {
  try {
    if (argc != 8) {
      std::cerr << "usage: htmr-emr-hand-map robot.json assets thumb.json "
                   "motion.npz surface.npz mapping.json output.txt\n";
      return 2;
    }
    using namespace htmr::emr;
    auto spec = load_hand_robot_spec(argv[1], argv[2]);
    auto thumb = load_hand_thumb_map(argv[3]);
    auto motion = load_motion_npz(argv[4]);
    auto data = umr::load_cache(argv[5]);
    for (auto &[k, a] : data)
      a = umr::contiguous_array(a);
    auto &vertices = array(data, "vertices");
    need(vertices.shape.size() == 3 && vertices.shape[2] == 3,
         "vertices need [T,V,3]");
    size_t T = vertices.shape[0], V = vertices.shape[1];
    need(T == motion.num_frames(), "motion/surface frame count mismatch");
    HumanHandSurface surface;
    surface.vertices.resize(T, HandPoints(V));
    for (size_t t = 0; t < T; ++t)
      for (size_t v = 0; v < V; ++v)
        for (int k = 0; k < 3; ++k)
          surface.vertices[t][v][k] = get(vertices, (t * V + v) * 3 + k);
    auto &faces = array(data, "faces");
    need(faces.shape.size() == 2 && faces.shape[1] == 3, "faces need [F,3]");
    for (size_t i = 0; i < faces.shape[0]; ++i) {
      Eigen::Vector3i f;
      for (int k = 0; k < 3; ++k) {
        double x = get(faces, i * 3 + k);
        need(x >= 0 && x < double(V) && x == std::floor(x),
             "face index must be integral and in range");
        f[k] = x;
      }
      surface.faces.push_back(f);
    }
    auto &regions = array(data, "vertex_region");
    shape(regions, {V});
    for (size_t v = 0; v < V; ++v) {
      double x = get(regions, v);
      need(x >= 0 && x < 18 && x == std::floor(x),
           "region label must be integer 0..17");
      surface.regions.push_back(x);
    }
    if (auto *n = find(data, "vertex_normals")) {
      shape(*n, {T, V, 3});
      surface.normals.resize(T, HandPoints(V));
      for (size_t t = 0; t < T; ++t)
        for (size_t v = 0; v < V; ++v)
          for (int k = 0; k < 3; ++k)
            surface.normals[t][v][k] = get(*n, (t * V + v) * 3 + k);
    }
    if (auto *p = find(data, "vertex_palmar")) {
      shape(*p, {V});
      surface.palmar = std::vector<bool>(V);
      for (size_t v = 0; v < V; ++v)
        (*surface.palmar)[v] = get(*p, v) != 0;
    }
    auto &w = array(data, "vertex_weights");
    shape(w, {T, V});
    Eigen::MatrixXd weights(T, V);
    for (size_t t = 0; t < T; ++t)
      for (size_t v = 0; v < V; ++v)
        weights(t, v) = get(w, t * V + v);
    std::optional<Eigen::ArrayXX<bool>> activity;
    if (auto *a = find(data, "active")) {
      shape(*a, {T, 18});
      activity = Eigen::ArrayXX<bool>(T, 18);
      for (size_t t = 0; t < T; ++t)
        for (int r = 0; r < 18; ++r)
          (*activity)(t, r) = get(*a, t * 18 + r) != 0;
    }
    std::ifstream mf(argv[6]);
    need(bool(mf), "cannot read keypoint mapping JSON");
    auto map =
        umr::parse_json(std::string(std::istreambuf_iterator<char>(mf), {}));
    auto *j = map.find("keypoint_joints");
    auto *v = map.find("keypoint_vertices");
    need(j && v && j->items.size() == 21 && v->items.size() == 21,
         "mapping needs 21 keypoint_joints and keypoint_vertices");
    HumanHandKeypointMap mapping;
    for (int k = 0; k < 21; ++k) {
      need(j->items[k].kind == umr::Value::Kind::String,
           "keypoint joint must be a name or empty string");
      mapping.joints[k] = j->items[k].text;
      need(v->items[k].kind == umr::Value::Kind::Integer,
           "keypoint vertex must be integer");
      mapping.keypoint_vertices[k] = std::stoi(v->items[k].text);
    }
    HandPreparationOptions options;
    int window = 11;
    if (auto *a = map.find("anchor_window"))
      window = std::stoi(a->text);
    if (auto *a = map.find("max_iterations"))
      options.sequence.max_iterations = std::stoi(a->text);
    // This executable deliberately requires an explicit no-object declaration.
    // Convex-object / pseudo-object preparation is not silently omitted.
    auto *mode = map.find("object_mode");
    need(mode && mode->text == "none",
         "CLI currently requires explicit object_mode: none; object planes are "
         "available through map_hand_motion API");
    auto result = map_hand_motion(spec, motion, std::move(surface), mapping,
                                  weights, thumb, options, window, activity);
    std::ofstream output(argv[7]);
    need(bool(output), "cannot open output");
    output << std::setprecision(17) << "HTMR_RAW_HAND 1 "
           << result.frames.size() << '\n';
    for (size_t t = 0; t < result.frames.size(); ++t) {
      auto &f = result.frames[t];
      output << f.carry.q.size();
      for (double q : f.carry.q)
        output << ' ' << q;
      output << ' ' << f.solve.result.encoded_iterations() << ' '
             << f.solve.result.evaluation.merit << ' '
             << f.solve.result.evaluation.violation << ' ' << f.solve.rescued
             << ' ' << result.prepared.thumb_in_domain[t] << '\n';
    }
    need(bool(output), "failed writing hand output");
    std::cout << "raw native hand frames=" << result.frames.size()
              << " (filters/polish not applied)\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
