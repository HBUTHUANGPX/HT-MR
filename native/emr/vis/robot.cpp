#include "robot.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <libqhull_r/qhull_ra.h>
#include <limits>
#include <map>
#include <mujoco/mujoco.h>
#include <set>
#include <stdexcept>

namespace htmr::emr::vis {
namespace {
using V = Eigen::Vector3d;
using I = Eigen::Vector3i;
using HandPoints = std::vector<V>;
struct HandMesh {
  HandPoints vertices;
  std::vector<I> faces;
};
void need(bool ok, const std::string &why) {
  if (!ok)
    throw std::invalid_argument("RobotRenderer: " + why);
}
// Same Qhull/trimesh construction used by the evaluator's reference sampler.
// Keep triangle ordering: rasterizer depth ties choose the earlier face.
HandPoints sphere_vertices() {
  constexpr double a = .5257311121191336, b = .85065080835204;
  HandPoints v{{-a, b, 0}, {a, b, 0}, {-a, -b, 0}, {a, -b, 0},
               {0, -a, b}, {0, a, b}, {0, -a, -b}, {0, a, -b},
               {b, 0, -a}, {b, 0, a}, {-b, 0, -a}, {-b, 0, a}};
  std::vector<I> faces{{0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10},
                       {0, 10, 11}, {1, 5, 9},  {5, 11, 4}, {11, 10, 2},
                       {10, 7, 6},  {7, 1, 8},  {3, 9, 4},  {3, 4, 2},
                       {3, 2, 6},   {3, 6, 8},  {3, 8, 9},  {4, 9, 5},
                       {2, 4, 11},  {6, 2, 10}, {8, 6, 7},  {9, 8, 1}};
  for (int iteration = 0; iteration < 2; ++iteration) {
    // Trimesh unique_rows packs two int64 columns with column 1 high.
    std::map<std::pair<int, int>, int> edges;
    for (auto f : faces)
      for (int j = 0; j < 3; ++j)
        edges[{std::max(f[j], f[(j + 1) % 3]),
               std::min(f[j], f[(j + 1) % 3])}] = 0;
    for (auto &[e, i] : edges) {
      i = int(v.size());
      v.push_back((v[e.first] + v[e.second]) * .5);
    }
    std::vector<I> next;
    for (auto f : faces) {
      int mid[3];
      for (int j = 0; j < 3; ++j)
        mid[j] = edges.at(
            {std::max(f[j], f[(j + 1) % 3]), std::min(f[j], f[(j + 1) % 3])});
      next.push_back({f[0], mid[0], mid[2]});
      next.push_back({mid[0], f[1], mid[1]});
      next.push_back({mid[2], mid[1], f[2]});
      next.push_back({mid[0], mid[1], mid[2]});
    }
    faces = std::move(next);
    for (auto &p : v) {
      double length = p.norm();
      V unit = p / length;
      p += unit * (1. - length);
    }
  }
  return v;
}
HandMesh convex_mesh(const HandPoints &points) {
  need(points.size() >= 4, "hull needs four points");
  auto build = [&](const char *options) -> std::optional<HandMesh> {
    std::vector<double> xyz;
    for (auto &p : points)
      for (int k = 0; k < 3; ++k)
        xyz.push_back(p[k]);
    qhT state;
    qhT *qh = &state;
    qh_zero(qh, stderr);
    struct Cleanup {
      qhT *q;
      ~Cleanup() {
        qh_freeqhull(q, !qh_ALL);
        int a, b;
        qh_memfreeshort(q, &a, &b);
      }
    } cleanup{qh};
    std::vector<char> flags(options, options + std::strlen(options) + 1);
    if (qh_new_qhull(qh, 3, int(points.size()), xyz.data(), False, flags.data(),
                     nullptr, stderr))
      return {};
    qh_triangulate(qh);
    std::set<int> ids;
    vertexT *vertex;
    FORALLvertices ids.insert(qh_pointid(qh, vertex->point));
    HandMesh mesh;
    std::map<int, int> remap;
    for (int id : ids) {
      remap[id] = int(mesh.vertices.size());
      mesh.vertices.push_back(points[id]);
    }
    facetT *facet;
    FORALLfacets {
      need(qh_setsize(qh, facet->vertices) == 3, "nontriangular hull facet");
      I f;
      for (int j = 0; j < 3; ++j) {
        auto *v = static_cast<vertexT *>(SETelem_(facet->vertices, j));
        f[j] = remap.at(qh_pointid(qh, v->point));
      }
      V cross = (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                    .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]]);
      if (cross.norm() > 1e-13)
        mesh.faces.push_back(f);
    }
    V centroid = V::Zero();
    double total = 0;
    for (auto f : mesh.faces) {
      double a = .5 * (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                          .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]])
                          .norm();
      centroid +=
          a *
          ((mesh.vertices[f[0]] + mesh.vertices[f[1]] + mesh.vertices[f[2]]) /
           3.);
      total += a;
    }
    need(total > 0, "degenerate convex hull");
    centroid /= total;
    for (auto &f : mesh.faces) {
      V cross = (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                    .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]]);
      V center =
          (mesh.vertices[f[0]] + mesh.vertices[f[1]] + mesh.vertices[f[2]]) /
          3.;
      if (cross.dot(center - centroid) < 0)
        std::swap(f[0], f[2]);
    }
    // Trimesh process=True merges vertices at 1e-8, preserving first
    // occurrence.
    std::map<std::array<int64_t, 3>, int> merged;
    HandPoints compact;
    std::vector<int> mapping(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
      std::array<int64_t, 3> key;
      for (int k = 0; k < 3; ++k)
        key[k] = int64_t(std::nearbyint(mesh.vertices[i][k] * 1e8));
      auto [it, inserted] = merged.emplace(key, int(compact.size()));
      if (inserted)
        compact.push_back(mesh.vertices[i]);
      mapping[i] = it->second;
    }
    for (auto &f : mesh.faces)
      for (int k = 0; k < 3; ++k)
        f[k] = mapping[f[k]];
    mesh.vertices = std::move(compact);
    return mesh;
  };
  auto mesh = build("qhull Qt QbB Pp");
  if (!mesh)
    mesh = build("qhull Qt QJ");
  need(bool(mesh), "convex hull failed");
  return std::move(*mesh);
}

} // namespace
Mesh hull_mesh(const Matrix &points, const Eigen::VectorXd &radii) {
  need(points.cols() == 3 && radii.size() == points.rows() &&
           points.allFinite() && radii.allFinite(),
       "hull points/radii shape or finiteness");
  HandPoints cloud;
  const bool balls = (radii.array() != 0.).any();
  if (balls) {
    static const auto ball = sphere_vertices();
    for (Eigen::Index i = 0; i < points.rows(); ++i)
      for (const auto &v : ball)
        cloud.push_back(points.row(i).transpose() + radii[i] * v);
  } else
    for (Eigen::Index i = 0; i < points.rows(); ++i)
      cloud.push_back(points.row(i).transpose());
  auto h = convex_mesh(cloud);
  Mesh out;
  out.vertices.resize(h.vertices.size(), 3);
  out.faces.resize(h.faces.size(), 3);
  for (size_t i = 0; i < h.vertices.size(); ++i)
    out.vertices.row(i) = h.vertices[i].transpose();
  for (size_t i = 0; i < h.faces.size(); ++i)
    out.faces.row(i) = h.faces[i].transpose();
  return out;
}
FloorMesh floor_mesh(const V &center, double half, double tile) {
  need(center.allFinite() && std::isfinite(half) && half >= 0 &&
           std::isfinite(tile) && tile > 0,
       "floor parameters");
  double nx = std::nearbyint(2 * half / tile),
         x0 = std::floor((center.x() - half) / tile),
         y0 = std::floor((center.y() - half) / tile);
  need(nx >= 0 && nx <= 10000 &&
           std::abs(x0) < double(std::numeric_limits<int64_t>::max()) - 10000 &&
           std::abs(y0) < double(std::numeric_limits<int64_t>::max()) - 10000,
       "floor extent");
  int n = int(nx);
  int64_t i0 = int64_t(x0), j0 = int64_t(y0);
  FloorMesh out;
  out.vertices.resize(4 * n * n, 3);
  out.colors.resize(4 * n * n, 3);
  out.faces.resize(2 * n * n, 3);
  int k = 0, f = 0;
  for (int64_t i = i0; i < i0 + n; ++i)
    for (int64_t j = j0; j < j0 + n; ++j) {
      double x = i * tile, y = j * tile;
      out.vertices.row(k) << x, y, 0;
      out.vertices.row(k + 1) << x + tile, y, 0;
      out.vertices.row(k + 2) << x + tile, y + tile, 0;
      out.vertices.row(k + 3) << x, y + tile, 0;
      out.faces.row(f++) << k, k + 1, k + 2;
      out.faces.row(f++) << k, k + 2, k + 3;
      out.colors.middleRows(k, 4).setConstant((i + j) % 2 ? .92 : .8);
      k += 4;
    }
  return out;
}
HumanSkeleton
human_skeleton(const HumanMotion &motion, double scale, double floor_dz,
               const std::optional<std::vector<std::string>> &joints) {
  const size_t frames = motion.num_frames();
  std::vector<std::string> names =
      joints ? *joints
             : std::vector<std::string>(
                   motion.joint_names.begin(),
                   motion.joint_names.begin() +
                       std::min<size_t>(22, motion.joint_names.size()));
  std::vector<int> indices;
  std::map<int, int> lookup;
  for (const auto &name : names) {
    int j = motion.index(name);
    lookup[j] = int(indices.size());
    indices.push_back(j);
  }
  HumanSkeleton out;
  out.points.resize(frames);
  for (int j : indices) {
    auto p = lookup.find(motion.parents[j]);
    out.parents.push_back(p == lookup.end() ? -1 : p->second);
  }
  for (size_t t = 0; t < frames; ++t) {
    out.points[t].resize(indices.size(), 3);
    for (size_t j = 0; j < indices.size(); ++j) {
      V p =
          motion.positions[t * motion.joint_names.size() + indices[j]] * scale;
      p.z() -= floor_dz;
      out.points[t].row(j) = p.transpose();
    }
  }
  return out;
}
RobotRenderer::RobotRenderer(eval::RobotModel &model, int w, int h,
                             std::string requested)
    : width(w), height(h), view(std::move(requested)), model_(&model) {
  need(view == "visual" || view == "collision",
       "view must be visual or collision");
  need(width > 0 && height > 0, "image dimensions");
  const auto &m = model.mj_model();
  const auto feet = model.foot_bodies();
  const auto foot = model.foot_geoms();
  auto append = [&](int g) {
    if (view == "visual" && m.geom_rgba[4 * g + 3] <= 0)
      return;
    Mesh mesh;
    if (view == "visual" && m.geom_type[g] == mjGEOM_MESH) {
      int mid = m.geom_dataid[g], va = m.mesh_vertadr[mid],
          vn = m.mesh_vertnum[mid], fa = m.mesh_faceadr[mid],
          fn = m.mesh_facenum[mid];
      mesh.vertices.resize(vn, 3);
      mesh.faces.resize(fn, 3);
      for (int i = 0; i < vn; ++i)
        for (int j = 0; j < 3; ++j)
          mesh.vertices(i, j) = m.mesh_vert[3 * (va + i) + j];
      for (int i = 0; i < fn; ++i)
        for (int j = 0; j < 3; ++j)
          mesh.faces(i, j) = m.mesh_face[3 * (fa + i) + j];
    } else {
      auto p = model.geometry_points(g);
      Matrix pts(p.size(), 3);
      Eigen::VectorXd radii(p.size());
      for (size_t i = 0; i < p.size(); ++i) {
        pts.row(i) = p[i].local.transpose();
        radii[i] = p[i].radius;
      }
      mesh = hull_mesh(pts, radii);
    }
    geoms.push_back({g, std::move(mesh.vertices), std::move(mesh.faces)});
    if (view == "visual")
      colors.emplace_back(m.geom_rgba[4 * g], m.geom_rgba[4 * g + 1],
                          m.geom_rgba[4 * g + 2]);
    else
      colors.push_back(foot.contains(g) || m.geom_bodyid[g] == feet[0] ||
                               m.geom_bodyid[g] == feet[1]
                           ? FOOT_COLOR
                           : BODY_COLOR);
  };
  if (view == "visual")
    for (int g : model.visual_geoms())
      append(g);
  else
    for (int g : model.evaluation_geoms())
      append(g);
  need(!geoms.empty(), "no " + view + " geoms to draw");
}
std::vector<Matrix> RobotRenderer::geom_vertices() const {
  const auto &d = model_->mj_data();
  std::vector<Matrix> result;
  result.reserve(geoms.size());
  for (const auto &g : geoms) {
    Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> r(
        d.geom_xmat + 9 * g.geom);
    Eigen::Map<const V> p(d.geom_xpos + 3 * g.geom);
    Matrix v = g.vertices * r.transpose();
    v.rowwise() += p.transpose();
    result.push_back(std::move(v));
  }
  return result;
}
Image RobotRenderer::render_frame(const Eigen::Ref<const Eigen::VectorXd> &q,
                                  const Matrix *human_points,
                                  const std::vector<int> &parents,
                                  const std::string &label,
                                  const V &human_offset, const V &view_dir,
                                  double distance) {
  need(view_dir.allFinite() && view_dir.norm() > 0 && std::isfinite(distance) &&
           distance > 0,
       "camera parameters");
  model_->set_qpos(q);
  Scene scene;
  auto floor = floor_mesh(q.head<3>());
  scene.add_mesh(floor.vertices, floor.faces, Color(.7, .7, .7), floor.colors,
                 false);
  auto world = geom_vertices();
  for (size_t i = 0; i < geoms.size(); ++i)
    scene.add_mesh(world[i], geoms[i].faces, Color(colors[i]), {}, false);
  if (human_points) {
    need(human_points->cols() == 3 &&
             human_points->rows() == Eigen::Index(parents.size()),
         "human points/parents shape");
    Matrix pts = *human_points;
    pts.rowwise() += human_offset.transpose();
    size_t count = std::count_if(parents.begin(), parents.end(),
                                 [](int p) { return p >= 0; });
    Matrix starts(count, 3), ends(count, 3);
    size_t i = 0;
    for (size_t j = 0; j < parents.size(); ++j)
      if (parents[j] >= 0) {
        need(parents[j] < pts.rows(), "human parent index");
        starts.row(i) = pts.row(parents[j]);
        ends.row(i++) = pts.row(j);
      }
    scene.add_segments(starts, ends, .015, Color(HUMAN_COLOR));
    scene.add_spheres(pts, .025, Color(HUMAN_COLOR), 1);
  }
  V target(q[0], q[1], .55 * std::max(q[2], .3));
  if (human_points)
    target += .5 * human_offset;
  auto camera = look_at(target - distance * (view_dir / view_dir.norm()),
                        target, V(0, 0, 1), 40., .05);
  auto image = scene.render(camera, width, height);
  return label.empty() ? image : draw_text(image, label);
}
} // namespace htmr::emr::vis
