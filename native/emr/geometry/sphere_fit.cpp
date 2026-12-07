#include "sphere_fit.hpp"
#include "emr/dexterous/bench_thumb_random.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <set>
#include <stdexcept>
extern "C" {
#include <libqhull_r/qhull_ra.h>
}
namespace htmr::emr::geometry {
namespace {
constexpr double pi = std::numbers::pi;
using bench_thumb_detail::uniform01;
void require(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
Points matrix(const std::vector<Vec3> &v) {
  Points p(v.size(), 3);
  for (size_t i = 0; i < v.size(); ++i)
    p.row(i) = v[i];
  return p;
}
Points concatenate(const std::vector<Points> &v) {
  size_t n = 0;
  for (auto &p : v)
    n += p.rows();
  Points out(n, 3);
  int pos = 0;
  for (auto &p : v) {
    out.middleRows(pos, p.rows()) = p;
    pos += p.rows();
  }
  return out;
}
Points select(const Points &p, const std::vector<int> &idx) {
  Points out(idx.size(), 3);
  for (size_t i = 0; i < idx.size(); ++i)
    out.row(i) = p.row(idx[i]);
  return out;
}
Points unit_sphere(int n, umr::Pcg64 &rng) {
  Points p(n, 3);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < 3; ++j)
      p(i, j) = bench_thumb_detail::standard_normal(rng);
    p.row(i) /= p.row(i).norm();
  }
  return p;
}
double seg_distance(const Vec3 &p, const Vec3 &a, const Vec3 &b) {
  Vec3 d = b - a;
  double den = d.squaredNorm();
  double t = den < 1e-24 ? 0 : std::clamp((p - a).dot(d) / den, 0., 1.);
  return (p - (a + t * d)).norm();
}
} // namespace
Json FitSettings::to_json() const {
  return {{"grid", grid},
          {"inflate", inflate},
          {"tol", tol},
          {"target_frac", target_frac},
          {"max_spheres", max_spheres},
          {"n_targets", n_targets},
          {"min_radius", min_radius},
          {"capsule_spacing", capsule_spacing},
          {"n_check", n_check},
          {"seed", seed}};
}
FitSettings FitSettings::from_json(const Json &j) {
  FitSettings s;
#define GET(k)                                                                 \
  if (j.contains(#k))                                                          \
    s.k = j.at(#k).get<decltype(s.k)>();
  GET(grid)
  GET(inflate)
  GET(tol) GET(target_frac) GET(max_spheres) GET(n_targets) GET(min_radius)
      GET(capsule_spacing) GET(n_check) GET(seed)
#undef GET
          return s;
}
Hull convex_hull(const Points &points) {
  require(points.rows() >= 4 && points.allFinite(),
          "convex hull requires four finite points");
  Points xyz = points;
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
  char flags[] = "qhull Qt";
  if (qh_new_qhull(qh, 3, int(xyz.rows()), xyz.data(), False, flags, nullptr,
                   stderr))
    throw std::runtime_error("sphere fitting Qhull failed");
  qh_triangulate(qh);
  qh_getarea(qh, qh->facet_list);
  Hull out;
  out.area = qh->totarea;
  out.volume = qh->totvol;
  vertexT *vertex;
  FORALLvertices out.indices.push_back(qh_pointid(qh, vertex->point));
  std::sort(out.indices.begin(), out.indices.end());
  std::vector<Vec3> normals;
  std::vector<double> offsets;
  facetT *facet;
  FORALLfacets {
    if (facet->upperdelaunay)
      continue;
    require(qh_setsize(qh, facet->vertices) == 3, "triangulated hull facet");
    Eigen::Vector3i f;
    for (int i = 0; i < 3; ++i)
      f[i] = qh_pointid(
          qh, static_cast<vertexT *>(SETelem_(facet->vertices, i))->point);
    // ConvexHull preserves Qhull facet vertex order in three dimensions.
    out.faces.push_back(f);
    normals.emplace_back(facet->normal[0], facet->normal[1], facet->normal[2]);
    offsets.push_back(-facet->offset);
  }
  out.normals = matrix(normals);
  out.offsets = Eigen::Map<Eigen::VectorXd>(offsets.data(), offsets.size());
  return out;
}
Points fibonacci_directions(int n, double offset) {
  require(n > 0 && offset > 0 && offset < 1, "invalid Fibonacci directions");
  Points p(n, 3);
  for (int i = 0; i < n; ++i) {
    double k = i + offset, z = 1. - 2. * k / n,
           phi = pi * (3. - std::sqrt(5.)) * k,
           r = std::sqrt(std::max(0., 1. - z * z));
    p.row(i) << r * std::cos(phi), r * std::sin(phi), z;
  }
  return p;
}
std::pair<std::vector<int>, Json>
support_points(const Points &vertices, double tol, int n_dirs, int n_check) {
  require(tol >= 0 && std::isfinite(tol),
          "support tolerance must be nonnegative");
  auto h = convex_hull(vertices);
  Points v = select(vertices, h.indices), dirs = fibonacci_directions(n_dirs);
  // Store sparse near-support incidences rather than the full D x H matrix.
  // Every vertex is connected to exactly the directions it covers within tol.
  std::vector<std::vector<int>> covered(v.rows()), eligible(n_dirs);

  for (int i = 0; i < n_dirs; ++i) {
    double b = -INFINITY;
    for (int k = 0; k < v.rows(); ++k)
      b = std::max(b, dirs.row(i).dot(v.row(k)));
    for (int k = 0; k < v.rows(); ++k)
      if (dirs.row(i).dot(v.row(k)) >= b - tol) {
        covered[k].push_back(i);
        eligible[i].push_back(k);
      }
  }
  std::vector<int> gain(v.rows());
  for (int k = 0; k < v.rows(); ++k)
    gain[k] = covered[k].size();
  std::vector<bool> violated(n_dirs, true);
  std::vector<int> selected;
  for (;;) {
    auto it = std::max_element(gain.begin(), gain.end());
    if (it == gain.end() || *it == 0)
      break;
    int k = it - gain.begin();
    selected.push_back(k);
    for (int i : covered[k])
      if (violated[i]) {
        violated[i] = false;
        for (int j : eligible[i])
          --gain[j];
      }
  }
  require(!selected.empty(), "support selection empty");
  double maxerr = 0;
  Points check = fibonacci_directions(n_check, .25);
  for (int i = 0; i < n_check; ++i) {
    double b = -INFINITY, c = -INFINITY;
    for (int k = 0; k < v.rows(); ++k)
      b = std::max(b, check.row(i).dot(v.row(k)));
    for (int k : selected)
      c = std::max(c, check.row(i).dot(v.row(k)));
    maxerr = std::max(maxerr, b - c);
  }
  std::vector<int> idx;
  for (int k : selected)
    idx.push_back(h.indices[k]);
  return {idx,
          {{"hull_vertices", v.rows()},
           {"points", idx.size()},
           {"tol_mm", 1000 * tol},
           {"n_dirs", n_dirs},
           {"n_check", n_check},
           {"max_error_mm", 1000 * maxerr}}};
}
Points part_vertices(const Part &p, int n) {
  if (auto h = std::get_if<HullPart>(&p))
    return h->vertices;
  Points dirs = fibonacci_directions(n);
  if (auto s = std::get_if<SpherePart>(&p))
    return (s->radius * dirs).rowwise() + s->center.transpose();
  auto c = std::get<CapsulePart>(p);
  Points out(2 * n, 3);
  out.topRows(n) = (c.radius * dirs).rowwise() + c.p0.transpose();
  out.bottomRows(n) = (c.radius * dirs).rowwise() + c.p1.transpose();
  return out;
}
Points hull_surface_samples(const Points &vertices, int n, umr::Pcg64 &rng) {
  require(n >= 0, "negative surface samples");
  auto h = convex_hull(vertices);
  std::vector<double> area;
  double sum = 0;
  for (auto f : h.faces) {
    Vec3 a = vertices.row(f[0]), b = vertices.row(f[1]), c = vertices.row(f[2]);
    sum += .5 * (b - a).cross(c - a).norm();
    area.push_back(sum);
  }
  // NumPy choice normalizes areas, then the cumulative distribution a second
  // time.
  for (double &a : area)
    a /= sum;
  double total = area.back();
  for (double &a : area)
    a /= total;
  std::vector<int> face(n);
  for (int i = 0; i < n; ++i)
    face[i] = std::upper_bound(area.begin(), area.end(), uniform01(rng)) -
              area.begin();
  std::vector<double> u(n), v(n);
  for (auto &a : u)
    a = uniform01(rng);
  for (auto &a : v)
    a = uniform01(rng);
  Points out(n, 3);
  for (int i = 0; i < n; ++i) {
    if (u[i] + v[i] > 1) {
      u[i] = 1 - u[i];
      v[i] = 1 - v[i];
    }
    auto f = h.faces[std::min(face[i], int(h.faces.size()) - 1)];
    out.row(i) = vertices.row(f[0]) +
                 u[i] * (vertices.row(f[1]) - vertices.row(f[0])) +
                 v[i] * (vertices.row(f[2]) - vertices.row(f[0]));
  }
  return out;
}
Points part_surface_samples(const Part &p, int n, umr::Pcg64 &rng) {
  if (auto h = std::get_if<HullPart>(&p))
    return hull_surface_samples(h->vertices, n, rng);
  if (auto s = std::get_if<SpherePart>(&p))
    return (s->radius * unit_sphere(n, rng)).rowwise() + s->center.transpose();
  auto c = std::get<CapsulePart>(p);
  Vec3 axis = c.p1 - c.p0;
  double length = axis.norm();
  if (length < 1e-12)
    return (c.radius * unit_sphere(n, rng)).rowwise() + c.p0.transpose();
  Vec3 a = axis / length,
       tmp = std::abs(a[0]) < .9 ? Vec3::UnitX() : Vec3::UnitY();
  Vec3 e1 = a.cross(tmp).normalized(), e2 = a.cross(e1);
  double side = 2 * pi * c.radius * length, caps = 4 * pi * c.radius * c.radius;
  int ns = int(std::nearbyint(n * side / (side + caps)));
  std::vector<double> phi(ns), t(ns);
  for (double &x : phi)
    x = uniform01(rng) * 2 * pi;
  for (double &x : t)
    x = uniform01(rng);
  Points out(n, 3);
  for (int i = 0; i < ns; ++i)
    out.row(i) = c.p0 + t[i] * axis +
                 c.radius * (std::cos(phi[i]) * e1 + std::sin(phi[i]) * e2);
  Points v = unit_sphere(n - ns, rng);
  for (int i = ns; i < n; ++i) {
    Vec3 dir = v.row(i - ns);
    out.row(i) = (dir.dot(a) >= 0 ? c.p1 : c.p0) + c.radius * dir;
  }
  return out;
}
double part_area(const Part &p) {
  if (auto s = std::get_if<SpherePart>(&p))
    return 4 * pi * s->radius * s->radius;
  if (auto c = std::get_if<CapsulePart>(&p))
    return 2 * pi * c->radius * (c->p1 - c->p0).norm() +
           4 * pi * c->radius * c->radius;
  return convex_hull(std::get<HullPart>(p).vertices).area;
}
Eigen::VectorXd part_depth(const Points &pts, const Part &p) {
  Eigen::VectorXd d(pts.rows());
  if (auto s = std::get_if<SpherePart>(&p)) {
    for (int i = 0; i < pts.rows(); ++i)
      d[i] = s->radius - (pts.row(i).transpose() - s->center).norm();
  } else if (auto c = std::get_if<CapsulePart>(&p)) {
    for (int i = 0; i < pts.rows(); ++i)
      d[i] = c->radius - seg_distance(pts.row(i), c->p0, c->p1);
  } else {
    auto h = convex_hull(std::get<HullPart>(p).vertices);
    for (int i = 0; i < pts.rows(); ++i) {
      d[i] = INFINITY;
      for (int j = 0; j < h.normals.rows(); ++j)
        d[i] = std::min(d[i], h.offsets[j] - pts.row(i).dot(h.normals.row(j)));
    }
  }
  return d;
}
Points union_surface_samples(const std::vector<Part> &parts, int n,
                             umr::Pcg64 &rng, double eps, int min_per_part) {
  std::vector<double> areas;
  double total = 0;
  for (auto &p : parts) {
    areas.push_back(part_area(p));
    total += areas.back();
  }
  require(total > 0, "parts have zero surface area");
  std::vector<Points> all;
  for (size_t k = 0; k < parts.size(); ++k) {
    int count =
        std::max(min_per_part, int(std::nearbyint(n * areas[k] / total)));
    Points p = part_surface_samples(parts[k], count, rng);
    for (size_t j = 0; j < parts.size() && p.rows(); ++j)
      if (j != k) {
        auto d = part_depth(p, parts[j]);
        std::vector<int> keep;
        for (int i = 0; i < p.rows(); ++i)
          if (d[i] <= eps)
            keep.push_back(i);
        p = select(p, keep);
      }
    all.push_back(p);
  }
  return concatenate(all);
}
Eigen::VectorXd coverage_gap(const Points &p, const Points &c,
                             const Eigen::VectorXd &r) {
  require(c.rows() == r.size(), "sphere centers/radii mismatch");
  Eigen::VectorXd out = Eigen::VectorXd::Constant(p.rows(), INFINITY);
  for (int i = 0; i < p.rows(); ++i)
    for (int j = 0; j < c.rows(); ++j)
      out[i] = std::min(out[i], (p.row(i) - c.row(j)).norm() - r[j]);
  return out;
}
Json coverage_stats(const Eigen::VectorXd &gap) {
  if (!gap.size())
    return {{"n_points", 0}};
  std::vector<double> under;
  std::array<int, 4> counts{};
  for (double g : gap) {
    g *= 1000;
    under.push_back(std::max(g, 0.));
    for (int j = 0; j < 4; ++j)
      if (g <= std::array<double, 4>{0, 1, 2, 5}[j])
        ++counts[j];
  }
  std::sort(under.begin(), under.end());
  auto pct = [&](double p) {
    double x = (under.size() - 1) * p;
    size_t k = size_t(x);
    return under[k] +
           (under[std::min(k + 1, under.size() - 1)] - under[k]) * (x - k);
  };
  return {{"n_points", gap.size()},
          {"frac_covered", double(counts[0]) / gap.size()},
          {"frac_within_1mm", double(counts[1]) / gap.size()},
          {"frac_within_2mm", double(counts[2]) / gap.size()},
          {"frac_within_5mm", double(counts[3]) / gap.size()},
          {"under_p50_mm", pct(.5)},
          {"under_p99_mm", pct(.99)},
          {"under_max_mm", under.back()}};
}
LinkSpheres fit_link(const std::vector<Part> &parts, const FitSettings &s) {
  require(!parts.empty(), "no collision parts");
  require(std::isfinite(s.grid) && std::isfinite(s.inflate) &&
              std::isfinite(s.tol) && std::isfinite(s.min_radius) &&
              std::isfinite(s.capsule_spacing) && s.grid > 0 &&
              s.inflate >= 0 && s.tol >= 0 && s.target_frac > 0 &&
              s.target_frac <= 1 && s.max_spheres > 0 && s.n_targets > 0 &&
              s.n_check > 0 && s.capsule_spacing > 0,
          "invalid sphere fit settings");
  std::vector<Vec3> centers;
  std::vector<double> radii;
  std::vector<std::string> kinds;
  std::vector<Points> hulls;
  double reach = 0;
  int ns = 0, nc = 0;
  for (auto &p : parts) {
    if (auto a = std::get_if<SpherePart>(&p)) {
      require(a->radius > 0, "sphere radius must be positive");
      centers.push_back(a->center);
      radii.push_back(a->radius);
      kinds.push_back("sphere");
      ++ns;
    } else if (auto a = std::get_if<CapsulePart>(&p)) {
      require(a->radius > 0, "capsule radius must be positive");
      double length = (a->p1 - a->p0).norm(),
             spacing = std::min(a->radius, s.capsule_spacing);
      int n =
          length > 1e-9 ? std::max(1, int(std::ceil(length / spacing)) + 1) : 1;
      double actual = n > 1 ? length / (n - 1) : 0,
             r = std::sqrt(a->radius * a->radius + (actual / 2) * (actual / 2));
      for (int i = 0; i < n; ++i) {
        double t = n > 1 ? double(i) / (n - 1) : .5;
        centers.push_back(a->p0 + t * (a->p1 - a->p0));
        radii.push_back(r);
        kinds.push_back("capsule");
      }
      reach = std::max(reach, r - a->radius);
      ++nc;
    } else
      hulls.push_back(std::get<HullPart>(p).vertices);
  }
  Json report = {
      {"parts", {{"sphere", ns}, {"capsule", nc}, {"hull", hulls.size()}}}};
  umr::Pcg64 target_rng(s.seed), check_rng(s.seed + 1000003);
  if (!hulls.empty()) {
    Points targets = union_surface_samples(parts, s.n_targets, target_rng);
    if (!centers.empty()) {
      auto gap =
          coverage_gap(targets, matrix(centers),
                       Eigen::Map<Eigen::VectorXd>(radii.data(), radii.size()));
      std::vector<int> idx;
      for (int i = 0; i < targets.rows(); ++i)
        if (gap[i] > s.tol)
          idx.push_back(i);
      targets = select(targets, idx);
    }
    report["targets"] = targets.rows();
    struct Candidate {
      Vec3 c;
      double r;
      std::vector<int> hits;
    };
    std::vector<Candidate> candidates;
    if (targets.rows())
      for (auto &v : hulls) {
        auto h = convex_hull(v);
        Vec3 lo = v.colwise().minCoeff(), hi = v.colwise().maxCoeff(),
             ext = hi - lo;
        double step = std::min(s.grid, std::max(.001, .5 * ext.minCoeff()));
        std::array<std::vector<double>, 3> axes;
        for (int j = 0; j < 3; ++j) {
          double first = lo[j] + .5 * std::fmod(hi[j] - lo[j], step);
          double actual = (first + step) - first;
          int count =
              std::max(0, int(std::ceil((hi[j] + 1e-9 - first) / step)));
          for (int i = 0; i < count; ++i)
            axes[j].push_back(first + i * actual);
          if (axes[j].empty())
            axes[j].push_back((lo[j] + hi[j]) / 2);
        }
        bool inside = false;
        auto add = [&](Vec3 c, double depth) {
          inside = true;
          Candidate a{c, depth + s.inflate, {}};
          for (int i = 0; i < targets.rows(); ++i)
            if ((targets.row(i).transpose() - c).norm() <= a.r + s.tol)
              a.hits.push_back(i);
          candidates.push_back(std::move(a));
        };
        for (double x : axes[0])
          for (double y : axes[1])
            for (double z : axes[2]) {
              Vec3 c(x, y, z);
              double depth = (h.offsets - h.normals * c).minCoeff();
              if (depth > std::max(0., s.min_radius - s.inflate))
                add(c, depth);
            }
        if (!inside) {
          Vec3 c = v.colwise().mean();
          add(c, std::max(0., (h.offsets - h.normals * c).minCoeff()));
        }
      }
    std::vector<std::vector<int>> by_target(targets.rows());
    std::vector<int> gains;
    for (size_t k = 0; k < candidates.size(); ++k) {
      gains.push_back(candidates[k].hits.size());
      for (int i : candidates[k].hits)
        by_target[i].push_back(k);
    }
    std::vector<bool> uncovered(targets.rows(), true);
    int remaining = targets.rows();
    for (int iter = 0; iter < s.max_spheres && remaining; ++iter) {
      auto it = std::max_element(gains.begin(), gains.end());
      if (it == gains.end() || *it <= 0) {
        if (iter == 0)
          throw std::runtime_error(
              "no candidate sphere reaches any surface target");
        break;
      }
      int k = it - gains.begin();
      auto &a = candidates[k];
      centers.push_back(a.c);
      radii.push_back(a.r);
      kinds.push_back("hull");
      reach = std::max(reach, s.inflate);
      for (int i : a.hits)
        if (uncovered[i]) {
          uncovered[i] = false;
          --remaining;
          for (int j : by_target[i])
            --gains[j];
        }
      // Reference uncovered is float32; NumPy keeps its mean and scalar
      // comparison in float32, including thresholds between adjacent floats.
      if (1.f - float(remaining) / float(targets.rows()) >=
          float(s.target_frac))
        break;
    }
  }
  LinkSpheres out;
  out.centers = matrix(centers);
  out.radii = Eigen::Map<Eigen::VectorXd>(radii.data(), radii.size());
  out.kinds = std::move(kinds);
  auto check = union_surface_samples(parts, s.n_check, check_rng);
  report["spheres"] = radii.size();
  report["settings"] = s.to_json();
  report["inflation_bound_mm"] = 1000 * reach;
  report["coverage"] =
      coverage_stats(coverage_gap(check, out.centers, out.radii));
  out.report = report;
  return out;
}
double spheres_overlap(const Points &a, const Eigen::VectorXd &ar,
                       const Points &b, const Eigen::VectorXd &br,
                       double margin) {
  require(a.rows() == ar.size() && b.rows() == br.size(),
          "sphere count mismatch");
  double gap = INFINITY;
  for (int i = 0; i < a.rows(); ++i)
    for (int j = 0; j < b.rows(); ++j)
      gap = std::min(gap, (a.row(i) - b.row(j)).norm() - ar[i] - br[j]);
  return gap - margin;
}
} // namespace htmr::emr::geometry
