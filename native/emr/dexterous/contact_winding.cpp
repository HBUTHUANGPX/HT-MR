#include "production_geometry.hpp"
#include "geometry_accelerators.hpp"
#include <ATen/ATen.h>
#include <ATen/TensorIndexing.h>
#include <numbers>
namespace htmr::emr {
std::vector<bool> hand_contact_winding(const HandPoints &points,
                                       const HandMesh &m) {
  if (auto hooks = certified::active_accelerators; hooks && hooks->inside)
    return hooks->inside(points, m);
  auto opt = at::TensorOptions().dtype(at::kDouble).device(at::kCPU);
  auto p = at::empty({int64_t(points.size()), 3}, opt),
       tri = at::empty({int64_t(m.faces.size()), 3, 3}, opt);
  auto *pd = p.data_ptr<double>();
  for (auto &v : points)
    for (int j = 0; j < 3; ++j)
      *pd++ = v[j];
  auto *td = tri.data_ptr<double>();
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k)
        *td++ = m.vertices[f[j]][k];
  std::vector<bool> out;
  int64_t chunk =
      std::max<int64_t>(1, (1 << 22) / std::max<size_t>(1, m.faces.size()));
  for (int64_t s = 0; s < p.size(0); s += chunk) {
    auto rel =
        tri.unsqueeze(0) -
        p.slice(0, s, std::min(s + chunk, p.size(0))).unsqueeze(1).unsqueeze(2);
    auto a = rel.select(-2, 0), b = rel.select(-2, 1), c = rel.select(-2, 2);
    auto la = at::norm(a, 2, {-1}, false), lb = at::norm(b, 2, {-1}, false),
         lc = at::norm(c, 2, {-1}, false);
    auto num = (a * at::linalg_cross(b, c, -1)).sum(-1),
         den = la * lb * lc + (a * b).sum(-1) * lc + (a * c).sum(-1) * lb +
               (b * c).sum(-1) * la;
    auto wn = 2. * at::atan2(num, den).sum(-1) / (4. * std::numbers::pi);
    auto *values = wn.data_ptr<double>();
    for (int i = 0; i < wn.numel(); ++i)
      out.push_back(values[i] > .5);
  }
  return out;
}
} // namespace htmr::emr
