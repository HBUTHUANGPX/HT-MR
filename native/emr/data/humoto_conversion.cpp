#include "emr/dexterous/geometry_backend.hpp"
#include "emr/dexterous/numpy_profile.hpp"
#include "emr/hoi/dataset_inputs_humoto_model.hpp"
#include "emr/hoi/numpy_gaussian.hpp"
#include "emr/hoi/numpy_math.hpp"
#include "emr/hoi/object_motion.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include "humoto.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <map>
#include <numeric>
#if defined(HTMR_HUMOTO_SVML)
#include <immintrin.h>
extern "C" __m512d htmr_dataset_humoto_atan28_ha(__m512d, __m512d);
#endif
extern "C" void scipy_dgesdd_64_(const char *, const int64_t *, const int64_t *,
                                 double *, const int64_t *, double *, double *,
                                 const int64_t *, double *, const int64_t *,
                                 double *, const int64_t *, int64_t *,
                                 int64_t *);
extern "C" void scipy_cblas_dgemm64_(int, int, int, int64_t, int64_t, int64_t,
                                     double, const double *, int64_t,
                                     const double *, int64_t, double, double *,
                                     int64_t);
namespace htmr::emr::data::humoto_detail {
using namespace htmr::emr::hoi;
namespace {
using at::indexing::Slice;
using Map = std::map<std::string, Vec3>;
const std::vector<std::string> fingers{"index", "middle", "pinky", "ring",
                                       "thumb"};
const std::vector<std::string> mixfinger{"Index", "Middle", "Pinky", "Ring",
                                         "Thumb"};
const std::vector<std::string> body_names{"pelvis",
                                          "left_hip",
                                          "right_hip",
                                          "spine1",
                                          "left_knee",
                                          "right_knee",
                                          "spine2",
                                          "left_ankle",
                                          "right_ankle",
                                          "spine3",
                                          "left_foot",
                                          "right_foot",
                                          "neck",
                                          "left_collar",
                                          "right_collar",
                                          "head",
                                          "left_shoulder",
                                          "right_shoulder",
                                          "left_elbow",
                                          "right_elbow",
                                          "left_wrist",
                                          "right_wrist",
                                          "jaw",
                                          "left_eye_smplhf",
                                          "right_eye_smplhf"};
const std::vector<std::string> body_sources{
    "Hips",      "LeftUpLeg",    "RightUpLeg",    "Spine",
    "LeftLeg",   "RightLeg",     "Spine1",        "LeftFoot",
    "RightFoot", "Spine2",       "LeftToeBase",   "RightToeBase",
    "Neck",      "LeftShoulder", "RightShoulder", "Head",
    "LeftArm",   "RightArm",     "LeftForeArm",   "RightForeArm",
    "LeftHand",  "RightHand",    "Head",          "Head",
    "Head"};
Mat3 C() {
  Mat3 c;
  c << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  return c;
}
Mat3 mm(const Mat3 &a, const Mat3 &b) { return hand_numpy::matmul3(a, b); }
Vec3 mv(const Mat3 &a, const Vec3 &b) {
  Pose p = Pose::Identity();
  p.block<3, 3>(0, 0) = a;
  return geometry_backend::rotate(p, b, false);
}
Vec3 ev(const Mat3 &a, const Vec3 &b) {
  Vec3 v;
  for (int i = 0; i < 3; ++i)
    v[i] = (a(i, 0) * b[0] + a(i, 1) * b[1]) + a(i, 2) * b[2];
  return v;
}
// NumPy contiguous einsum("tij,tj->ti") pairs lanes 0/2 before lane 1.
Vec3 einsum_matrix_vector(const Mat3 &a, const Vec3 &b) {
  Vec3 v;
  for (int i = 0; i < 3; ++i)
    v[i] = (a(i, 0) * b[0] + a(i, 2) * b[2]) + a(i, 1) * b[1];
  return v;
}
double norm(const Vec3 &v) { return std::sqrt(geometry_backend::dot3(v, v)); }
Vec3 vec(const at::Tensor &t) {
  auto x = t.contiguous();
  return Eigen::Map<const Vec3>(x.data_ptr<double>());
}
at::Tensor tensor(std::span<const double> a) {
  return at::from_blob(const_cast<double *>(a.data()), {int64_t(a.size())},
                       at::kDouble)
      .clone();
}
#if defined(HTMR_HUMOTO_SVML)
__attribute__((target("avx512f"))) double atan2_vector(double y, double x) {
  alignas(64) double a[8]{}, b[8]{};
  a[0] = y;
  b[0] = x;
  _mm512_store_pd(
      a, htmr_dataset_humoto_atan28_ha(_mm512_load_pd(a), _mm512_load_pd(b)));
  return a[0];
}
#endif
double numpy_atan2(double y, double x) {
#if defined(HTMR_HUMOTO_SVML)
  if (__builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
      __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512vl"))
    return atan2_vector(y, x);
#endif
  return std::atan2(y, x);
}
Mat3 min_rotation(Vec3 a, Vec3 b) {
  a /= norm(a);
  b /= norm(b);
  Vec3 v = a.cross(b);
  double n = norm(v);
  if (n < 1e-12)
    return Mat3::Identity();
  return rotation_vector_matrix((v / n) *
                                numpy_atan2(n, geometry_backend::dot3(a, b)));
}
Mat3 kabsch(const Points &a, const Points &b) {
  Matrix A(a.size(), 3), B(b.size(), 3);
  for (size_t i = 0; i < a.size(); ++i) {
    A.row(i) = a[i];
    B.row(i) = b[i];
  }
  // Preserve NumPy A.T's transposed view: packing the transpose changes
  // OpenBLAS's reduction order for this tall (20-by-3) Kabsch input.
  Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> ar = A, br = B;
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> hr;
  scipy_cblas_dgemm64_(101, 112, 111, 3, 3, ar.rows(), 1., ar.data(), 3,
                       br.data(), 3, 0., hr.data(), 3);
  Mat3 H = hr, U, Vt;
  int64_t n = 3, info = 0, lwork = -1, iw[24];
  double sv[3], query;
  const char job = 'A';
  scipy_dgesdd_64_(&job, &n, &n, H.data(), &n, sv, U.data(), &n, Vt.data(), &n,
                   &query, &lwork, iw, &info);
  if (info || !std::isfinite(query) || query < 1)
    throw std::runtime_error("HUMOTO SVD workspace");
  lwork = int64_t(query);
  std::vector<double> work(lwork);
  scipy_dgesdd_64_(&job, &n, &n, H.data(), &n, sv, U.data(), &n, Vt.data(), &n,
                   work.data(), &lwork, iw, &info);
  if (info)
    throw std::runtime_error("HUMOTO SVD failed");
  Mat3 d = Mat3::Identity();
  d(2, 2) = mm(Vt.transpose(), U.transpose()).determinant() < 0 ? -1 : 1;
  return mm(mm(Vt.transpose(), d), U.transpose());
}
Mat3 offset(Points a, Points b) {
  if (a.size() == 1)
    return min_rotation(a[0], b[0]);
  for (auto &v : a)
    v /= norm(v);
  for (auto &v : b)
    v /= norm(v);
  return kabsch(a, b);
}
Vec3 rotvec(const Mat3 &r) {
  auto wxyz = scipy_orthogonal_quaternion(r);
  Eigen::Vector4d q(wxyz[1], wxyz[2], wxyz[3], wxyz[0]);
  if (q[3] < 0 ||
      (q[3] == 0 &&
       (q[0] < 0 || (q[0] == 0 && (q[1] < 0 || (q[1] == 0 && q[2] < 0))))))
    q = -q;
  double n = detail::scipy_norm3(q[0], q[1], q[2]),
         angle = 2 * std::atan2(n, q[3]);
  double scale = angle <= 1e-3 ? 2 + angle * angle / 12 +
                                     7 * angle * angle * angle * angle / 2880
                               : angle / std::sin(angle / 2);
  return scale * q.head<3>();
}
std::vector<std::string> names(bool body) {
  auto n = body ? body_names : std::vector<std::string>{"wrist"};
  for (auto side : body ? std::vector<std::string>{"left_", "right_"}
                        : std::vector<std::string>{""})
    for (auto &f : fingers)
      for (int k = 1; k <= 3; ++k)
        n.push_back(side + f + std::to_string(k));
  return n;
}
std::vector<std::string> sources(bool body, bool left = false) {
  auto n = body ? body_sources
                : std::vector<std::string>{left ? "LeftHand" : "RightHand"};
  for (auto side : body ? std::vector<std::string>{"Left", "Right"}
                        : std::vector<std::string>{left ? "Left" : "Right"})
    for (auto &f : mixfinger)
      for (int k = 1; k <= 3; ++k)
        n.push_back(side + "Hand" + f + std::to_string(k));
  return n;
}
int index(const DatasetMixamoClip &c, const std::string &n) {
  auto it = std::find(c.joint_names.begin(), c.joint_names.end(), n);
  if (it == c.joint_names.end())
    throw std::invalid_argument("HUMOTO missing Mixamo joint " + n);
  return it - c.joint_names.begin();
}
Map rest_points(const DatasetHumotoModel &m, const at::Tensor &beta) {
  auto [v, j] = m.forward(beta, at::zeros({1, m.joint_count(), 3}, at::kDouble),
                          at::zeros({1, 3}, at::kDouble));
  auto ns = names(m.joint_count() == 55);
  Map p;
  for (size_t i = 0; i < ns.size(); ++i)
    p[ns[i]] = vec(j[0][i]);
  if (m.joint_count() == 55) {
    const int tips[2][5] = {{4933, 5058, 5286, 5169, 5361},
                            {7669, 7794, 8022, 7905, 8079}};
    for (int s = 0; s < 2; ++s)
      for (int f = 0; f < 5; ++f)
        p[(s ? "right_" : "left_") + fingers[f] + "_tip"] =
            vec(v[0][tips[s][f]]);
  } else {
    const int tips[] = {320, 443, 671, 554, 744};
    for (int f = 0; f < 5; ++f)
      p[fingers[f] + "_tip"] = vec(v[0][tips[f]]);
  }
  return p;
}
using Rotations = std::vector<std::vector<Mat3>>;
at::Tensor local_angles(const Rotations &r, const std::vector<int> &parents) {
  auto aa =
      at::empty({int64_t(r.size()), int64_t(parents.size()), 3}, at::kDouble);
  auto *p = aa.data_ptr<double>();
  for (size_t t = 0; t < r.size(); ++t)
    for (size_t j = 0; j < parents.size(); ++j) {
      Vec3 v = rotvec(
          parents[j] < 0 ? r[t][j] : mm(r[t][parents[j]].transpose(), r[t][j]));
      for (int d = 0; d < 3; ++d)
        p[(t * parents.size() + j) * 3 + d] = v[d];
    }
  return aa;
}
Rotations transfer(const DatasetMixamoClip &clip,
                   const std::vector<std::string> &src,
                   const std::vector<Mat3> &off,
                   const Mat3 &base = Mat3::Identity()) {
  Rotations out(clip.times.size(), std::vector<Mat3>(src.size()));
  for (size_t j = 0; j < src.size(); ++j) {
    int k = index(clip, src[j]);
    for (size_t t = 0; t < out.size(); ++t) {
      Mat3 d = mm(clip.joint_global[t][k].block<3, 3>(0, 0),
                  clip.joint_bind[k].block<3, 3>(0, 0).transpose());
      out[t][j] = mm(mm(mm(C(), d), off[j]), base);
    }
  }
  return out;
}
std::pair<at::Tensor, at::Tensor> body_forward(const DatasetHumotoModel &m,
                                               const at::Tensor &beta,
                                               const at::Tensor &pose,
                                               const at::Tensor &tr) {
  std::vector<at::Tensor> js, lows;
  for (int64_t s = 0; s < pose.size(0); s += 256) {
    int64_t n = std::min<int64_t>(256, pose.size(0) - s);
    auto p = at::zeros({256, 55, 3}, at::kDouble),
         t = at::zeros({256, 3}, at::kDouble);
    p.slice(0, 0, n).copy_(pose.slice(0, s, s + n));
    t.slice(0, 0, n).copy_(tr.slice(0, s, s + n));
    auto [v, j] = m.forward(beta, p, t);
    js.push_back(j.slice(0, 0, n));
    lows.push_back(std::get<0>(v.slice(0, 0, n).select(2, 2).min(1)));
  }
  return {at::cat(js), at::cat(lows)};
}
double median(std::vector<double> x) {
  std::sort(x.begin(), x.end());
  if (x.empty())
    throw std::invalid_argument("HUMOTO empty median");
  size_t n = x.size();
  return n % 2 ? x[n / 2] : (x[n / 2 - 1] + x[n / 2]) / 2;
}
std::filesystem::path mano_path(const std::filesystem::path &root, bool left) {
  auto dir = std::filesystem::is_directory(root) ? root : root.parent_path();
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto p =
          dir / sub / (std::string(left ? "MANO_LEFT" : "MANO_RIGHT") + ext);
      if (std::filesystem::is_regular_file(p))
        return p;
    }
  if (std::filesystem::is_directory(dir))
    for (auto &entry : std::filesystem::recursive_directory_iterator(dir))
      if (entry.is_regular_file() &&
          entry.path().filename() ==
              (left ? "MANO_LEFT.pkl" : "MANO_RIGHT.pkl"))
        return entry.path();
  throw std::invalid_argument("HUMOTO MANO model absent");
}
} // namespace
Conversion convert(const std::filesystem::path &root,
                   const std::string &sequence, const HumotoInputOptions &o,
                   const Conversion *character) {
  Conversion result;
  auto &out = result.value;
  out.raw = read_humoto_raw(root, sequence, o.fps);
  auto &clip = out.raw;
  const int64_t T = clip.times.size();
  DatasetHumotoModel body(o.body_models / "smplx/SMPLX_NEUTRAL.npz", true),
      right(mano_path(o.mano_models, false), false),
      left(mano_path(o.mano_models, true), false);
  Map bind;
  for (size_t i = 0; i < clip.joint_names.size(); ++i)
    bind[clip.joint_names[i]] = clip.joint_bind[i].block<3, 1>(0, 3);
  auto bn = names(true), bs = sources(true), hn = names(false);
  int body_node = -1;
  DatasetGlbMesh mesh;
  for (size_t i = 0; i < clip.scene->nodes().size(); ++i) {
    auto &n = clip.scene->nodes()[i];
    if (n.mesh >= 0 && n.skin >= 0) {
      auto m = clip.scene->mesh(n.mesh);
      if (m.mesh.vertices.size() > 5000) {
        body_node = int(i);
        mesh = std::move(m);
        break;
      }
    }
  }
  if (body_node < 0)
    throw std::invalid_argument(
        "HUMOTO no original character mesh (>5000 vertices)");
  double lo = INFINITY, hi = -INFINITY;
  for (auto &v : mesh.mesh.vertices) {
    lo = std::min(lo, v.y());
    hi = std::max(hi, v.y());
  }
  const int limbs[][2] = {{1, 4},   {2, 5},   {4, 7},   {5, 8}, {16, 18},
                          {17, 19}, {18, 20}, {19, 21}, {0, 12}};
  std::vector<double> target;
  for (auto &p : limbs)
    target.push_back(norm(bind.at(bs[p[0]]) - bind.at(bs[p[1]])));
  target.push_back(hi - lo);
  // Fitting requires autograd. No global or local thread changes are made.
  out.betas = character ? character->value.betas : body.fit(tensor(target));
  auto body_target = target;
  target.clear();
  for (int f = 0; f < 5; ++f) {
    std::string a = "RightHand";
    for (int k = 1; k <= 4; ++k) {
      std::string b = "RightHand" + mixfinger[f] + std::to_string(k);
      target.push_back(norm(bind.at(a) - bind.at(b)));
      a = b;
    }
  }
  out.mano_betas =
      character ? character->value.mano_betas : right.fit(tensor(target));
  auto hand_target = target;
  at::NoGradGuard guard;
  auto rest = rest_points(body, out.betas);
  std::vector<Mat3> offsets(55, Mat3::Identity());
  const int bones[][2] = {{1, 4},  {2, 5},   {4, 7},   {5, 8},   {7, 10},
                          {8, 11}, {16, 18}, {17, 19}, {18, 20}, {19, 21}};
  for (auto &p : bones)
    offsets[p[0]] = offset({rest.at(bn[p[1]]) - rest.at(bn[p[0]])},
                           {bind.at(bs[p[1]]) - bind.at(bs[p[0]])});
  for (int s = 0; s < 2; ++s) {
    int wrist = 20 + s, start = 25 + 15 * s;
    Points a, b;
    for (int f = 0; f < 5; ++f) {
      int j = start + 3 * f;
      a.push_back(rest.at(bn[j]) - rest.at(bn[wrist]));
      b.push_back(bind.at(bs[j]) - bind.at(bs[wrist]));
      for (int k = 0; k < 3; ++k) {
        std::string child =
            k < 2 ? bn[j + k + 1]
                  : (s ? "right_" : "left_") + fingers[f] + "_tip";
        std::string mix = k < 2 ? bs[j + k + 1]
                                : (s ? "Right" : "Left") + std::string("Hand") +
                                      mixfinger[f] + "4";
        offsets[j + k] = offset({rest.at(child) - rest.at(bn[j + k])},
                                {bind.at(mix) - bind.at(bs[j + k])});
      }
    }
    offsets[wrist] = offset(a, b);
  }
  if (character)
    offsets = character->offsets;
  result.offsets = offsets;
  auto R = transfer(clip, bs, offsets);
  out.poses = local_angles(R, body.parents());
  auto zeros = at::zeros({T, 3}, at::kDouble);
  auto [j0, unused] = body_forward(body, out.betas, out.poses, zeros);
  out.translation = zeros.clone();
  const int roots[] = {1, 2, 4, 5, 7, 8, 16, 17, 18, 19, 20, 21};
  for (int64_t t = 0; t < T; ++t) {
    Vec3 sum = Vec3::Zero();
    for (int j : roots)
      sum +=
          mv(C(), clip.joint_global[t][index(clip, bs[j])].block<3, 1>(0, 3)) -
          vec(j0[t][j]);
    for (int d = 0; d < 3; ++d)
      out.translation.data_ptr<double>()[t * 3 + d] = sum[d] / 12.;
  }
  auto [joints, low] =
      body_forward(body, out.betas, out.poses, out.translation);
  std::vector<size_t> feet;
  for (size_t i = 0; i < mesh.mesh.vertices.size(); ++i)
    if (mesh.mesh.vertices[i].y() < .25)
      feet.push_back(i);
  if (feet.empty())
    throw std::invalid_argument(
        "HUMOTO character has no original floor vertices");
  auto skin = dataset_skin_vertices(
      mesh, clip.scene->skin(clip.scene->nodes()[body_node].skin),
      clip.globals_all, feet);
  std::vector<double> ml, bl;
  for (int64_t t = 0; t < T; ++t) {
    double m = INFINITY;
    for (auto &v : skin[t])
      m = std::min(m, v.y());
    ml.push_back(m);
    bl.push_back(low[t].item<double>());
  }
  out.ground_offset = median(ml) - median(bl);
  out.translation.select(1, 2).add_(out.ground_offset);
  joints.select(2, 2).add_(out.ground_offset);
  std::array<std::vector<Vec3>, 2> wrists;
  for (int side = 0; side < 2; ++side) {
    auto &m = side ? left : right;
    auto rp = rest_points(m, out.mano_betas);
    auto src = sources(false, side);
    std::string prefix = side ? "Left" : "Right";
    Map srcpos;
    for (size_t j = 0; j < hn.size(); ++j)
      srcpos[hn[j]] = bind.at(src[j]);
    for (int f = 0; f < 5; ++f)
      srcpos[fingers[f] + "_tip"] =
          bind.at(prefix + "Hand" + mixfinger[f] + "4");
    Points a, b;
    for (size_t j = 1; j < hn.size(); ++j) {
      a.push_back(rp.at(hn[j]) - rp.at("wrist"));
      b.push_back(srcpos.at(hn[j]) - srcpos.at("wrist"));
    }
    for (int f = 0; f < 5; ++f) {
      a.push_back(rp.at(fingers[f] + "_tip") - rp.at("wrist"));
      b.push_back(srcpos.at(fingers[f] + "_tip") - srcpos.at("wrist"));
    }
    Mat3 Q = kabsch(a, b);
    std::vector<Mat3> off(16);
    a.clear();
    b.clear();
    for (int f = 0; f < 5; ++f) {
      std::string n = fingers[f] + "1";
      a.push_back(mv(Q, rp.at(n) - rp.at("wrist")));
      b.push_back(srcpos.at(n) - srcpos.at("wrist"));
      for (int k = 1; k <= 3; ++k) {
        auto n = fingers[f] + std::to_string(k),
             child = k < 3 ? fingers[f] + std::to_string(k + 1)
                           : fingers[f] + "_tip";
        off[1 + f * 3 + k - 1] = offset({mv(Q, rp.at(child) - rp.at(n))},
                                        {srcpos.at(child) - srcpos.at(n)});
      }
    }
    off[0] = offset(a, b);
    out.hand_poses[side] =
        local_angles(transfer(clip, src, off, Q), m.parents());
    auto [v, j] =
        m.forward(out.mano_betas.repeat({T, 1}), out.hand_poses[side], zeros);
    out.hand_translation[side] = zeros.clone();
    out.hand_templates[side] = m.shaped_template(out.mano_betas);
    for (int64_t t = 0; t < T; ++t) {
      Vec3 sum = Vec3::Zero();
      for (int k = 0; k < 16; ++k)
        sum += mv(C(),
                  clip.joint_global[t][index(clip, src[k])].block<3, 1>(0, 3)) -
               vec(j[t][k]);
      Vec3 tr = sum / 16.;
      for (int d = 0; d < 3; ++d)
        out.hand_translation[side].data_ptr<double>()[t * 3 + d] = tr[d];
      wrists[side].push_back(vec(j[t][0]) + tr);
    }
  }
  auto before_ik_joints = joints.clone();
  Json ik = Json::object();
  if (o.arm_ik_to_mano) {
    for (int side = 0; side < 2; ++side) {
      std::string prefix = side ? "LeftHand" : "RightHand";
      std::vector<int> ids;
      for (size_t j = 0; j < clip.joint_names.size(); ++j)
        if (clip.joint_names[j].starts_with(prefix))
          ids.push_back(j);
      std::vector<unsigned char> near(T, 0);
      for (auto &obj : clip.objects)
        for (int64_t t = 0; t < T; ++t)
          for (int j : ids) {
            Vec3 p = ev(obj.poses[t].block<3, 3>(0, 0).transpose(),
                        clip.joint_global[t][j].block<3, 1>(0, 3) -
                            obj.poses[t].block<3, 1>(0, 3));
            for (auto &v : obj.mesh.vertices) {
              Vec3 d = p - v;
              if ((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] < .03 * .03) {
                near[t] = 1;
                break;
              }
            }
          }
      int pad = int(std::nearbyint(.5 * o.fps));
      Matrix weight = Matrix::Zero(T, 1);
      for (int64_t t = 0; t < T; ++t)
        if (near[t])
          for (int64_t k = std::max<int64_t>(0, t - pad);
               k <= std::min<int64_t>(T - 1, t + pad); ++k)
            weight(k, 0) = 1.;
      if (weight.maxCoeff() > 0)
        weight = numpy_gaussian_filter(weight, .5 * o.fps / 3.);
      int sh = side ? 16 : 17, el = side ? 18 : 19, wr = side ? 20 : 21;
      std::vector<double> elbow_changes, length_errors, swing_angles;
      int unreachable = 0;
      for (int64_t t = 0; t < T; ++t) {
        Vec3 S = vec(joints[t][sh]), E = vec(joints[t][el]),
             W = vec(joints[t][wr]),
             target =
                 W + std::clamp(weight(t, 0), 0., 1.) * (wrists[side][t] - W);
        Vec3 u = S - E, v = W - E;
        auto len = [](const Vec3 &v) {
          return detail::scipy_norm3(v[0], v[1], v[2]);
        };
        double a = len(E - S), b = len(W - E),
               d = std::clamp(len(target - S), std::abs(a - b) + 1e-4,
                              a + b - 1e-4);
        auto dot = [](const Vec3 &a, const Vec3 &b) {
          return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
        };
        double theta = numpy_acos(std::clamp(dot(u, v) / (a * b), -1., 1.)),
               tt = numpy_acos(
                   std::clamp((a * a + b * b - d * d) / (2 * a * b), -1., 1.));
        Vec3 nat = mv(R[t][el], Vec3(0, side ? -1. : 1., 0));
        Vec3 n = v.cross(u) / (a * b) + .3 * nat;
        n /= len(n);
        double phi = theta - tt;
        for (int iter = 0; iter < 6; ++iter) {
          Vec3 W1 =
              E + einsum_matrix_vector(rotation_vector_matrix(n * phi), v);
          double got =
              numpy_acos(std::clamp(dot(u, W1 - E) / (a * b), -1., 1.));
          phi = phi + (got - tt);
        }
        Mat3 bend = rotation_vector_matrix(n * phi);
        Vec3 W1 = E + einsum_matrix_vector(bend, v);
        Mat3 swing = min_rotation(W1 - S, target - S);
        elbow_changes.push_back(std::abs(theta - tt) * 180 / std::acos(-1.));
        length_errors.push_back(1000 * std::abs(len(W1 - S) - d));
        swing_angles.push_back(rotvec(swing).norm() * 180 / std::acos(-1.));
        unreachable += len(target - S) > a + b - 1e-4;
        R[t][sh] = mm(swing, R[t][sh]);
        R[t][el] = mm(mm(swing, bend), R[t][el]);
      }
      auto pct = [](std::vector<double> a, double q) {
        std::sort(a.begin(), a.end());
        double i = (a.size() - 1) * q;
        size_t k = size_t(i);
        return a[k] + (a[std::min(k + 1, a.size() - 1)] - a[k]) * (i - k);
      };
      auto rnd = [](double x, int n) {
        double f = std::pow(10., n);
        return std::nearbyint(x * f) / f;
      };
      ik[side ? "left" : "right"] = {
          {"elbow_change_deg_p95", rnd(pct(elbow_changes, .95), 1)},
          {"length_err_mm_max", rnd(pct(length_errors, 1), 2)},
          {"swing_deg_p95", rnd(pct(swing_angles, .95), 1)},
          {"unreachable_frames", unreachable},
          {"weight_mean", rnd(weight.mean(), 3)},
          {"near_frames", (weight.array() >= .999).count()}};
    }
    out.poses = local_angles(R, body.parents());
  }
  auto pct = [](std::vector<double> a, double q) {
    if (a.empty())
      throw std::runtime_error("empty report percentile");
    std::sort(a.begin(), a.end());
    double i = (a.size() - 1) * q;
    size_t k = size_t(i);
    return a[k] + (a[std::min(k + 1, a.size() - 1)] - a[k]) * (i - k);
  };
  auto rnd = [](double x, int n = 1) {
    double f = std::pow(10., n);
    return std::nearbyint(x * f) / f;
  };
  auto mean = [](const std::vector<double> &a) {
    return std::accumulate(a.begin(), a.end(), 0.) / a.size();
  };
  auto append_norm = [](std::vector<double> &a, const Vec3 &v) {
    a.push_back(1000 *
                std::sqrt((v.x() * v.x() + v.y() * v.y()) + v.z() * v.z()));
  };
  auto [final_joints, final_low] =
      body_forward(body, out.betas, out.poses, out.translation);
  const int body_ids[] = {0,  1,  2,  4,  5,  7,  8,  10, 11,
                          12, 15, 16, 17, 18, 19, 20, 21};
  std::vector<double> errors, tip_errors, relative_errors, body_low, mix_low;
  Json by_joint = Json::object(), mano = Json::object();
  for (int id : body_ids) {
    std::vector<double> e;
    for (int64_t t = 0; t < T; ++t)
      append_norm(
          e, vec(final_joints[t][id]) -
                 mv(C(), clip.joint_global[t][index(clip, bs[id])].block<3, 1>(
                             0, 3)));
    by_joint[bn[id]] = rnd(mean(e));
    errors.insert(errors.end(), e.begin(), e.end());
  }
  // Report vectors must be frame-major, as NumPy stacks columns before
  // reductions.
  errors.clear();
  for (int64_t t = 0; t < T; ++t)
    for (int id : body_ids)
      append_norm(
          errors,
          vec(final_joints[t][id]) -
              mv(C(),
                 clip.joint_global[t][index(clip, bs[id])].block<3, 1>(0, 3)));
  const int body_tips[2][5] = {{4933, 5058, 5286, 5169, 5361},
                               {7669, 7794, 8022, 7905, 8079}};
  std::vector<at::Tensor> body_vertices;
  for (int64_t begin = 0; begin < T; begin += 256) {
    int64_t n = std::min<int64_t>(256, T - begin);
    auto p = at::zeros({256, 55, 3}, at::kDouble),
         tr = at::zeros({256, 3}, at::kDouble);
    p.slice(0, 0, n).copy_(out.poses.slice(0, begin, begin + n));
    tr.slice(0, 0, n).copy_(out.translation.slice(0, begin, begin + n));
    body_vertices.push_back(
        body.forward(out.betas, p, tr).first.slice(0, 0, n));
  }
  auto bv = at::cat(body_vertices);
  for (int64_t t = 0; t < T; ++t) {
    body_low.push_back(final_low[t].item<double>() * 1000);
    mix_low.push_back(ml[t] * 1000);
    for (int s = 0; s < 2; ++s)
      for (int f = 0; f < 5; ++f) {
        std::string source =
            (s ? "Right" : "Left") + std::string("Hand") + mixfinger[f] + "4";
        append_norm(
            tip_errors,
            vec(bv[t][body_tips[s][f]]) -
                mv(C(), clip.joint_global[t][index(clip, source)].block<3, 1>(
                            0, 3)));
      }
  }
  for (int64_t t = 0; t < T; ++t)
    for (int s = 0; s < 2; ++s) {
      int wrist = 20 + s;
      Vec3 w = vec(final_joints[t][wrist]),
           mw = mv(
               C(),
               clip.joint_global[t][index(clip, bs[wrist])].block<3, 1>(0, 3));
      for (int j = 25 + 15 * s; j < 40 + 15 * s; ++j)
        append_norm(
            relative_errors,
            (vec(final_joints[t][j]) - w) -
                (mv(C(), clip.joint_global[t][index(clip, bs[j])].block<3, 1>(
                             0, 3)) -
                 mw));
      for (int f = 0; f < 5; ++f) {
        auto source =
            (s ? "Right" : "Left") + std::string("Hand") + mixfinger[f] + "4";
        append_norm(
            relative_errors,
            (vec(bv[t][body_tips[s][f]]) - w) -
                (mv(C(), clip.joint_global[t][index(clip, source)].block<3, 1>(
                             0, 3)) -
                 mw));
      }
    }
  for (int side = 0; side < 2; ++side) {
    auto &model = side ? left : right;
    auto [hv, hj] =
        model.forward(out.mano_betas.repeat({T, 1}), out.hand_poses[side],
                      out.hand_translation[side]);
    auto src = sources(false, side);
    const int tips[] = {320, 443, 671, 554, 744};
    std::vector<double> je, te, we, pre, post;
    for (int64_t t = 0; t < T; ++t) {
      for (int j = 0; j < 16; ++j) {
        Vec3 e =
            vec(hj[t][j]) -
            mv(C(),
               clip.joint_global[t][index(clip, src[j])].block<3, 1>(0, 3));
        append_norm(je, e);
        if (j == 0)
          append_norm(we, e);
      }
      for (int f = 0; f < 5; ++f) {
        auto n = (side ? "Left" : "Right") + std::string("Hand") +
                 mixfinger[f] + "4";
        append_norm(
            te, vec(hv[t][tips[f]]) -
                    mv(C(),
                       clip.joint_global[t][index(clip, n)].block<3, 1>(0, 3)));
      }
      append_norm(pre,
                  wrists[side][t] - vec(before_ik_joints[t][side ? 20 : 21]));
      append_norm(post, wrists[side][t] - vec(final_joints[t][side ? 20 : 21]));
    }
    mano[side ? "left" : "right"] = {
        {"joint_err_mean_mm", rnd(mean(je))},
        {"joint_err_p95_mm", rnd(pct(je, .95))},
        {"wrist_err_mean_mm", rnd(mean(we))},
        {"tip_err_mean_mm", rnd(mean(te))},
        {"tip_err_p95_mm", rnd(pct(te, .95))},
        {"mano_vs_smplx_wrist_mean_mm_before_ik", rnd(mean(pre))},
        {"mano_vs_smplx_wrist_mean_mm", rnd(mean(post))}};
  }
  if (character) {
    result.limb_fit = character->limb_fit;
    result.mano_fit = character->mano_fit;
  } else {
    auto after = body.rest_lengths(out.betas).contiguous(),
         before = body.rest_lengths(at::zeros_like(out.betas)).contiguous();
    const char *labels[] = {"left_hip-left_knee",
                            "right_hip-right_knee",
                            "left_knee-left_ankle",
                            "right_knee-right_ankle",
                            "left_shoulder-left_elbow",
                            "right_shoulder-right_elbow",
                            "left_elbow-left_wrist",
                            "right_elbow-right_wrist",
                            "pelvis-neck",
                            "stature-"};
    result.limb_fit = Json::object();
    for (int k = 0; k < 10; ++k)
      result.limb_fit[labels[k]] = {
          {"mixamo_m", rnd(body_target[k], 4)},
          {"smplx_m", rnd(after[k].item<double>(), 4)},
          {"beta0_m", rnd(before[k].item<double>(), 4)}};
    after = right.rest_lengths(out.mano_betas);
    before = right.rest_lengths(at::zeros_like(out.mano_betas));
    std::vector<double> e, e0;
    for (int k = 0; k < 20; ++k) {
      e.push_back(1000 * std::abs(after[k].item<double>() - hand_target[k]));
      e0.push_back(1000 * std::abs(before[k].item<double>() - hand_target[k]));
    }
    result.mano_fit = {
        {"bone_abs_err_mean_mm", rnd(mean(e), 2)},
        {"bone_abs_err_max_mm", rnd(pct(e, 1), 2)},
        {"bone_abs_err_beta0_mean_mm", rnd(mean(e0), 2)},
        {"wrist_to_middle_tip_mixamo_m",
         rnd(norm(bind.at("RightHandMiddle4") - bind.at("RightHand")), 4)}};
  }
  std::vector<std::string> objects;
  for (auto &o : clip.objects)
    objects.push_back(o.name);
  result.report = {
      {"clip", sequence},
      {"frames", T},
      {"fps", o.fps},
      {"duration_s", rnd(clip.times.back() - clip.times.front(), 3)},
      {"objects", objects},
      {"ground_offset_z_m", rnd(out.ground_offset, 4)},
      {"body_joint_err_mean_mm", rnd(mean(errors))},
      {"body_joint_err_p95_mm", rnd(pct(errors, .95))},
      {"body_joint_err_by_joint_mm", by_joint},
      {"smplx_fingertip_err_mean_mm", rnd(mean(tip_errors))},
      {"smplx_fingertip_err_p95_mm", rnd(pct(tip_errors, .95))},
      {"smplx_hand_err_wrist_relative_mean_mm", rnd(mean(relative_errors))},
      {"smplx_hand_err_wrist_relative_p95_mm", rnd(pct(relative_errors, .95))},
      {"lowest_vertex_mm",
       {{"smplx_p5_p50", {rnd(pct(body_low, .05)), rnd(pct(body_low, .5))}},
        {"mixamo_p5_p50", {rnd(pct(mix_low, .05)), rnd(pct(mix_low, .5))}}}},
      {"arm_ik", ik},
      {"mano", mano}};

  return result;
}
} // namespace htmr::emr::data::humoto_detail
