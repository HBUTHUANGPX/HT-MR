#include "robot_composition.hpp"
#include "emr/human/poses.hpp"
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <fstream>
#include <iomanip>
#include <numbers>
#include <regex>
#include <set>
#include <unistd.h>
namespace htmr::emr::hoi {
namespace {
using V = umr::Value;
using Tree = boost::property_tree::ptree;
const V &need(const V &v, const std::string &k) {
  auto *p = v.find(k);
  if (!p)
    throw std::invalid_argument("HOI robot missing " + k);
  return *p;
}
std::string str(const V &v) {
  if (v.kind != V::Kind::String)
    throw std::invalid_argument("HOI robot expected string");
  return v.text;
}
double number(const V &v) {
  if (v.kind == V::Kind::Float)
    return v.real;
  if (v.kind == V::Kind::Integer)
    return std::stod(v.text);
  throw std::invalid_argument("HOI robot expected number");
}
V read_json(const std::filesystem::path &p) {
  std::ifstream in(p);
  if (!in)
    throw std::invalid_argument("HOI robot config missing: " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(in), {}));
}
Vec3 vector(const V &v) {
  if (v.items.size() != 3)
    throw std::invalid_argument("HOI robot expected three values");
  return {number(v.items[0]), number(v.items[1]), number(v.items[2])};
}
Mat3 matrix(const V &v) {
  if (v.items.size() != 3)
    throw std::invalid_argument("HOI robot matrix rows");
  Mat3 m;
  for (int i = 0; i < 3; ++i)
    m.row(i) = vector(v.items[i]);
  return m;
}
Vec3 xyz(const std::string &s) {
  std::istringstream in(s);
  Vec3 v;
  if (!(in >> v.x() >> v.y() >> v.z()) || !v.allFinite())
    throw std::invalid_argument("HOI invalid URDF vector");
  return v;
}
std::string fmt(const Vec3 &v) {
  std::ostringstream out;
  out << std::setprecision(12) << v.x() << ' ' << v.y() << ' ' << v.z();
  return out.str();
}
std::string fmt(double x) {
  std::ostringstream out;
  out << std::setprecision(12) << x;
  return out.str();
}
Mat3 multiply(const Mat3 &a, const Mat3 &b) {
  Mat3 c;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double sum = 0;
      for (int k = 0; k < 3; ++k)
        sum = std::fma(a(i, k), b(k, j), sum);
      c(i, j) = sum;
    }
  return c;
}
Vec3 multiply(const Mat3 &a, const Vec3 &b) {
  Vec3 c;
  for (int i = 0; i < 3; ++i) {
    double sum = 0;
    for (int k = 0; k < 3; ++k)
      sum = std::fma(a(i, k), b[k], sum);
    c[i] = sum;
  }
  return c;
}
Eigen::Vector4d compose(const Eigen::Vector4d &p, const Eigen::Vector4d &q) {
  return {p[3] * q[0] + q[3] * p[0] + (p[1] * q[2] - p[2] * q[1]),
          p[3] * q[1] + q[3] * p[1] + (p[2] * q[0] - p[0] * q[2]),
          p[3] * q[2] + q[3] * p[2] + (p[0] * q[1] - p[1] * q[0]),
          ((p[3] * q[3] - p[0] * q[0]) - p[1] * q[1]) - p[2] * q[2]};
}
Mat3 from_rpy(const Vec3 &v) {
  Eigen::Vector4d q = Eigen::Vector4d::Zero();
  double (*volatile sine)(double) = std::sin;
  double (*volatile cosine)(double) = std::cos;
  q[0] = sine(v[0] / 2);
  q[3] = cosine(v[0] / 2);
  for (int i = 1; i < 3; ++i) {
    Eigen::Vector4d p = Eigen::Vector4d::Zero();
    p[i] = sine(v[i] / 2);
    p[3] = cosine(v[i] / 2);
    q = compose(p, q);
  }
  const double x = q[0], y = q[1], z = q[2], w = q[3], xx = x * x, yy = y * y,
               zz = z * z, ww = w * w, xy = x * y, zw = z * w, xz = x * z,
               yw = y * w, yz = y * z, xw = x * w;
  Mat3 r;
  r << xx - yy - zz + ww, 2 * (xy - zw), 2 * (xz + yw), 2 * (xy + zw),
      -xx + yy - zz + ww, 2 * (yz - xw), 2 * (xz - yw), 2 * (yz + xw),
      -xx - yy + zz + ww;
  return r;
}
Vec3 rpy(const Mat3 &m) {
  const auto q = scipy_orthogonal_quaternion(m);
  const double x = q[1], y = q[2], z = q[3], w = q[0];
  double a = w - y, b = x + z, c = y + w, d = z - x;
  double angle = 2 * std::atan2(std::hypot(c, d), std::hypot(a, b)),
         hs = std::atan2(b, a), hd = std::atan2(d, c);
  Vec3 out = Vec3::Zero();
  if (std::abs(angle) <= 1e-7)
    out[0] = 2 * hs;
  else if (std::abs(angle - std::numbers::pi) <= 1e-7)
    out[0] = -2 * hd;
  else {
    out[0] = hs - hd;
    out[2] = hs + hd;
  }
  out[1] = angle - std::numbers::pi / 2;
  for (int i = 0; i < 3; ++i) {
    if (out[i] < -std::numbers::pi)
      out[i] += 2 * std::numbers::pi;
    else if (out[i] > std::numbers::pi)
      out[i] -= 2 * std::numbers::pi;
  }
  return out;
}
void mirror_origin(Tree &parent, const Mat3 &M) {
  if (auto node = parent.get_child_optional("origin")) {
    auto &el = *node;
    auto p = xyz(el.get<std::string>("<xmlattr>.xyz", "0 0 0"));
    auto r = from_rpy(xyz(el.get<std::string>("<xmlattr>.rpy", "0 0 0")));
    el.put("<xmlattr>.xyz", fmt(multiply(M, p)));
    el.put("<xmlattr>.rpy", fmt(rpy(multiply(multiply(M, r), M))));
  }
}
void mirror_inertial(Tree &link, const Mat3 &M) {
  if (auto node = link.get_child_optional("inertial")) {
    auto &inert = *node;
    mirror_origin(inert, M);
    if (auto it = inert.get_child_optional("inertia")) {
      auto &t = *it;
      Mat3 a;
      auto n = [&](const char *k) {
        return t.get<double>(std::string("<xmlattr>.") + k, 0);
      };
      a << n("ixx"), n("ixy"), n("ixz"), n("ixy"), n("iyy"), n("iyz"), n("ixz"),
          n("iyz"), n("izz");
      a = multiply(multiply(M, a), M);
      const char *names[] = {"ixx", "ixy", "ixz", "iyy", "iyz", "izz"};
      const int rows[] = {0, 0, 0, 1, 1, 2}, cols[] = {0, 1, 2, 1, 2, 2};
      for (int k = 0; k < 6; ++k)
        t.put(std::string("<xmlattr>.") + names[k], fmt(a(rows[k], cols[k])));
    }
  }
}
std::string mirror_link(const std::string &s) {
  if (s.starts_with("right_"))
    return "left_" + s.substr(6);
  if (s.starts_with("left_"))
    return "right_" + s.substr(5);
  return s;
}
} // namespace
CombinedHoiRobot compose_hoi_robot(const std::filesystem::path &input,
                                   const std::filesystem::path &configs,
                                   const std::filesystem::path &assets) {
  auto raw = read_json(input);
  if (str(need(raw, "kind")) != "humanoid_with_hands")
    throw std::invalid_argument("not an HOI humanoid config");
  CombinedHoiRobot out;
  out.name = str(need(raw, "name"));
  out.body_name = str(need(raw, "body"));
  out.hand_name = str(need(raw, "hand"));
  auto body = read_json(configs / "robots" / (out.body_name + ".json")),
       hand = read_json(configs / "robots" / (out.hand_name + ".json"));
  auto mount = need(raw, "hand_mount");
  out.mounts[0] = Pose::Identity();
  out.mounts[0].topLeftCorner<3, 3>() = matrix(need(mount, "rotation"));
  out.mounts[0].topRightCorner<3, 1>() = vector(need(mount, "translation"));
  out.mount_parents[0] = str(need(mount, "parent_link"));
  out.mount_parents[1] = mirror_link(out.mount_parents[0]);
  const auto *mirror = raw.find("mirror");
  Mat3 W = Mat3::Identity();
  std::string axis = "y";
  if (mirror)
    if (auto *a = mirror->find("body_axis"))
      axis = str(*a);
  int ax = axis == "x" ? 0 : axis == "y" ? 1 : axis == "z" ? 2 : -1;
  if (ax < 0)
    throw std::invalid_argument("HOI body mirror axis");
  W(ax, ax) = -1;
  out.hand_mirror = Mat3::Identity();
  if (mirror && mirror->find("hand_local"))
    out.hand_mirror = vector(*mirror->find("hand_local")).asDiagonal();
  else if (out.hand_name == "sharpa_wave")
    out.hand_mirror(1, 1) = -1;
  else if (out.hand_name == "unitree_dex5")
    out.hand_mirror(2, 2) = -1;
  else
    throw std::invalid_argument("HOI unknown hand mirror default");
  auto &M = out.hand_mirror;
  for (int i = 0; i < 3; ++i)
    if (std::abs(M(i, i)) != 1)
      throw std::invalid_argument("HOI mirror must be a coordinate reflection");
  out.mounts[1] = Pose::Identity();
  out.mounts[1].topLeftCorner<3, 3>() =
      multiply(multiply(W, Mat3(out.mounts[0].topLeftCorner<3, 3>())), M);
  out.mounts[1].topRightCorner<3, 1>() =
      multiply(W, Vec3(out.mounts[0].topRightCorner<3, 1>()));
  std::vector<std::pair<std::regex, std::string>> rules;
  if (mirror && mirror->find("rename")) {
    for (auto &r : mirror->find("rename")->items) {
      if (r.items.size() != 2)
        throw std::invalid_argument("HOI rename pair");
      rules.emplace_back(std::regex(str(r.items[0])), str(r.items[1]));
    }
  } else
    rules.emplace_back(std::regex("^right_"), "left_");
  auto rename = [&](const std::string &name) {
    std::string s = name;
    for (auto &[pattern, replacement] : rules)
      s = std::regex_replace(s, pattern, replacement);
    if (s == name)
      throw std::invalid_argument("HOI left rename unchanged: " + name);
    return s;
  };
  Tree bdoc, hdoc;
  read_xml((assets / str(need(body, "urdf"))).string(), bdoc);
  read_xml((assets / str(need(hand, "urdf"))).string(), hdoc);
  Tree robot;
  robot.put("<xmlattr>.name", out.name);
  std::set<std::string> drop;
  if (auto *p = raw.find("remove_body_meshes"))
    for (auto &v : p->items)
      drop.insert(str(v));
  for (auto &[tag, node] : bdoc.get_child("robot"))
    if (tag == "link" && !drop.count(node.get<std::string>("<xmlattr>.name"))) {
      auto n = node;
      n.erase("visual");
      n.erase("collision");
      robot.add_child("link", n);
    }
  for (auto &[tag, node] : bdoc.get_child("robot"))
    if (tag == "joint" &&
        !drop.count(node.get<std::string>("child.<xmlattr>.link")))
      robot.add_child("joint", node);
  auto joints = need(body, "joint_to_child");
  for (int side = 0; side < 2; ++side) {
    for (auto &[tag, node] : hdoc.get_child("robot"))
      if (tag == "link") {
        auto n = node;
        n.erase("visual");
        n.erase("collision");
        if (side) {
          n.put("<xmlattr>.name", rename(n.get<std::string>("<xmlattr>.name")));
          mirror_inertial(n, M);
        }
        robot.add_child("link", n);
      }
    Tree joint;
    joint.put("<xmlattr>.name",
              side ? "left_hand_mount_joint" : "right_hand_mount_joint");
    joint.put("<xmlattr>.type", "fixed");
    joint.put("origin.<xmlattr>.xyz",
              fmt(out.mounts[side].topRightCorner<3, 1>()));
    joint.put("origin.<xmlattr>.rpy",
              fmt(rpy(out.mounts[side].topLeftCorner<3, 3>())));
    joint.put("parent.<xmlattr>.link", out.mount_parents[side]);
    std::string palm = str(need(hand, "palm_link"));
    out.palm_links[side]=side?rename(palm):palm;
    joint.put("child.<xmlattr>.link", out.palm_links[side]);
    robot.add_child("joint", joint);
    for (auto &[tag, node] : hdoc.get_child("robot"))
      if (tag == "joint") {
        auto n = node;
        if (side) {
          n.put("<xmlattr>.name", rename(n.get<std::string>("<xmlattr>.name")));
          for (auto tag : {"parent", "child"})
            n.put(std::string(tag) + ".<xmlattr>.link",
                  rename(n.get<std::string>(std::string(tag) +
                                            ".<xmlattr>.link")));
          mirror_origin(n, M);
          if (auto axis = n.get_child_optional("axis")) {
            auto a = xyz(axis->get<std::string>("<xmlattr>.xyz"));
            axis->put("<xmlattr>.xyz", fmt(multiply(Mat3(-M), a)));
          }
          if (auto mimic = n.get_child_optional("mimic"))
            mimic->put("<xmlattr>.joint",
                       rename(mimic->get<std::string>("<xmlattr>.joint")));
        }
        if (n.get<std::string>("<xmlattr>.type") != "fixed") {
          auto name = n.get<std::string>("<xmlattr>.name");
          out.hand_joints[side].push_back(name);
          joints.set(name,
                     V::string(n.get<std::string>("child.<xmlattr>.link")));
        }
        robot.add_child("joint", n);
      }
  }
  Tree document;
  document.add_child("robot", robot);
  std::ostringstream xml;
  write_xml(
      xml, document,
      boost::property_tree::xml_writer_make_settings<std::string>(' ', 2));
  out.urdf = xml.str();
  out.humanoid = V::object();
  for (auto &[k, v] : body.entries)
    if (k != "collision_spheres" && k != "default_spheres" &&
        k != "self_collision")
      out.humanoid.set(k, v);
  out.humanoid.set("name", V::string(out.name));
  out.humanoid.set("description", raw.find("description")
                                      ? *raw.find("description")
                                      : V::string(""));
  out.humanoid.set("urdf", V{});
  out.humanoid.set("mjcf", V{});
  out.humanoid.set("joint_to_child", joints);
  if (auto *sc = raw.find("collision_spheres")) {
    out.humanoid.set("collision_spheres", *sc);
    out.humanoid.set("default_spheres", raw.find("default_spheres")
                                            ? *raw.find("default_spheres")
                                            : V{});
  }
  auto ev = body.find("evaluation") ? *body.find("evaluation") : V::object();
  if (auto *p = raw.find("evaluation"))
    for (auto &[k, v] : p->entries)
      ev.set(k, v);
  ev.set("builder", V::string("humanoid_with_hands"));
  ev.set("hoi_config", V::string(input.string()));
  ev.entries.erase(
      std::remove_if(ev.entries.begin(), ev.entries.end(),
                     [](const auto &v) { return v.first == "model"; }),
      ev.entries.end());
  out.humanoid.set("evaluation", ev);
  return out;
}
HoiRobotCache write_hoi_robot_cache(const CombinedHoiRobot &r,
                                    const std::filesystem::path &dir) {
  if (dir.empty())
    throw std::invalid_argument("explicit HOI cache directory required");
  std::filesystem::create_directories(dir);
  auto base = std::filesystem::absolute(dir);
  HoiRobotCache out{base / (r.name + ".native.urdf"),
                    base / (r.name + ".native.json")};
  auto write = [](const std::filesystem::path &p, const std::string &s) {
    auto tmp = p;
    tmp += "." + std::to_string(getpid()) + ".tmp";
    {
      std::ofstream f(tmp);
      if (!f)
        throw std::runtime_error("cannot write HOI robot cache");
      f << s;
      if (!f)
        throw std::runtime_error("HOI robot cache write failed");
    }
    std::filesystem::rename(tmp, p);
  };
  write(out.urdf, r.urdf);
  auto config = r.humanoid;
  config.set("urdf", V::string(out.urdf.string()));
  write(out.config, config.json());
  return out;
}
} // namespace htmr::emr::hoi
