#include "common/bvh_io.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace htmr::common {
namespace {

double numeric(const std::string& s) {
  std::size_t n = 0;
  const double v = std::stod(s, &n);
  if (n != s.size() || !std::isfinite(v)) {
    throw std::invalid_argument("non-finite or invalid BVH value: " + s);
  }
  return v;
}

char upper_ascii(char ch) {
  return static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
}

ParsedBvh parse(std::istream& in) {
  ParsedBvh b;
  std::vector<int> stack;
  bool end = false;
  bool frames = false;
  int depth = 0;
  std::vector<std::vector<double>> rows;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    std::vector<std::string> t;
    for (std::string v; s >> v;) {
      t.push_back(std::move(v));
    }
    if (t.empty()) continue;
    if (frames) {
      std::vector<double> row;
      row.reserve(t.size());
      for (const auto& v : t) {
        row.push_back(numeric(v));
      }
      rows.push_back(std::move(row));
      continue;
    }
    if (end) {
      if (t[0] == "{") {
        ++depth;
      } else if (t[0] == "}" && --depth == 0) {
        end = false;
      }
      continue;
    }
    if (t[0] == "ROOT" || t[0] == "JOINT") {
      b.names.push_back(t.at(1));
      b.parents.push_back(stack.empty() ? -1 : stack.back());
      b.offsets.emplace_back(0.0, 0.0, 0.0);
      b.channels.emplace_back();
    } else if (t[0] == "End") {
      end = true;
      depth = 0;
    } else if (t[0] == "{") {
      if (b.names.empty()) {
        throw std::invalid_argument("BVH brace before joint");
      }
      stack.push_back(static_cast<int>(b.names.size()) - 1);
    } else if (t[0] == "}") {
      if (stack.empty()) {
        throw std::invalid_argument("unbalanced BVH braces");
      }
      stack.pop_back();
    } else if (t[0] == "OFFSET") {
      if (b.names.empty()) {
        throw std::invalid_argument("BVH offset before joint");
      }
      b.offsets.back() = {numeric(t.at(1)), numeric(t.at(2)), numeric(t.at(3))};
    } else if (t[0] == "CHANNELS") {
      std::size_t used = 0;
      const int n = std::stoi(t.at(1), &used);
      if (used != t[1].size() || n < 0 || t.size() < static_cast<std::size_t>(n) + 2U) {
        throw std::invalid_argument("invalid BVH channels");
      }
      b.channels.back().assign(t.begin() + 2, t.begin() + 2 + n);
    } else if (t[0] == "Frame" && t.size() >= 3 && t[1] == "Time:") {
      b.frame_time = numeric(t[2]);
      frames = true;
    }
  }
  if (!frames) {
    throw std::invalid_argument("no 'Frame Time:' line");
  }
  std::size_t width = 0;
  for (const auto& c : b.channels) {
    width += c.size();
  }
  if (rows.empty()) {
    throw std::invalid_argument("empty BVH motion");
  }
  b.motion.resize(static_cast<Eigen::Index>(rows.size()), static_cast<Eigen::Index>(width));
  for (std::size_t i = 0; i < rows.size(); ++i) {
    if (rows[i].size() != width) {
      throw std::invalid_argument("BVH channel count mismatch");
    }
    for (std::size_t j = 0; j < width; ++j) {
      b.motion(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) = rows[i][j];
    }
  }
  return b;
}

BvhMotion fk(const ParsedBvh& b, const Eigen::Matrix3d& world, double scale, int start,
             std::optional<int> stop, int step) {
  if (step == 0) {
    throw std::invalid_argument("slice step cannot be zero");
  }
  const int n = static_cast<int>(b.motion.rows());
  auto norm = [&](int x) {
    if (x < 0) x += n;
    return std::clamp(x, step > 0 ? 0 : -1, step > 0 ? n : n - 1);
  };
  start = norm(start);
  const int last = stop ? norm(*stop) : (step > 0 ? n : -1);
  BvhMotion out;
  out.names = b.names;
  out.parents = b.parents;
  out.offsets = b.offsets;
  out.fps = std::nearbyint(100.0 / (b.frame_time * static_cast<double>(step))) / 100.0;
  for (int t = start; step > 0 ? t < last : t > last; t += step) {
    const std::size_t base = out.pos.size();
    Eigen::Index col = 0;
    for (std::size_t j = 0; j < b.names.size(); ++j) {
      Eigen::Vector3d p = b.offsets[j];
      Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
      std::vector<char> axes;
      std::vector<double> angles;
      for (const auto& c : b.channels[j]) {
        const double v = b.motion(static_cast<Eigen::Index>(t), col++);
        if (c.empty()) continue;
        const auto k = std::string_view("XYZ").find(upper_ascii(c[0]));
        if (k == std::string_view::npos) {
          throw std::invalid_argument("invalid BVH axis");
        }
        if (c.ends_with("position")) {
          p[static_cast<Eigen::Index>(k)] = v;
        } else if (c.ends_with("rotation")) {
          axes.push_back(c[0]);
          angles.push_back(v);
        }
      }
      if (axes.size() > 3U) {
        throw std::invalid_argument("more than three Euler axes");
      }
      for (std::size_t k = 0; k < axes.size(); ++k) {
        if (k > 0U && upper_ascii(axes[k]) == upper_ascii(axes[k - 1U])) {
          throw std::invalid_argument("consecutive equal Euler axes");
        }
        Eigen::Vector3d a = Eigen::Vector3d::Zero();
        const auto axis_idx = std::string_view("XYZ").find(upper_ascii(axes[k]));
        a[static_cast<Eigen::Index>(axis_idx)] = 1.0;
        q = q * Eigen::Quaterniond(Eigen::AngleAxisd(angles[k] * (std::numbers::pi / 180.0), a));
      }
      q.normalize();
      Eigen::Matrix3d r = q.toRotationMatrix();
      const int parent = b.parents[j];
      if (parent >= 0) {
        const std::size_t pidx = base + static_cast<std::size_t>(parent);
        p = out.pos[pidx] + out.rot[pidx] * p;
        r = out.rot[pidx] * r;
      }
      out.pos.push_back(p);
      out.rot.push_back(r);
    }
  }
  for (auto& p : out.pos) {
    p = scale * (world * p);
  }
  for (auto& r : out.rot) {
    r = world * r;
  }
  return out;
}

}  // namespace

std::size_t BvhMotion::index(const std::string& name) const {
  const auto i = std::find(names.begin(), names.end(), name);
  if (i == names.end()) {
    throw std::invalid_argument("BVH joint not found: " + name);
  }
  return static_cast<std::size_t>(i - names.begin());
}

std::vector<Eigen::Vector3d> BvhMotion::joint_pos(const std::string& n) const {
  std::vector<Eigen::Vector3d> v;
  const std::size_t j = index(n);
  v.reserve(num_frames());
  for (std::size_t t = 0; t < num_frames(); ++t) {
    v.push_back(pos[t * names.size() + j]);
  }
  return v;
}

std::vector<Eigen::Matrix3d> BvhMotion::joint_rot(const std::string& n) const {
  std::vector<Eigen::Matrix3d> v;
  const std::size_t j = index(n);
  v.reserve(num_frames());
  for (std::size_t t = 0; t < num_frames(); ++t) {
    v.push_back(rot[t * names.size() + j]);
  }
  return v;
}

ParsedBvh parse_bvh(const std::filesystem::path& p) {
  std::ifstream f(p);
  if (!f) {
    throw std::runtime_error("cannot open BVH: " + p.string());
  }
  return parse(f);
}

BvhMotion load_bvh(const std::filesystem::path& p, const Eigen::Matrix3d& w, double scale,
                   int start, std::optional<int> stop, int step) {
  return fk(parse_bvh(p), w, scale, start, stop, step);
}

std::pair<std::vector<std::string>, std::vector<Eigen::Vector3d>> bvh_fk(const std::string& text) {
  std::istringstream f(text);
  const ParsedBvh b = parse(f);
  const BvhMotion m = fk(b, Eigen::Matrix3d::Identity(), 1.0, 0, {}, 1);
  return {m.names, m.pos};
}

}  // namespace htmr::common
