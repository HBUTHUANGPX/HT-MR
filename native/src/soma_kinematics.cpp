#include "umr/soma_kinematics.hpp"
#include "umr/numerics.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numbers>
namespace umr {
namespace {
const Array &field(const SomaRaw &s, const char *k) {
  for (auto &[name, a] : s.arrays)
    if (name == k)
      return a;
  throw Error("KeyError", k);
}
std::array<double, 9> axis_rotation(char axis, double angle) {
  double v = angle * (std::numbers::pi / 180.);
  double x = 0, y = 0, z = 0, w = std::cos(v / 2.), s = std::sin(v / 2.);
  if (axis == 'x')
    x = s;
  else if (axis == 'y')
    y = s;
  else if (axis == 'z')
    z = s;
  else
    throw Error("ValueError", "Invalid rotation axis");
  double x2 = x * x, y2 = y * y, z2 = z * z, w2 = w * w, xy = x * y, zw = z * w,
         xz = x * z, yw = y * w, yz = y * z, xw = x * w;
  return {x2 - y2 - z2 + w2, 2 * (xy - zw),      2 * (xz + yw),
          2 * (xy + zw),     -x2 + y2 - z2 + w2, 2 * (yz - xw),
          2 * (xz - yw),     2 * (yz + xw),      -x2 - y2 + z2 + w2};
}
bool finger(const std::string &name) {
  return name != "LeftHand" && name != "RightHand" &&
         (name.starts_with("LeftHand") || name.starts_with("RightHand") ||
          name.starts_with("leftHand") || name.starts_with("rightHand"));
}
} // namespace
std::array<double, 9> soma_axis_rotation(char axis, double angle) {
  return axis_rotation(axis, angle);
}
Array soma_global_transforms(const SomaRaw &s,
                             const std::vector<int32_t> &frames,
                             bool zero_fingers) {
  auto &values = field(s, "motion_values");
  auto &parent_array = field(s, "parents");
  auto &offset_array = field(s, "offsets");
  auto &channel_array = field(s, "channel_offsets");
  auto contiguous = [](const Array &a) {
    ptrdiff_t stride = a.itemsize;
    for (size_t i = a.shape.size(); i-- > 0;) {
      if (a.strides[i] != stride)
        return false;
      stride *= a.shape[i];
    }
    return true;
  };
  if (values.dtype != "<f4" || values.shape.size() != 2 ||
      parent_array.dtype != "<i4" || parent_array.shape.size() != 1 ||
      offset_array.dtype != "<f4" ||
      offset_array.shape != std::vector<size_t>{parent_array.shape[0], 3} ||
      channel_array.dtype != "<i4" ||
      channel_array.shape != parent_array.shape || !contiguous(values) ||
      !contiguous(parent_array) || !contiguous(offset_array) ||
      !contiguous(channel_array))
    throw Error("ValueError", "Invalid SOMA BVH array layout");
  auto *channel_metadata = s.metadata.find("channels");
  auto *name_metadata = s.metadata.find("joint_names");
  if (!channel_metadata || !name_metadata ||
      channel_metadata->items.size() != parent_array.shape[0] ||
      name_metadata->items.size() != parent_array.shape[0])
    throw Error("ValueError", "SOMA BVH channel/name count mismatch");
  auto parents = reinterpret_cast<const int32_t *>(parent_array.data);
  auto offsets = reinterpret_cast<const float *>(offset_array.data);
  auto starts = reinterpret_cast<const int32_t *>(channel_array.data);
  auto data = reinterpret_cast<const float *>(values.data);
  size_t joints = parent_array.shape.at(0), width = values.shape.at(1);
  auto &channels = s.metadata.find("channels")->items;
  auto &names = s.metadata.find("joint_names")->items;
  std::vector<double> world(frames.size() * joints * 16, 0.);
  for (size_t j = 0; j < joints; ++j) {
    if (starts[j] < 0 ||
        size_t(starts[j]) + channels.at(j).items.size() > width)
      throw Error("IndexError", "BVH channel range out of bounds");
    bool haspos = false;
    for (auto &ch : channels.at(j).items) {
      auto name = ch.text;
      std::transform(name.begin(), name.end(), name.begin(),
                     [](unsigned char c) { return std::tolower(c); });
      haspos |= name.find("position") != std::string::npos;
    }
    bool zero = zero_fingers && finger(names.at(j).text);
    for (size_t fi = 0; fi < frames.size(); ++fi) {
      int64_t frame = frames[fi];
      if (frame < 0)
        frame += values.shape[0];
      if (frame < 0 || frame >= int64_t(values.shape[0]))
        throw Error("IndexError", "BVH frame index out of bounds");
      std::array<double, 3> pos =
          haspos ? std::array<double, 3>{0, 0, 0}
                 : std::array<double, 3>{offsets[j * 3], offsets[j * 3 + 1],
                                         offsets[j * 3 + 2]};
      std::array<double, 9> rot = {1, 0, 0, 0, 1, 0, 0, 0, 1};
      for (size_t k = 0; k < channels[j].items.size(); ++k) {
        auto name = channels[j].items[k].text;
        std::transform(name.begin(), name.end(), name.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        double value = data[frame * width + starts[j] + k];
        char axis = name.at(0);
        if (name.find("position") != std::string::npos) {
          int index = axis == 'x' ? 0 : axis == 'y' ? 1 : axis == 'z' ? 2 : -1;
          if (index < 0)
            throw Error("KeyError", "Invalid position axis");
          pos[index] = value * .01;
        } else if (name.find("rotation") != std::string::npos && !zero) {
          auto r = axis_rotation(axis, value);
          auto product =
              matmul({rot.data(), 3, 3, 3, 1}, {r.data(), 3, 3, 3, 1});
          std::copy(product.begin(), product.end(), rot.begin());
        }
      }
      std::array<double, 16> local{};
      local[15] = 1;
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
          local[r * 4 + c] = rot[r * 3 + c];
        local[r * 4 + 3] = pos[r];
      }
      auto target = world.data() + (fi * joints + j) * 16;
      if (parents[j] < 0)
        std::copy(local.begin(), local.end(), target);
      else {
        if (parents[j] >= int(joints))
          throw Error("IndexError", "BVH parent index out of bounds");
        auto p =
            matmul({world.data() + (fi * joints + parents[j]) * 16, 4, 4, 4, 1},
                   {local.data(), 4, 4, 4, 1});
        std::copy(p.begin(), p.end(), target);
      }
    }
  }
  std::vector<std::byte> bytes(world.size() * 8);
  std::memcpy(bytes.data(), world.data(), bytes.size());
  return make_array("<f8", {frames.size(), joints, 4, 4}, false,
                    std::move(bytes));
}
} // namespace umr
