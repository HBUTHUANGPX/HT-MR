#include "umr/viser_camera.hpp"
#include <algorithm>
#include <cmath>
namespace umr {
namespace {
bool close(ViserPoint a, ViserPoint b) {
  for (int i = 0; i < 3; ++i)
    if (!(a[i] == b[i] ||
          (std::isfinite(b[i]) &&
           std::abs(a[i] - b[i]) <= 1e-8 + 1e-5 * std::abs(b[i]))))
      return false;
  return true;
}
Value vector(ViserPoint a) {
  auto v = Value::array();
  for (auto x : a)
    v.items.push_back(Value::floating(x));
  return v;
}
} // namespace
ViserPoint viser_camera_position(ViserPoint lookat, double distance,
                                 double azimuth, double elevation) {
  constexpr double degree = 0.017453292519943295;
  azimuth *= degree;
  elevation *= degree;
  ViserPoint offset{std::cos(elevation) * std::cos(azimuth),
                    std::cos(elevation) * std::sin(azimuth),
                    -std::sin(elevation)};
  for (int i = 0; i < 3; ++i)
    lookat[i] += distance * offset[i];
  return lookat;
}
void ViserCameraState::reset_nonroot() {
  if (!client_position || !client_lookat || !client_up)
    return;
  auto set = [&](std::optional<ViserPoint> &current, ViserPoint wanted,
                 const char *type, const char *field) {
    if (close(*current, wanted))
      return;
    auto message = Value::object();
    message.set("type", Value::string(type));
    message.set(field, vector(wanted));
    message.set("initial", Value::logical(false));
    messages.items.push_back(message);
    current = wanted;
  };
  set(client_position, initial_position, "SetCameraPositionMessage",
      "position");
  set(client_lookat, initial_lookat, "SetCameraLookAtMessage", "look_at");
  set(client_up, {0, 0, 1}, "SetCameraUpDirectionMessage", "position");
}
void ViserCameraState::toggle_follow() {
  bool enabled = !follow;
  if (enabled) {
    if (mode == "root") {
      if (client_lookat)
        anchor = *client_lookat;
    } else {
      anchor = initial_lookat;
      reset_nonroot();
    }
  }
  follow = enabled;
}
ViserPoint ViserCameraState::draw(std::optional<ViserPoint> goal, bool reset) {
  if (follow && goal) {
    double s = std::clamp(smooth, 0., .999);
    if (reset || s <= 0)
      target = *goal;
    else
      for (int i = 0; i < 3; ++i)
        target[i] = s * target[i] + (1. - s) * (*goal)[i];
    if (mode == "root") {
      if (client_lookat)
        anchor = *client_lookat;
    } else {
      reset_nonroot();
      anchor = initial_lookat;
    }
    for (int i = 0; i < 3; ++i)
      offset[i] = anchor[i] - target[i];
  }
  ViserPoint out;
  for (int i = 0; i < 3; ++i) {
    volatile float stored = offset[i];
    out[i] = stored;
  }
  return out;
}
} // namespace umr
