#pragma once
#include "umr/value.hpp"
#include <array>
#include <optional>
namespace umr {
using ViserPoint = std::array<double, 3>;
ViserPoint viser_camera_position(ViserPoint lookat, double distance,
                                 double azimuth, double elevation);
struct ViserCameraState {
  ViserPoint initial_lookat{}, initial_position{}, target{}, anchor{}, offset{};
  std::optional<ViserPoint> client_position, client_lookat, client_up;
  bool follow = false;
  std::string mode = "root";
  double smooth = 0;
  Value messages = Value::array();
  void reset_nonroot();
  void toggle_follow();
  ViserPoint draw(std::optional<ViserPoint> goal, bool reset);
};
} // namespace umr
