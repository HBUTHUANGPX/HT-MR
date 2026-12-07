#include "hoi_io.hpp"
#include "hoi_reports.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <unistd.h>
using namespace htmr::emr;
using namespace htmr::emr::eval::hoi_eval;
int main() {
  auto dir = std::filesystem::temp_directory_path() /
             ("htmr-hoi-io-" + std::to_string(getpid()));
  struct Cleanup {
    std::filesystem::path p;
    ~Cleanup() { std::filesystem::remove_all(p); }
  } cleanup{dir};
  hoi::HoiResult r;
  r.robot = "unitree_g1_sharpa_wave";
  r.method = "decoupled";
  r.clip = "test";
  r.fps = 30;
  r.joint_names = {"a", "b"};
  r.q = hoi::Matrix::Zero(2, 9);
  r.q(0, 3) = r.q(1, 3) = 1;
  r.q(1, 7) = .25;
  r.frames = {2, 4};
  r.object_poses = {hoi::Pose::Identity(), hoi::Pose::Identity()};
  r.object_poses[1](0, 3) = .1;
  r.part_names = {"base", "lid"};
  r.part_poses = {r.object_poses, r.object_poses};
  r.part_poses[1][1](2, 3) = .2;
  r.table_poses = r.object_poses;
  r.meta = to_value(
      Json{{"max_frames", 2}, {"input", {{"source_frames", {0, 2, 4, 6, 8}}}}});
  auto p = hoi::save_hoi_result(dir, r);
  auto got = load_hoi_result(p);
  if (got.q != r.q || got.frames != r.frames ||
      got.part_names != r.part_names ||
      got.part_poses[1][1] != r.part_poses[1][1] ||
      from_value(got.meta) != from_value(r.meta))
    throw std::runtime_error("HOI multipart roundtrip");
  std::vector<float> vals{1, 4, 2, 5, 3, 6};
  std::vector<std::byte> data(vals.size() * sizeof(float));
  std::memcpy(data.data(), vals.data(), data.size());
  auto array = umr::make_array("<f4", {2, 3}, true, std::move(data));
  auto m = result_matrix(array);
  if (m(0, 2) != 3 || m(1, 0) != 4)
    throw std::runtime_error("Fortran float input");
  std::vector<uint16_t> half{0x3c00, 0xc000, 0x0001, 0x7c00};
  std::vector<std::byte> half_bytes(half.size() * 2);
  std::memcpy(half_bytes.data(), half.data(), half_bytes.size());
  auto hm = result_matrix(
      umr::make_array("<f2", {2, 2}, false, std::move(half_bytes)));
  if (hm(0, 0) != 1 || hm(0, 1) != -2 || hm(1, 0) != std::ldexp(1., -24) ||
      !std::isinf(hm(1, 1)))
    throw std::runtime_error("float16 conversion");
  auto info = read_json(dir / "test.json");
  info["joint_names"] = Json::array();
  write_json(dir / "test.json", info);
  bool rejected = false;
  try {
    load_hoi_result(p);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  if (!rejected)
    throw std::runtime_error("malformed joint count accepted");
  std::cout << "HOI multipart, frame provenance, dtype/layout and malformed "
               "input checks passed\n";
}
