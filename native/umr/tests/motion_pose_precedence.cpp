#include "umr/motion.hpp"
#include <zip.h>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
namespace fs = std::filesystem;
struct Scratch {
  fs::path path;
  Scratch() {
    std::string pattern = (fs::temp_directory_path() / "umr-motion-priority-XXXXXX").string();
    std::vector<char> name(pattern.begin(), pattern.end());
    name.push_back(0);
    auto *created = mkdtemp(name.data());
    if (!created) throw std::runtime_error("mkdtemp failed");
    path = created;
  }
  ~Scratch() { std::error_code ec; fs::remove_all(path, ec); }
};
void require(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
void append_invalid_npy(const fs::path &path, const std::string &key) {
  auto archive = zipOpen64(path.c_str(), APPEND_STATUS_ADDINZIP);
  require(archive != nullptr, "cannot append test archive");
  // Valid ZIP member and CRC, deliberately invalid NPY version/header. It must
  // never be decoded when a higher-priority pose representation exists.
  const unsigned char bytes[] = {0x93,'N','U','M','P','Y',0xff,0xff,0,0};
  auto name = key + ".npy";
  int opened = zipOpenNewFileInZip(archive, name.c_str(), nullptr, nullptr, 0,
                                 nullptr, 0, nullptr, 0, 0);
  int written = opened == ZIP_OK ? zipWriteInFileInZip(archive, bytes, sizeof(bytes)) : opened;
  int closed = opened == ZIP_OK ? zipCloseFileInZip(archive) : opened;
  int finished = zipClose(archive, nullptr);
  require(opened == ZIP_OK && written == ZIP_OK && closed == ZIP_OK && finished == ZIP_OK,
          "cannot write invalid NPY fixture");
}
void expect(const fs::path &path, const at::Tensor &pose) {
  auto actual = umr::load_smpl_motion(path);
  require(actual.pose.equal(pose), "selected pose values differ");
  require(actual.translation.equal(at::zeros({pose.size(0),3},at::kFloat)), "default translation differs");
  require(actual.betas.equal(at::zeros({10},at::kFloat)), "default betas differ");
}
}
int main() {
  try {
    Scratch temp;
    auto pose = at::arange(24, at::kFloat).reshape({2,12});
    for (const auto &primary : {std::string("poses"), std::string("pose_aa")}) {
      auto path = temp.path / (primary + ".npz");
      umr::save_cache(path, {{primary, umr::tensor_array(pose)}});
      if (primary == "poses") append_invalid_npy(path, "pose_aa");
      append_invalid_npy(path, "root_orient");
      append_invalid_npy(path, "pose_body");
      expect(path, pose);
    }
    auto split = temp.path / "split.npz";
    umr::save_cache(split, {{"root_orient",umr::tensor_array(pose.slice(1,0,3))},
                           {"pose_body",umr::tensor_array(pose.slice(1,3))}});
    expect(split, pose);
    auto selected = temp.path / "bad-selected.npz";
    umr::save_cache(selected, {{"pose_aa",umr::tensor_array(pose)}});
    append_invalid_npy(selected, "poses");
    bool rejected = false;
    try { umr::load_smpl_motion(selected); } catch (const std::exception &) { rejected = true; }
    require(rejected, "invalid selected poses must not fall back to pose_aa");
    std::cout << "NPZ pose priority and lazy fallback contract passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
