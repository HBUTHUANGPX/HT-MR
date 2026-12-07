#include "noisy.hpp"
#include "emr/human/numeric.hpp"
#include "emr/human/smplx.hpp"
#include "roots.hpp"
#include "umr/random.hpp"
#include "umr/unicode.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <zlib.h>
namespace htmr::emr::data {
namespace {
std::string python_json(const nlohmann::ordered_json &j) {
  auto s = j.dump(-1, ' ', true);
  std::string out;
  bool quote = false, escape = false;
  for (char c : s) {
    out += c;
    if (quote) {
      if (escape)
        escape = false;
      else if (c == '\\')
        escape = true;
      else if (c == '"')
        quote = false;
    } else if (c == '"')
      quote = true;
    else if (c == ':' || c == ',')
      out += ' ';
  }
  return out;
}
} // namespace

int noisy_main(int argc, char **argv) {
  namespace fs = std::filesystem;
  using J = nlohmann::ordered_json;
  std::string srcarg, dstarg;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string k = argv[i], v;
      auto eq = k.find('=');
      if (eq != k.npos) {
        v = k.substr(eq + 1);
        k.resize(eq);
      } else if (k == "--help" || k == "-h") {
        std::cout << "Noise-augmented SMPL-X clips: --src DIR --dst DIR "
                     "(relative to EMR data root)\n";
        return 0;
      } else {
        if (i + 1 == argc || std::string(argv[i + 1]).starts_with("-"))
          throw std::invalid_argument("missing value for " + k);
        v = argv[++i];
      }
      if (k == "--src")
        srcarg = v;
      else if (k == "--dst")
        dstarg = v;
      else
        throw std::invalid_argument("unknown option " + k);
    }
    if (srcarg.empty() || dstarg.empty())
      throw std::invalid_argument("--src and --dst required");
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
  try {
    auto roots = data::roots();
    auto src = roots.data / srcarg, dst = roots.data / dstarg;
    fs::create_directories(dst);
    std::vector<fs::path> files;
    if (fs::is_directory(src))
      for (auto &p : fs::directory_iterator(src))
        if (p.path().extension() == ".npz")
          files.push_back(p.path());
    std::sort(files.begin(), files.end());
    J summary = J::object();
    auto model = roots.body_models;
    if (auto e = std::getenv("EMR_BODY_MODELS_DIR"))
      model = fs::path(e).is_absolute() ? fs::path(e) : roots.repository / e;
    for (auto &f : files) {
      auto motion = smplx_motion(
          read_smplx_npz(f, {}, roots.data, roots.repository), model);
      size_t T = motion.num_frames();
      auto clip = f.stem().string();
      auto crc =
          crc32(0, reinterpret_cast<const Bytef *>(clip.data()), clip.size());
      umr::Pcg64 rng(crc);
      auto uniform = [&](double lo, double hi) {
        return lo + (hi - lo) * double(rng.next64() >> 11) * 0x1.0p-53;
      };
      double a = uniform(.04, .08), c = uniform(-.01, .03),
             av = uniform(0, .015), pv = uniform(4, 12),
             phv = uniform(0, 2 * M_PI);
      std::vector<double> ah(2), ph(2), phh(2);
      for (auto &v : ah)
        v = uniform(0, .02);
      for (auto &v : ph)
        v = uniform(2, 6);
      for (auto &v : phh)
        v = uniform(0, 2 * M_PI);
      std::vector<double> d(3 * T), height;
      int spine = motion.index("spine3"), pelvis = motion.index("pelvis");
      size_t N = motion.joint_names.size();
      for (size_t t = 0; t < T; ++t) {
        Eigen::Vector3d up = motion.rotations[t * N + spine].col(1),
                        fwd = motion.rotations[t * N + pelvis].col(2);
        fwd[2] = 0;
        fwd /= std::max(fwd.norm(), 1e-9);
        double dot = up.dot(fwd), pitch = (dot > 0   ? 1
                                           : dot < 0 ? -1
                                                     : 0) *
                                          std::acos(std::clamp(up[2], -1., 1.));
        double time = double(t) / motion.fps;
        d[3 * t + 2] =
            a * std::sin(pitch) + c + av * std::sin(2 * M_PI * time / pv + phv);
        height.push_back(d[3 * t + 2]);
        for (int k = 0; k < 2; ++k)
          d[3 * t + k] = ah[k] * std::sin(2 * M_PI * time / ph[k] + phh[k]);
      }
      J params = {{"pitch_gain_m", a},        {"offset_m", c},
                  {"vertical_drift_m", av},   {"vertical_period_s", pv},
                  {"horizontal_drift_m", ah}, {"horizontal_period_s", ph}};
      auto data = umr::load_cache(f);
      bool found = false;
      for (auto &[key, value] : data)
        if (key == "trans") {
          auto arr = umr::contiguous_array(value);
          if (arr.shape != std::vector<size_t>{T, 3})
            throw std::runtime_error("trans must have shape (T,3)");
          std::vector<std::byte> bytes(arr.nbytes);
          for (size_t i = 0; i < 3 * T; ++i) {
            double v = detail::numeric_value(arr, i) + d[i];
            bool big = arr.dtype[0] == '>';
            std::vector<std::byte> b(arr.itemsize);
            if (arr.dtype[1] == 'f' && arr.itemsize == 4) {
              float x = v;
              std::memcpy(b.data(), &x, 4);
            } else if (arr.dtype[1] == 'f' && arr.itemsize == 8)
              std::memcpy(b.data(), &v, 8);
            else if (arr.dtype[1] == 'f' && arr.itemsize == 2) {
              _Float16 x = static_cast<_Float16>(v);
              std::memcpy(b.data(), &x, 2);
            } else if (arr.dtype[1] == 'i') {
              if (arr.itemsize == 1) {
                int8_t x = v;
                std::memcpy(b.data(), &x, 1);
              } else if (arr.itemsize == 2) {
                int16_t x = v;
                std::memcpy(b.data(), &x, 2);
              } else if (arr.itemsize == 4) {
                int32_t x = v;
                std::memcpy(b.data(), &x, 4);
              } else if (arr.itemsize == 8) {
                int64_t x = v;
                std::memcpy(b.data(), &x, 8);
              } else
                throw std::runtime_error("unsupported trans integer dtype");
            } else if (arr.dtype[1] == 'u') {
              if (arr.itemsize == 1) {
                uint8_t x = v;
                std::memcpy(b.data(), &x, 1);
              } else if (arr.itemsize == 2) {
                uint16_t x = v;
                std::memcpy(b.data(), &x, 2);
              } else if (arr.itemsize == 4) {
                uint32_t x = v;
                std::memcpy(b.data(), &x, 4);
              } else if (arr.itemsize == 8) {
                uint64_t x = v;
                std::memcpy(b.data(), &x, 8);
              } else
                throw std::runtime_error("unsupported trans integer dtype");
            } else if (arr.dtype[1] == 'b') {
              bool x = v != 0;
              std::memcpy(b.data(), &x, 1);
            } else
              throw std::runtime_error("unsupported trans dtype");
            if (big == (std::endian::native == std::endian::little))
              std::reverse(b.begin(), b.end());
            std::copy(b.begin(), b.end(), bytes.begin() + i * arr.itemsize);
          }
          value =
              umr::make_array(arr.dtype, arr.shape, false, std::move(bytes));
          found = true;
        }
      if (!found)
        throw std::runtime_error("missing trans");
      J info = {{"tool", "make_noisy_inputs"},
                {"clean", srcarg + "/" + f.filename().string()}};
      info.update(params);
      bool noise = false;
      for (auto &[k, v] : data)
        if (k == "noise") {
          v = umr::unicode_scalar(python_json(info));
          noise = true;
        }
      if (!noise)
        data.emplace_back("noise", umr::unicode_scalar(python_json(info)));
      umr::save_result_npz(dst / f.filename(), data, false);
      std::sort(height.begin(), height.end());
      J q = J::array();
      for (double p : {.05, .5, .95}) {
        if (height.empty())
          throw std::runtime_error("empty clip");
        double at = (height.size() - 1) * p;
        size_t i = at;
        double value =
            height[i] +
            (height[std::min(i + 1, height.size() - 1)] - height[i]) * (at - i);
        q.push_back(std::nearbyint(value * 1e4) / 1e4);
      }
      params["height_bias_p5_p50_p95_m"] = q;
      summary[clip] = params;
      std::cout << clip << ' ' << params.dump() << '\n';
    }
    std::ofstream out(dst / "noise_summary.json");
    out << summary.dump(1);
    if (!out)
      throw std::runtime_error("cannot write summary");
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
