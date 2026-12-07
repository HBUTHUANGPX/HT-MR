#include "emr/human/numeric.hpp"
#include "contact_sources.hpp"
#include <bit>
#include <iomanip>
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    auto raw = umr::load_cache(argv[1]);
    std::map<std::string, umr::Array> a;
    for (auto &[k, v] : raw)
      a.emplace(k, umr::contiguous_array(v));
    auto n = [&](const std::string &k, int i) {
      return detail::numeric_value(a.at(k), i);
    };
    bool exact = argc > 2;
    int T = a.at("points").shape[0], N = a.at("points").shape[1];
    std::vector<HandPoints> p(T, HandPoints(N));
    std::vector<Eigen::Matrix4d> poses(T);
    for (int t = 0; t < T; ++t) {
      for (int v = 0; v < N; ++v)
        for (int c = 0; c < 3; ++c)
          p[t][v][c] = n("points", (t * N + v) * 3 + c);
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          poses[t](i, j) = n("poses", t * 16 + i * 4 + j);
    }
    size_t bad = 0, count = 0;
    double err = 0;
    for (std::string name : {"closed", "open", "union"}) {
      HandMesh m;
      int V = a.at(name + "_vertices").shape[0],
          F = a.at(name + "_faces").shape[0];
      m.vertices.resize(V);
      m.faces.resize(F);
      for (int v = 0; v < V; ++v)
        for (int j = 0; j < 3; ++j)
          m.vertices[v][j] = n(name + "_vertices", v * 3 + j);
      for (int f = 0; f < F; ++f)
        for (int j = 0; j < 3; ++j)
          m.faces[f][j] = n(name + "_faces", f * 3 + j);
      auto got = hand_proximity_contact(p, {{m, poses}}, .0045,670411);
      size_t b = 0;
      double e = 0;
      for (int t = 0; t < T; ++t)
        for (int v = 0; v < N; ++v) {
          double x = got.signed_distance(t, v),
                 y = n(name + "_distance", t * N + v);
          bool different =
              exact ? std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y)
                    : (x != y && (!std::isfinite(x) || !std::isfinite(y) ||
                                  std::abs(x - y) > 1e-12));
          if (different && b == 0)
            std::cout << name << " first=" << t << ',' << v
                      << " got=" << std::hexfloat << x << " ref=" << y
                      << std::defaultfloat << '\n';
          b += different;
          b += got.weights(t, v) != n(name + "_weights", t * N + v);
          count += 2;
          if (std::isfinite(x) && std::isfinite(y))
            e = std::max(e, std::abs(x - y));
        }
      bad += b;
      err = std::max(err, e);
      std::cout << name << " mismatch=" << b
                << " max_abs=" << std::setprecision(17) << e
                << " fallback=" << got.solid_union_fallback << '\n';
    }
    std::cout << "source proximity values=" << count << " mismatch=" << bad
              << " max_abs=" << err << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
