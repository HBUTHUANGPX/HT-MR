#include "production_geometry.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    std::ifstream f(argv[1]);
    bool exact = argc > 2;
    int count;
    size_t mismatch = 0, n = 0;
    double maxerr = 0;
    auto check = [&](const char* name,const std::vector<double> &got) {
      const size_t before=mismatch;
      if (!(f >> count) || count != int(got.size()))
        throw std::runtime_error("fixture size");
      for (double v : got) {
        double r;
        f >> r;
        double e = std::abs(v - r);
        maxerr = std::max(maxerr, e);
        ++n;
        if (exact ? std::bit_cast<uint64_t>(v) != std::bit_cast<uint64_t>(r)
                  : e > 1e-11 + 1e-11 * std::abs(r)) {
          if(mismatch==before)std::cerr<<name<<" first difference got="<<std::hexfloat<<v<<" expected="<<r<<std::defaultfloat<<'\n';
          ++mismatch;
        }
      }
      std::cout<<name<<" mismatch="<<mismatch-before<<'\n';
    };
    auto flat = [](const HandPoints &p) {
      std::vector<double> a;
      for (auto &v : p)
        for (int k = 0; k < 3; ++k)
          a.push_back(v[k]);
      return a;
    };
    auto s = hand_sample_surface(
        {{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{0, 1, 2}}}, 20, 0);
    check("samples",flat(s.points));
    check("normals",flat(s.normals));
    auto read = [&]() {
      f >> count;
      HandPoints p(count / 3);
      for (auto &v : p)
        for (int k = 0; k < 3; ++k)
          f >> v[k];
      return p;
    };
    HandSamples curve;
    curve.points = read();
    curve.normals = read();
    auto K = hand_shape_operators(curve);
    std::vector<double> a;
    for (auto &k : K)
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
          a.push_back(k(i, j));
    check("shape",a);
    std::cout << "original production kernels values=" << n
              << " mismatch=" << mismatch << " max_abs=" << maxerr << '\n';
    return mismatch ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
