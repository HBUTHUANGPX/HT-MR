#include "filter_helpers.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::dexterous;
struct Array {
  std::vector<unsigned> shape;
  std::vector<double> data;
};
unsigned u32(std::istream &f) {
  unsigned x;
  f.read(reinterpret_cast<char *>(&x), 4);
  if (!f)
    throw std::runtime_error("truncated fixture");
  return x;
}
Array read(std::istream &f) {
  Array a;
  unsigned n = u32(f), s = 1;
  for (unsigned i = 0; i < n; ++i) {
    a.shape.push_back(u32(f));
    s *= a.shape.back();
  }
  a.data.resize(s);
  f.read(reinterpret_cast<char *>(a.data.data()), s * 8);
  if (!f)
    throw std::runtime_error("truncated array");
  return a;
}
Eigen::MatrixXd matrix(const Array &a) {
  unsigned n = a.shape[0], c = a.data.size() / n;
  Eigen::MatrixXd m(n, c);
  for (unsigned i = 0; i < n; ++i)
    for (unsigned j = 0; j < c; ++j)
      m(i, j) = a.data[i * c + j];
  return m;
}
MovingFrame frame(const Array &r, const Array &p) {
  return {matrix(r), matrix(p)};
}
ContactMask mask(const Array &a) {
  ContactMask m;
  for (double x : a.data)
    m.push_back(x != 0);
  return m;
}
std::vector<double> flat(const Eigen::MatrixXd &m) {
  std::vector<double> a;
  for (int i = 0; i < m.rows(); ++i)
    for (int j = 0; j < m.cols(); ++j)
      a.push_back(m(i, j));
  return a;
}
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("fixture required");
    std::ifstream f(argv[1], std::ios::binary);
    char magic[8];
    f.read(magic, 8);
    if (!f || std::string(magic, 8) != "HTFH0001")
      throw std::runtime_error("magic");
    auto count = u32(f);
    unsigned total = 0, bad = 0;
    for (unsigned c = 0; c < count; ++c) {
      auto op = u32(f), na = u32(f), np = u32(f);
      std::vector<double> p(np);
      f.read((char *)p.data(), np * 8);
      std::vector<Array> a;
      for (unsigned i = 0; i < na; ++i)
        a.push_back(read(f));
      auto no = u32(f);
      std::vector<Array> expected;
      for (unsigned i = 0; i < no; ++i)
        expected.push_back(read(f));
      std::vector<std::vector<double>> out;
      if (op == 0) {
        auto x = blend_pose(frame(a[0], a[1]), frame(a[2], a[3]), matrix(a[4]));
        out = {flat(x.rotation), flat(x.translation)};
      }
      if (op == 1)
        out = {
            flat(contact_blend(matrix(a[0]), matrix(a[1]), mask(a[2]), p[0]))};
      if (op == 2) {
        auto ref = frame(a[2], a[3]);
        auto h = mask(a[4]);
        auto x = smooth_pose(frame(a[0], a[1]), p[0], p[1],
                             p[2] ? &ref : nullptr, &h, p[3], p[4], p[5], p[6]);
        out = {flat(x.frame.rotation),
               flat(x.frame.translation),
               {x.replaced_fraction}};
      }
      if (op == 3)
        out = {flat(follow_weight(frame(a[0], a[1]), frame(a[2], a[3]),
                                  matrix(a[4]), mask(a[5]), {p[0], p[1]},
                                  {p[2], p[3]}, p[4]))};
      if (out.size() != expected.size())
        throw std::runtime_error("output arity");
      unsigned diff = 0;
      double maxerr = 0;
      for (unsigned j = 0; j < out.size(); ++j) {
        if (out[j].size() != expected[j].data.size())
          throw std::runtime_error("shape");
        for (unsigned k = 0; k < out[j].size(); ++k) {
          ++total;
          if (std::memcmp(&out[j][k], &expected[j].data[k], 8)) {
            ++diff;
            maxerr =
                std::max(maxerr, std::abs(out[j][k] - expected[j].data[k]));
            std::cout << " mismatch@" << j << ":" << k
                      << " actual=" << std::hexfloat << out[j][k]
                      << " expected=" << expected[j].data[k]
                      << std::defaultfloat;
          }
        }
      }
      bad += diff;
      std::cout << "case " << c << " op " << op << " mismatch " << diff
                << " max " << maxerr << '\n';
    }
    if (f.peek() != EOF)
      throw std::runtime_error("trailing fixture");
    std::cout << "values " << total << " mismatch " << bad << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
