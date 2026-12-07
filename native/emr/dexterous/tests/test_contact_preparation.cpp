#include "emr/human/numeric.hpp"
#include "contact_preparation.hpp"
#include <bit>
#include <iomanip>
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    auto data = umr::load_cache(argv[1]);
    std::map<std::string, umr::Array> a;
    for (auto &[k, v] : data)
      a.emplace(k, umr::contiguous_array(v));
    auto n = [&](const std::string &k, int i) {
      return detail::numeric_value(a.at(k), i);
    };
    bool exact = argc > 2;
    int T = a.at("activity").shape[0];
    HandActivity act(T, 18), raw_act(T, 18);
    Eigen::MatrixXd raw(T, 18);
    HandAnchors anchors(T);
    for (int t = 0; t < T; ++t)
      for (int r = 0; r < 18; ++r) {
        raw_act(t, r) = n("activity", 18 * t + r);
        act(t, r) = n("active", 18 * t + r);
        raw(t, r) = n("raw", 18 * t + r);
        auto &v = anchors[t][r];
        v.active = act(t, r);
        v.force = raw(t, r);
        for (int j = 0; j < 3; ++j) {
          v.point[j] = n("c", (18 * t + r) * 3 + j);
          v.direction[j] = n("d", (18 * t + r) * 3 + j);
        }
      }
    size_t count = 0, bad = 0;
    double err = 0;
    auto check = [&](double x, double y) {
      ++count;
      err = std::max(err, std::abs(x - y));
      if (!std::isfinite(x))
        throw std::runtime_error("nonfinite contact output");
      bad += exact ? std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y)
                   : std::abs(x - y) > 1e-10 + 1e-10 * std::abs(y);
    };
    for (bool last : {false, true})
      for (bool video : {false, true}) {
        HandContactCleanup c;
        c.sync_last = last;
        c.pre_roll = video ? .1 : 0.;
        auto got = postprocess_hand_activity(raw_act, 30., c);
        std::string name =
            std::string(last ? "last" : "first") + (video ? "1" : "0");
        for (int t = 0; t < T; ++t)
          for (int r = 0; r < 18; ++r)
            check(got(t, r), n(name, 18 * t + r));
      }
    auto nominal = nominal_hand_forces(raw, act);
    auto balanced = balance_hand_forces(anchors);
    auto pressure = pressure_hand_forces(anchors, 2.5);
    if (!balanced.converged)
      throw std::runtime_error("balance did not converge");
    for (int t = 0; t < T; ++t)
      for (int r = 0; r < 18; ++r) {
        check(nominal(t, r), n("nominal", t * 18 + r));
        check(balanced.anchors[t][r].force, n("balanced", t * 18 + r));
        check(pressure[t][r].force, n("pressure", t * 18 + r));
      }
    std::cout << std::setprecision(17) << "contact preparation values=" << count
              << " mismatch=" << bad << " max_abs=" << err << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
