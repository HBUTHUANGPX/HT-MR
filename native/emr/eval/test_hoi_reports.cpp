#include "hoi_reports.hpp"
#include <cmath>
#include <iostream>
using namespace htmr::emr::eval::hoi_eval;
int main(int argc, char **argv) {
  auto cfg = load_metrics_config(argc > 1 ? argv[1] : "");
  Json row = {{"gate_within10_min", 94.},
              {"hands_obj_frames_gt5", 0},
              {"gate_near_within10_min", 94.}};
  auto g = check_gates(row, cfg);
  if (g["contact"] != false || g["hand_object_pen"] != true ||
      !g["support"].is_null())
    throw std::runtime_error("gate applicability");
  auto p = pass_keys(g, cfg);
  if (p["pass"] != 0. || p["pass_r2"] != 0.)
    throw std::runtime_error("round one failure");
  row["gate_within10_min"] = 95.;
  g = check_gates(row, cfg);
  p = pass_keys(g, cfg);
  if (p["pass"] != 100. || p["pass_r2"] != 0.)
    throw std::runtime_error("round two separation");
  row["gate_near_within10_min"] = 95.;
  g = check_gates(row, cfg);
  p = pass_keys(g, cfg);
  if (p["pass_r2"] != 100.)
    throw std::runtime_error("inclusive threshold");
  auto empty = summarize(Json::array(), cfg);
  if (empty["clips"] != 0 || empty["pass_count"] != 0 ||
      !empty["solve_fps"].is_null() || empty["pass_r2_count"] != 0)
    throw std::runtime_error("empty summary");
  Json input = {{"object", nullptr},
                {"nan", NAN},
                {"inf", INFINITY},
                {"yes", true},
                {"n", 3}};
  auto copy = from_value(to_value(input));
  if (!std::isnan(copy["nan"].get<double>()) || copy["yes"] != true)
    throw std::runtime_error("numeric metadata conversion");
  if (format_metric(Json(1.25)) != "1.25" ||
      format_metric(Json(11.)) != "11.0" || format_metric(Json(nullptr)) != "–")
    throw std::runtime_error("report units");
  if (!markdown_table(Json::object(), "", cfg).starts_with("\n\n| Metric |"))
    throw std::runtime_error("empty heading layout");
  std::cout << "HOI gates, rounds, nulls and reporting checks passed\n";
}
