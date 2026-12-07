#pragma once
#include "emr/human/body.hpp"
#include "robot_model.hpp"
#include <nlohmann/json.hpp>
namespace htmr::emr::eval {
using Json = nlohmann::ordered_json;
std::pair<Json, Json> evaluate_locomotion(RobotModel &, const HumanMotion &,
                                          const Matrix &, double fps,
                                          const Matrix &own_limits);
const std::vector<std::string> &summary_keys();
Json summarize(const Json &rows, bool frame_weighted = false);
std::string format_metric(const Json &, const std::string &);
} // namespace htmr::emr::eval
namespace htmr::emr {
int locomotion_eval_main(int argc, char **argv);
}
