#include "umr/motion.hpp"
#include "umr/value.hpp"
#include <ATen/Parallel.h>
#include <fstream>
int main(int argc, char **argv) {
  if (argc != 5)
    return 2;
  at::set_num_threads(1);
  auto motion = umr::load_smpl_motion(argv[1]);
  umr::Cache out{{"pose_aa", umr::tensor_array(motion.pose)},
                 {"trans_orig", umr::tensor_array(motion.translation)},
                 {"beta", umr::tensor_array(motion.betas)}};
  if (std::string(argv[2]) != "-") {
    umr::SmplxModel model(argv[2], at::Device(argv[4]));
    auto result = umr::smpl_motion_batch(
        model, motion, {0, 2, static_cast<int32_t>(motion.pose.size(0) - 1)});
    out.emplace_back("vertices", umr::tensor_array(result.vertices));
    out.emplace_back("joints", umr::tensor_array(result.joints));
  }
  umr::save_cache(argv[3], out);
  auto meta = umr::Value::object();
  meta.set("gender", umr::Value::string(motion.gender));
  meta.set("fps", umr::Value::floating(motion.fps));
  meta.set("output_up", umr::Value::string(motion.output_up));
  meta.set("human_scale", umr::Value::floating(motion.human_scale));
  meta.set("human_scale_mode", umr::Value::string(motion.scale_mode));
  meta.set("source_format", umr::Value::string(motion.source_format));
  meta.set("source_file", umr::Value::string(motion.source_file));
  std::ofstream(std::string(argv[3]) + ".json") << meta.json();
}
