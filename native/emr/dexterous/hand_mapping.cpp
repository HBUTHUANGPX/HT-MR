#include "hand_mapping.hpp"
namespace htmr::emr {
HandMotionResult
map_hand_motion(const HandRobotSpec &spec, const HumanMotion &motion,
                HumanHandSurface surface, const HumanHandKeypointMap &mapping,
                const Eigen::MatrixXd &weights, const HandThumbMap &thumb,
                const HandPreparationOptions &options, int window,
                const std::optional<Eigen::ArrayXX<bool>> &activity,
                const std::vector<DexterousHandFrame> &objects) {
  auto geometry = derive_hand_production_geometry(spec);
  DexterousHandModel model(geometry.solver, spec.urdf.string());
  auto human =
      prepare_human_hand(motion, std::move(surface), mapping, spec.side);
  auto anchors = extract_hand_anchors(human, weights, window, 0, activity);
  HandMotionResult out;
  out.anchors = anchors;
  out.prepared = prepare_hand_clip(geometry, model, human, anchors, thumb,
                                   options, objects);
  auto carry = dexterous_init_hand_carry(model);
  for (auto &input : out.prepared.inputs) {
    auto frame =
        dexterous_solve_hand_frame(model, input, carry, options.sequence);
    carry = frame.carry;
    out.frames.push_back(std::move(frame));
  }
  return out;
}
} // namespace htmr::emr
