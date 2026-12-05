#include "hand_input.hpp"
namespace htmr::emr::hoi {
std::array<NativeHumanHandInput, 2>
grab_hand_inputs(const GrabHoiInput &input) {
  if (input.hands[0].vertices.size() != input.source_frames.size() ||
      input.hands[1].vertices.size() != input.source_frames.size() ||
      input.body.num_frames() != input.source_frames.size())
    throw std::invalid_argument("HOI hand/body/source frame mismatch");
  return {
      mano_hand_input(input.hands[0], input.rest_hands[0], input.object.fps),
      mano_hand_input(input.hands[1], input.rest_hands[1], input.object.fps)};
}
} // namespace htmr::emr::hoi
