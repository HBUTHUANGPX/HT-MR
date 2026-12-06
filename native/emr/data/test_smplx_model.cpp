#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <ATen/TensorIndexing.h>
#include <iostream>
#include <stdexcept>
using at::indexing::Slice;
int main(int argc, char **argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected model root");
    at::set_num_threads(1);
    umr::SmplxModel model(std::filesystem::path(argv[1]) / "smplx/SMPLX_NEUTRAL.npz",
                           at::kCPU, "neutral", "smplx", 16);
    auto betas = at::zeros({2,16}, at::kFloat);
    auto body = (at::arange(132, at::kFloat) * .001).reshape({2,66});
    auto trans = at::full({2,3}, .05, at::kFloat);
    auto full = at::zeros({2,165}, at::kFloat);
    full.slice(1,0,66).copy_(body);
    auto legacy = model.forward(betas, body, trans);
    auto complete = model.forward_full_pose(betas, full, trans);
    if (!at::equal(legacy.vertices, complete.vertices) ||
        !at::equal(legacy.joints, complete.joints))
      throw std::runtime_error("full-pose path changed historical body output");
    full.slice(1,75,120).fill_(.3);
    auto hand = model.forward_full_pose(betas, full, trans);
    if ((hand.vertices - complete.vertices).abs().max().item<float>() < .001f)
      throw std::runtime_error("full-pose hand articulation had no mesh effect");
    if (!at::equal(hand.joints.slice(1,0,22), complete.joints.slice(1,0,22)))
      throw std::runtime_error("hand articulation changed body joint positions");
    bool rejected = false;
    try { model.forward_full_pose(betas, body, trans); }
    catch (const std::invalid_argument &) { rejected = true; }
    if (!rejected) throw std::runtime_error("invalid full-pose dimensions accepted");
    std::cout << "body compatibility exact; articulated hands and dimension validation passed\n";
    return 0;
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
