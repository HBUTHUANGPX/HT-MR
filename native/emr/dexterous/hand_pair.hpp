#pragma once
#include "hand_pipeline.hpp"
namespace htmr::emr {
struct HandPairOptions {
 int rounds=2,window_pad=2;
 double margin_mm=2,weight=100,window_slack_mm=1;
 bool window=true,shared_program=true;
 HandWindowOptions replay;
};
struct HandPairInput {
 NativeHumanHandInput human;
 HandContactSourceInput contact;
 std::vector<DexterousHandFrame> objects;
 std::optional<dexterous::MovingFrame> filter_frame;
 std::optional<dexterous::ContactMask> filter_contact;
};
struct HandPairResult {
 HandPipelineResult right,left_mirrored;
 int rounds_done=0;
 Eigen::VectorXd final_gap_mm;
 umr::Value report=umr::Value::object();
};
// Both inputs use the right-hand solver convention. The left input is the
// original left raw hand reflected into the canonical right-hand scene.
// Every round computes both capsule constraints before either hand re-solves.
HandPairResult run_hand_pair(const HandRobotSpec&,const HandPairInput& right,
 const HandPairInput& left_mirrored,const HandThumbMap&,
 const HandPipelineOptions& = {},const HandPairOptions& = {});
}
