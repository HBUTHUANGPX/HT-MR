#pragma once
#include "hand_mapping.hpp"
#include "hand_postprocess.hpp"
#include "pseudo_object.hpp"
#include "hand_window.hpp"
#include "hand_pair_geometry.hpp"
#include "surface_preparation.hpp"
#include "interaction_mesh.hpp"
namespace htmr::emr {
struct HandPipelineOptions {
  HandPreparationOptions preparation;
  HandContactPipeline contact;
  HandFilterOptions filter;
  std::string filter_frame="world";
  int filter_frame_window=0;
  bool filter_frame_follow=false,articulated_object=false;
  bool pseudo_object=true;
  bool object_collision=true;
  HandPseudoObjectOptions pseudo;
  int object_max_planes=32;
  int cluster_size=32,near_count=32,active_pads=8,cull_k=48,cull_min=0;
  double near_mm=1;
  std::string variant="fast",init_source="geometric";
  int surface_iterations=0;
  HandSurfaceSettings surface;
  HandSurfaceGridOptions surface_grid;
  InteractionMeshSettings interaction;
  umr::Value settings=umr::Value::object();
  bool polish=true;
  HandPolishOptions polish_options;
  int polish_filter_window=9;
};
HandPipelineOptions load_hand_pipeline_options(const std::filesystem::path& task,
    const std::string& variant="fast",bool mesh_object=false);
HandPipelineOptions hand_pipeline_options(const umr::Value& task,
    const std::string& variant="fast",bool mesh_object=false);
struct HandPipelineResult {
  Eigen::MatrixXd q,q_raw,q_init;
  HandAnchors anchors;
  std::vector<DexterousHandFrameResult> raw_frames,polished_frames;
  double preparation_seconds=0,solve_seconds=0,filter_seconds=0,polish_seconds=0;
  double surface_seconds=0;
  double initialization_seconds=0,prior_solve_seconds=0;
  std::optional<double> solve_seconds_last_round;
  std::optional<HandSurfacePolishResult> surface_result;
  std::vector<std::optional<HandCavitySolid>> metric_solids;
  std::optional<InteractionMeshResult> keypoint_result;
  size_t window_frames_solved=0,window_segments=0,window_unsettled=0;
};
// Raw labelled human surface/contact data through geometry, frame preparation,
// sequential solve, output filter, sequential QP polish and final filter.
HandPipelineResult run_hand_pipeline(const HandRobotSpec&,
    const NativeHumanHandInput&,const HandContactSourceInput&,const HandThumbMap&,
    const HandPipelineOptions& = {},const std::vector<DexterousHandFrame>& objects = {},
    const dexterous::MovingFrame* filter_frame=nullptr,
    const dexterous::ContactMask* filter_contact=nullptr,
    const HandPipelineResult* resume=nullptr,const std::vector<bool>* window=nullptr,
    const HandWindowOptions& window_options = {},
    const HandCapsuleTrajectory* other_hand=nullptr,
    const Eigen::MatrixXd* warm_prior=nullptr);
HandPipelineResult run_hand_keypoints(const HandRobotSpec&,const NativeHumanHandInput&,
 const HandContactSourceInput&,const InteractionMeshSettings& = {},
 const HandContactPipeline& = {},int object_max_planes=32);
// A surface method's reusable keypoint initialization, including the collision
// solid selected by that method. Kept separate from the standalone method.
HandPipelineResult run_hand_keypoint_prior(const HandRobotSpec&,const NativeHumanHandInput&,
 const HandContactSourceInput&,const HandPipelineOptions&);
}
