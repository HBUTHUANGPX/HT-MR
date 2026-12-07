#include "hand_mapping.hpp"
#ifdef HTMR_TEST_HAND_PIPELINE
#include "hand_pipeline.hpp"
#include "object_parts.hpp"
#ifdef HTMR_TEST_HAND_PAIR
#include "hand_pair.hpp"
#endif
#endif
#include "human_preparation.hpp"
#include <bit>
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
using namespace htmr::emr;
int main(int argc, char **argv) {
  try {
    bool exact = argc > 4 && std::string(argv[4]) == "--byte-exact";
    std::ifstream f(std::string(argv[1]) + "/human_preparation_67ad41c.txt");
    int T, N, F;
    f >> T >> N >> F;
    assert(T > 0 && N > 0 && F > 0);
    HumanHandSurface surface;
    surface.faces.resize(F);
    for (auto &tri : surface.faces)
      for (int k = 0; k < 3; ++k)
        f >> tri[k];
    surface.regions.resize(N);
    for (auto &r : surface.regions)
      f >> r;
    surface.palmar = std::vector<bool>(N);
    for (int v = 0; v < N; ++v) {
      int b;
      f >> b;
      (*surface.palmar)[v] = b;
    }
    HumanMotion motion;
    motion.human_model = "original-synthetic";
    motion.parents.resize(21, -1);
    HumanHandKeypointMap map;
    for (int k = 0; k < 21; ++k) {
      map.joints[k] = "kp" + std::to_string(k);
      motion.joint_names.push_back(map.joints[k]);
    }
    motion.positions.resize(T * 21);
    for (auto &p : motion.positions)
      for (int k = 0; k < 3; ++k)
        f >> p[k];
    motion.rest_positions.assign(motion.positions.begin(),
                                 motion.positions.begin() + 21);
    motion.rotations.assign(T * 21, Eigen::Matrix3d::Identity());
    surface.vertices.resize(T, HandPoints(N));
    for (auto &frame : surface.vertices)
      for (auto &p : frame)
        for (int k = 0; k < 3; ++k)
          f >> p[k];
    Eigen::MatrixXd weights(T, N);
    for (int t = 0; t < T; ++t)
      for (int v = 0; v < N; ++v)
        f >> weights(t, v);
    Eigen::ArrayXX<bool> activity(T, 18);
    for (int t = 0; t < T; ++t)
      for (int r = 0; r < 18; ++r) {
        int a;
        f >> a;
        activity(t, r) = a;
      }
    auto human = prepare_human_hand(motion, surface, map, "right");
    auto anchors = extract_hand_anchors(human, weights, 3, 0, activity);
    auto spec = load_hand_robot_spec(argv[2], argv[3]);
    auto g = derive_hand_production_geometry(spec);
    DexterousHandModel robot(g.solver, spec.urdf.string());
    auto thumb =
        load_hand_thumb_map(std::string(argv[1]) + "/sharpa_thumb_map.json");
    HandPreparationOptions o;
    auto clip = prepare_hand_clip(g, robot, human, anchors, thumb, o);
    size_t mismatches = 0, values = 0;
    double maxerr = 0;
    std::string group;
    std::map<std::string, std::pair<size_t, double>> diff;
    auto value = [&](double got) {
      double ref;
      assert(bool(f >> ref));
      double err = std::abs(got - ref);
      bool bad =
          exact ? std::bit_cast<uint64_t>(got) != std::bit_cast<uint64_t>(ref)
                : err > 1e-10 + 1e-10 * std::abs(ref);
      mismatches += bad;
      ++values;
      maxerr = std::max(maxerr, err);
      diff[group].first += bad;
      diff[group].second = std::max(diff[group].second, err);
    };
    auto vec = [&](const Eigen::Vector3d &v) {
      for (int k = 0; k < 3; ++k)
        value(v[k]);
    };
    for (int t = 0; t < T; ++t) {
      auto &h = human.frames[t];
      group = "palm";
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
          value(h.palm(i, j));
      group = "bones";
      for (auto &v : h.bones)
        vec(v);
      group = "axes";
      for (auto &v : h.axes)
        vec(v);
      group = "palmar";
      for (auto &v : h.palmar)
        vec(v);
      group = "apex";
      for (auto &v : h.apex)
        vec(v);
      group = "normal";
      for (auto &v : h.pad_normal)
        vec(v);
      group = "anchor_c";
      for (auto &a : anchors[t])
        vec(a.point);
      group = "anchor_d";
      for (auto &a : anchors[t])
        vec(a.direction);
      group = "anchor_force";
      for (auto &a : anchors[t])
        value(a.force);
      group = "anchor_active";
      for (auto &a : anchors[t])
        value(a.active);
      group = "initializer";
      for (double v : clip.inputs[t].initial_q)
        value(v);
      group = "pad_targets";
      const auto &fr = clip.inputs[t].frame;
      for (size_t p = 0; p < fr.targets.pads.size(); ++p) {
        const auto &pad = fr.targets.pads[p];
        vec(pad.anchor);
        vec(pad.direction);
        value(pad.rho);
        value(pad.alpha);
        vec(fr.psi[p]);
        value(pad.active);
      }
      group = "style_targets";
      for (int v : fr.style_pads)
        value(v);
      for (auto &tip : fr.targets.tips)
        value(tip.weight);
      for (auto &bone : fr.targets.bones)
        value(bone.weight);
    }
    std::cout << std::setprecision(17);
    for (auto &[key, v] : diff)
      std::cout << key << " mismatches=" << v.first << " max_abs=" << v.second
                << '\n';
    std::cout << "human preparation original values=" << values
              << " mismatch=" << mismatches << " max_abs=" << maxerr << '\n';
    // Actual native prepared inputs reach geometry selection and rows without
    // any generated target table. No oracle state enters this path.
    for (auto &in : clip.inputs) {
      auto state = robot.prepare(dexterous_card_to_x(in.initial_q), in.frame);
      assert(state.rows.pads.size() == 17);
      assert(state.selected.size() == 17);
    }
    // Many-to-one palm merge, including the active zero-force equal-weight
    // case.
    auto zero = anchors;
    for (auto &frame : zero) {
      frame[15] = {{.01, 0, 0}, {0, 0, 1}, 0, true};
      frame[16] = {{.03, 0, 0}, {0, 1, 0}, 0, true};
    }
    auto merged = prepare_hand_clip(g, robot, human, zero, thumb, o);
    int palm = g.region_pad[15];
    assert(palm == g.region_pad[16]);
    auto &pad = merged.inputs[0].frame.targets.pads[palm];
    assert((pad.anchor - Eigen::Vector3d(.02, 0, 0)).norm() < 1e-15);
    assert((pad.direction - Eigen::Vector3d(0, 1, 1).normalized()).norm() <
           1e-15);
    assert(pad.active == 1 && pad.rho == 1);
    bool rejected = false;
    try {
      extract_hand_anchors(human, Eigen::MatrixXd::Zero(T, N), 3, 0, activity);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    assert(rejected);
    if (argc > 4 && std::string(argv[4]) == "--raw-solve") {
      o.sequence.max_iterations = 8;
      o.sequence.free_iterations = 4;
      auto result = map_hand_motion(spec, motion, surface, map, weights, thumb,
                                    o, 3, activity);
      if (result.anchors.size() != anchors.size())
        throw std::runtime_error("raw mapping omitted per-frame contact anchors");
      for (size_t t = 0; t < anchors.size(); ++t)
        for (size_t r = 0; r < anchors[t].size(); ++r) {
          const auto &actual = result.anchors[t][r];
          const auto &expected = anchors[t][r];
          if (actual.active != expected.active ||
              std::bit_cast<uint64_t>(actual.force) !=
                  std::bit_cast<uint64_t>(expected.force))
            throw std::runtime_error("raw mapping changed contact force/activity");
          for (int k = 0; k < 3; ++k)
            if (std::bit_cast<uint64_t>(actual.point[k]) !=
                    std::bit_cast<uint64_t>(expected.point[k]) ||
                std::bit_cast<uint64_t>(actual.direction[k]) !=
                    std::bit_cast<uint64_t>(expected.direction[k]))
              throw std::runtime_error("raw mapping changed contact geometry");
        }
      assert(result.frames.size() == size_t(T));
      for (int t = 0; t < T; ++t) {
        auto &frame = result.frames[t];
        assert(frame.carry.q.allFinite());
        std::cout << "raw_native_frame=" << t
                  << " q_norm=" << frame.carry.q.norm()
                  << " violation=" << frame.solve.result.evaluation.violation
                  << '\n';
      }
    }
#ifdef HTMR_TEST_HAND_PIPELINE
    if(argc>4&&std::string(argv[4])=="--pipeline"){
      NativeHumanHandInput input;input.motion=motion;input.surface=surface;input.mapping=map;
      HandContactSourceInput source;source.kind=HandContactKind::Pressure;source.weights=weights;
      HandPipelineOptions options;options.preparation=o;options.contact.smooth_window=3;
      options.preparation.sequence.max_iterations=8;options.preparation.sequence.free_iterations=4;
      options.filter.window=3;options.filter.order=1;options.polish_filter_window=3;
      const auto result=run_hand_pipeline(spec,input,source,thumb,options);
      if(result.q.rows()!=T||result.q.cols()!=robot.robot().nv()||!result.q.allFinite()||
          result.raw_frames.size()!=size_t(T)||result.polished_frames.size()!=size_t(T))
        throw std::runtime_error("hand pipeline did not produce all raw and polished frames");
      const auto lo=robot.robot().lower_limits(),hi=robot.robot().upper_limits();
      for(int t=0;t<T;++t)for(int j=0;j<lo.size();++j)
        if(result.q(t,j+6)<lo[j]||result.q(t,j+6)>hi[j])throw std::runtime_error("hand pipeline joint limit");
#ifdef HTMR_TEST_HAND_PAIR
      HandPairInput pair_input;pair_input.human=input;pair_input.contact=source;
      auto pair_options=options;pair_options.polish=false;
      HandPairOptions pair;pair.rounds=0;
      const auto single=run_hand_pipeline(spec,input,source,thumb,pair_options);
      const auto baseline=run_hand_pair(spec,pair_input,pair_input,thumb,pair_options,pair);
      if(baseline.rounds_done||!(single.q.array()==baseline.right.q.array()).all()||
          !(single.q.array()==baseline.left_mirrored.q.array()).all())
        throw std::runtime_error("zero-round pair changed independent solve");
      pair.rounds=1;pair.margin_mm=1e6;pair.window=false;
      const auto coordinated=run_hand_pair(spec,pair_input,pair_input,thumb,pair_options,pair);
      if(coordinated.rounds_done!=1||coordinated.final_gap_mm.size()!=T||
         !coordinated.right.q.allFinite()||!coordinated.left_mirrored.q.allFinite()||
         !(coordinated.right.q.array()==coordinated.left_mirrored.q.array()).all())
        throw std::runtime_error("symmetric pair must use previous-round state for both hands");
      if((coordinated.right.q.array()==single.q.array()).all())
        throw std::runtime_error("pair collision constraints did not affect trajectory");
      pair.window=true;
      const auto windowed=run_hand_pair(spec,pair_input,pair_input,thumb,pair_options,pair);
      if(windowed.rounds_done!=1||!windowed.right.window_frames_solved||
         !(windowed.right.q.array()==coordinated.right.q.array()).all())
        throw std::runtime_error("full-mask pair replay differs from full round");
#endif
      // Context construction must agree with the public filter API when given
      // identical raw body poses; it must not silently fall back to world.
      HandContactSourceInput object_source;object_source.kind=HandContactKind::Proximity;
      HandObjectBody body;body.mesh.vertices={{2,2,2},{2.1,2,2},{2,2.1,2},{2,2,2.1}};
      body.mesh.faces={{0,2,1},{0,1,3},{0,3,2},{1,2,3}};
      body.poses.assign(T,Eigen::Matrix4d::Identity());
      dexterous::MovingFrame object_frame;object_frame.rotation.resize(T,9);object_frame.translation.resize(T,3);
      for(int t=0;t<T;++t){body.poses[t](0,3)=.01*t*t;object_frame.translation.row(t)=body.poses[t].block<3,1>(0,3).transpose();
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)object_frame.rotation(t,3*i+j)=i==j?1.:0.;}
      object_source.bodies.push_back(body);object_source.ray_retry_seed=0;
      std::vector<DexterousHandFrame> empty_objects(T);
      // Isolate filter context from object-row forces using the production
      // no-object sentinel. Nonempty frame vectors must still obey layout.
      for(auto& fr:empty_objects){fr.object_planes={{{0,0,0},1}};fr.object_parts=Eigen::VectorXd::Ones(1);fr.targets.has_object=0;}
      auto object_options=options;object_options.polish=false;object_options.pseudo_object=false;object_options.filter_frame="object";
      const auto automatic=run_hand_pipeline(spec,input,object_source,thumb,object_options,empty_objects);
      const auto explicit_frame=run_hand_pipeline(spec,input,object_source,thumb,object_options,empty_objects,&object_frame);
      if(!(automatic.q.array()==explicit_frame.q.array()).all())throw std::runtime_error("automatic moving-object filter differs from explicit frame");
      object_options.articulated_object=true;
      const auto articulated=run_hand_pipeline(spec,input,object_source,thumb,object_options,empty_objects);
      object_options.filter_frame="world";
      const auto world_filter=run_hand_pipeline(spec,input,object_source,thumb,object_options,empty_objects);
      if(!(articulated.q.array()==world_filter.q.array()).all())throw std::runtime_error("articulated filter should use world frame");
      const auto raw_mesh_result=run_hand_pipeline(spec,input,object_source,thumb,object_options);
      const auto explicit_parts=prepare_hand_object_parts(object_source.bodies,T,human.surface.vertices);
      const auto prepared_mesh_result=run_hand_pipeline(spec,input,object_source,thumb,object_options,explicit_parts);
      if(!(raw_mesh_result.q.array()==prepared_mesh_result.q.array()).all()||
         !(raw_mesh_result.q_raw.array()==prepared_mesh_result.q_raw.array()).all())
        throw std::runtime_error("raw mesh orchestration differs from explicit convex preparation");
      std::cout<<"synthetic pipeline integration frames="<<T<<" polished="<<result.polished_frames.size()<<'\n';
    }
#endif
    return mismatches ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
