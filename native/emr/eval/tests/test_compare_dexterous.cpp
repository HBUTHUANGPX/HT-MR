// Compile this translation unit instead of compare_dexterous.cpp for the test.
// It intentionally exercises private report kernels without expanding the API.
#include "compare_dexterous.cpp"
#include <cstdlib>

int main(int argc, char **argv) {
  using namespace htmr::emr;
  auto check = [](bool b) {
    if (!b)
      throw std::runtime_error("compare regression failed");
  };
  Eigen::MatrixXd q = Eigen::MatrixXd::Zero(3, 8);
  q(1, 0) = .03;
  q(2, 0) = .04;
  q(1, 6) = .4;
  q(2, 6) = .8;
  q(1, 3) = 100.; // Wrist rotation is deliberately not a box constraint.
  auto b = box_check(q, Eigen::VectorXd::Constant(2, -.5),
                     Eigen::VectorXd::Constant(2, .5));
  check(std::abs(b[0] - 10) < 1e-10 && std::abs(b[1] - .15) < 1e-10 &&
        std::abs(b[2] - .3) < 1e-10);
  check(objective_indices(6, 3) ==
        std::vector<size_t>({0, 2, 5})); // NumPy ties-to-even
  check(objective_indices(4, 3) == std::vector<size_t>({0, 2, 3}));
  check(objective_indices(4, 1) == std::vector<size_t>({0}));
  check(objective_indices(4, 0) == std::vector<size_t>({0, 1, 2, 3}));
  check(format(J{}, "rate") == "–");
  check(format(J::floating(.1234), "rate") == "12.3");
  check(format(J::floating(.1234), "pct") == "12.34");
  check(format(J::floating(INFINITY), "mm") == "–");
  char command[] = "compare", help[] = "--help", bad[] = "--objective=-1";
  char *hv[] = {command, help};
  check(parse(2, hv).help);
  char *bv[] = {command, bad};
  bool rejected = false;
  try {
    parse(2, bv);
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  check(rejected);
  check(reference_segment_distance({0, 0, 0}, {1, 0, 0}, {.5, 0, 0},
                                   {.5, 0, 0}) == 0);
  check(reference_segment_distance({0, 0, 0}, {1, 0, 0}, {.5, 1, 0},
                                   {1.5, 1, 0}) == 1);
  check(reference_segment_distance({0, 0, 0}, {1, 0, 0}, {.5, -1, 0},
                                   {.5, 1, 0}) == 0);
  Run run;
  run.label = "first";
  for (size_t i = 0; i < 2; ++i) {
    Clip c;
    c.row = J::object();
    c.row.set("frames", count(i ? 6 : 2));
    c.method = J::object();
    c.method.set("solve_seconds", J::floating(i ? 3 : 1));
    c.method.set("feasible_frames", J::floating(i ? .5 : 1.));
    c.metrics.num_frames = i ? 6 : 2;
    c.metrics.frame_has_anchor.resize(c.metrics.num_frames, true);
    HandAnchorMetric metric;
    metric.established = true;
    metric.correct_region = true;
    metric.gap_mm = i ? 4 : 2;
    c.metrics.records.assign(i ? 3 : 1, metric);
    c.metrics.penetration_mm =
        std::vector<double>(c.metrics.num_frames, i ? 2 : 0);
    c.raw = q;
    c.init = q;
    c.anchors.emplace_back(
        "anchors_c",
        umr::make_array("<f8", {1}, false, std::vector<std::byte>(8)));
    run.clips.emplace(i ? "b" : "a", std::move(c));
  }
  auto aggregated =
      subset_result(run, {"a", "b"}, Eigen::VectorXd::Constant(2, -.5),
                    Eigen::VectorXd::Constant(2, .5));
  check(number(field(aggregated, "frames")) == 8);
  check(number(field(aggregated, "fps")) == 2);
  check(number(field(aggregated, "hard_pass")) == .625);
  check(number(field(aggregated, "gap_mm_tab1")) ==
        3); // median of clip medians, not pooled median
  check(number(field(aggregated, "n_anchor_frames")) == 4);
  check(!aggregated.find("per_clip"));
  Run second = run;
  second.label = "second";
  second.clips.at("a").init->array() += .2;
  second.clips.at("b").init.reset();
  auto checks = consistency({run, second}, {"a", "b"});
  auto &c = field(checks, "second");
  check(number(field(c, "anchors_maxabs")) == 0 &&
        std::abs(number(field(c, "q_init_maxabs")) - .2) < 1e-12);
  check(number(field(c, "q_init_clips")) == 1 &&
        field(c, "frames_equal").boolean);
  auto empty = subset_result(run, {}, Eigen::VectorXd::Zero(2),
                             Eigen::VectorXd::Ones(2));
  check(field(empty, "fps").kind == J::Kind::Null &&
        field(empty, "hard_pass").kind == J::Kind::Null);
  check(field(empty, "box_t_excess_mm").kind == J::Kind::Null &&
        number(field(empty, "frames")) == 0);
  run.clips.at("b").method.entries.pop_back(); // no feasible_frames
  auto missing =
      subset_result(run, {"a", "b"}, Eigen::VectorXd::Constant(2, -.5),
                    Eigen::VectorXd::Constant(2, .5));
  check(field(missing, "hard_pass").kind == J::Kind::Null);
  if (argc > 1) {
    DexterousHandGeometry g;
    g.link_names = {"root", "finger"};
    g.joint_names = {"slide"};
    DexterousHandPad pad;
    pad.link = 1;
    pad.palmar = {0, 0, 1};
    pad.axis = {1, 0, 0};
    pad.samples = {
        {{0, 0, 0}, {0, 0, 1}, Eigen::Matrix3d::Zero(), true, true},
        {{.01, 0, 0}, {0, 0, 1}, Eigen::Matrix3d::Zero(), true, true}};
    g.pads = {pad};
    g.surface = {{1, {0, 0, 0}}, {1, {.01, 0, 0}}, {1, {.02, 0, 0}}};
    g.palm_planes = {{{1, 0, 0}, 0}};
    g.palm_coarse_planes = g.palm_planes;
    g.palm_candidates = 1;
    g.palm_tests = {{1, 0, {{.02, 0, 0}}, {{.01, 0, 0}}}};
    DexterousHandModel model(g, argv[1], 2);
    DexterousHandFrame frame;
    DexterousRowPad target;
    target.anchor = {.009, 0, 0};
    target.direction = {0, 0, 1};
    target.previous = V3::Zero();
    target.alpha = 0;
    frame.targets.pads = {target};
    frame.psi = {V3::Zero()};
    frame.targets.has_object = 1;
    frame.object_planes = {{{1, 0, 0}, -.015}, {{-1, 0, 0}, -.001}};
    frame.object_parts = Eigen::VectorXd::Ones(1);
    DexterousRowConfig cost;
    cost.w_c = cost.w_fix = cost.w_t = cost.w_obj = 1;
    cost.eps_mm = 2;
    Eigen::VectorXd previous = Eigen::VectorXd::Zero(7), pose = previous,
                    active = Eigen::VectorXd::Ones(1);
    std::vector<V3> samples(1, V3::Zero());
    auto first = reference_score(model, {}, frame, pose, previous, samples,
                                 active, false, cost, .01);
    check(std::abs(first.total - 10) < 1e-10 &&
          std::abs(first.penetration - 5) < 1e-10 &&
          first.selected[0].x() == .01);
    pose[0] = .001;
    auto next = reference_score(model, {}, frame, pose, previous, samples,
                                active, true, cost, .01);
    check(std::abs(next.total - 109) < 1e-10 &&
          std::abs(next.penetration - 4) < 1e-10);
    active.setZero();
    auto inactive = reference_score(model, {}, frame, pose, previous, samples,
                                    active, true, cost, .01);
    check(std::abs(inactive.total - 9) < 1e-10);
    // Replay must preserve raw winding near a full turn. Quaternion FK alone
    // cannot retain the chart used by card_cost's smooth_parts.
    frame.near_count = 1;
    frame.active_pads = 1;
    frame.cull_k = 1;
    frame.cull_min = 0;
    DexterousRowConfig smooth;
    smooth.w_c = smooth.w_fix = smooth.w_tip = smooth.w_n = smooth.w_b = 0;
    smooth.w_self = smooth.w_obj = smooth.w_t = smooth.w_theta = 0;
    smooth.w_omega = 2;
    for (double sign : {-1., 1.}) {
      previous.setZero();
      pose.setZero();
      previous[3] = sign * (2 * std::acos(-1.) + .0004);
      pose[3] = sign * (2 * std::acos(-1.) + .0005);
      auto replay = solver_score(model, frame, pose, previous, samples, active,
                                 true, smooth);
      check(std::abs(replay.total - 4e-8) < 1e-12);
      auto initial = solver_score(model, frame, pose, previous, samples, active,
                                  false, smooth);
      check(initial.total == 0);
    }
    // The check-certified-geometry reference uses float32 FK. Rounding the
    // translation moves this active anchor across the 2 mm contact threshold.
    HandMetricsModel metrics;
    metrics.robot = RobotKinematics::from_urdf(argv[1], {"slide"});
    metrics.geometry.solver = g;
    metrics.geometry.region_pad.fill(-1);
    metrics.geometry.region_pad[3] = 0;
    metrics.geometry.palmar_masks = {{true, true}};
    metrics.pad_finger = {"index"};
    HandMesh plane;
    plane.vertices = {{.01, -.1, -.1}, {.01, .1, -.1}, {.01, 0, .1}};
    plane.faces = {{0, 1, 2}};
    metrics.pad_components = {{plane}};
    Eigen::MatrixXd trajectory = Eigen::MatrixXd::Zero(1, 7);
    trajectory(0, 0) = 1.00000005;
    HandAnchors anchors(1);
    anchors[0][3].active = true;
    anchors[0][3].point = {1.012000025, 0, 0};
    anchors[0][3].direction = {1, 0, 0};
    auto double_metrics = evaluate_hand_clip(metrics, trajectory, anchors);
    metrics.precision = HandMetricsPrecision::CheckerFloat32;
    auto float_metrics = evaluate_hand_clip(metrics, trajectory, anchors);
    check(double_metrics.records.size() == 1 &&
          float_metrics.records.size() == 1);
    check(double_metrics.records[0].within_delta &&
          !float_metrics.records[0].within_delta);
    check(std::abs(double_metrics.records[0].gap_mm - 1.999975) < 1e-9);
    check(std::abs(float_metrics.records[0].gap_mm - 2.000025) < 1e-9);
  }
  if (argc > 2) {
    // Exercise model construction, not just FK: robot-dtype rounding changes
    // nearest-sample distance and normals before _eval_data promotes to double.
    HandProductionGeometry g;
    g.spec.urdf = argv[2];
    g.solver.link_names = {"palm", "index"};
    g.solver.joint_names = {"hinge"};
    g.region_pad.fill(-1);
    g.region_pad[15] = 0;
    DexterousHandPad pad;
    pad.link = 0;
    pad.samples = {{{1.00000005, 0, 0},
                    {.1, .2, .3},
                    Eigen::Matrix3d::Zero(),
                    true,
                    true}};
    g.solver.pads = {pad};
    g.palmar_masks = {{true}};
    g.solver.surface = {{0, {.01, 0, 0}}};
    auto ordinary = prepare_hand_metrics_model(g);
    auto checker =
        prepare_hand_metrics_model(g, HandMetricsPrecision::CheckerFloat32);
    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(1, 7);
    HandAnchors anchors(1);
    anchors[0][15].active = true;
    anchors[0][15].point = {1.00000005, 0, 0};
    anchors[0][15].direction = {1, 0, 0};
    auto precise = evaluate_hand_clip(ordinary, q, anchors);
    auto rounded = evaluate_hand_clip(checker, q, anchors);
    check(precise.records[0].nearest_sample_dist_mm == 0);
    check(std::abs(rounded.records[0].nearest_sample_dist_mm - .00005) < 1e-9);
    check(precise.records[0].cos_normal == .1);
    check(rounded.records[0].cos_normal == .100000001490116119384765625);

    // Eq.18 must add the translation in float32, THEN promote the world
    // samples. Promoting poses first produces a different depth here.
    HandMetricConvexField field;
    field.points.emplace_back();
    for (double x : {0., 2.})
      for (double y : {-1., 1.})
        for (double z : {-1., 1.})
          field.points[0].push_back({x, y, z});
    q(0, 0) = 1.00000005;
    auto depth = evaluate_hand_field_clip(checker, q, anchors, field);
    check(depth.penetration_mm.has_value());
    check(std::abs(depth.penetration_mm->at(0) - 990.0000095367431640625) <
          1e-9);
    auto double_depth = evaluate_hand_field_clip(ordinary, q, anchors, field);
    check(std::abs(double_depth.penetration_mm->at(0) - 989.99995) < 1e-9);
  }
  std::cout << "compare dexterous regression checks passed\n";
}
