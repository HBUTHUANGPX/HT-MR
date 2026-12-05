#include "interaction_mesh.hpp"
#include "object_parts.hpp"
#include <algorithm>
#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
using namespace htmr::emr;
std::pair<std::vector<int>, std::vector<double>> array(std::istream &f) {
  std::string line;
  std::getline(f >> std::ws, line);
  std::istringstream header(line);
  std::vector<int> s;
  int n;
  size_t count = 1;
  while (header >> n) {
    s.push_back(n);
    count *= n;
  }
  std::vector<double> v(count);
  for (double &x : v) {
    std::string word;
    if (!(f >> word))
      throw std::runtime_error("truncated oracle");
    x = std::stod(word);
  }
  return {s, v};
}
int main(int argc, char **argv) {
  try {
    const bool prepare_only =
        argc == 6 && std::string(argv[5]) == "--prepare-only";
    if (argc != 5 && !prepare_only)
      throw std::runtime_error("usage: fixture-robot input reference output");
    std::filesystem::path root = argv[1];
    std::ifstream geom(root / "geometry.txt");
    auto model = DexterousHandModel::load(
        geom, (root / "right_sharpa_wave.urdf").string());
    std::ifstream input(argv[2]), reference(argv[3]);
    auto [ks, kv] = array(input);
    int T = ks.at(0);
    std::vector<InteractionKeypoints> kp(T);
    for (int t = 0; t < T; ++t)
      for (int i = 0; i < 21; ++i)
        for (int d = 0; d < 3; ++d)
          kp[t](i, d) = kv[(t * 21 + i) * 3 + d];
    HandObjectBody body;
    auto [vs, vv] = array(input);
    for (int i = 0; i < vs[0]; ++i)
      body.mesh.vertices.emplace_back(vv[i * 3], vv[i * 3 + 1], vv[i * 3 + 2]);
    auto [fs, fv] = array(input);
    for (int i = 0; i < fs[0]; ++i)
      body.mesh.faces.emplace_back(fv[i * 3], fv[i * 3 + 1], fv[i * 3 + 2]);
    auto [ps, pv] = array(input);
    for (int t = 0; t < T; ++t) {
      Eigen::Matrix4d p;
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          p(i, j) = pv[t * 16 + i * 4 + j];
      body.poses.push_back(p);
    }
    auto [es, ev] = array(input);
    auto [ws, wv] = array(input);
    int P = es[0], H = es[1];
    std::vector<std::vector<double>> widths(P, std::vector<double>(H));
    for (int p = 0; p < P; ++p)
      for (int h = 0; h < H; ++h)
        widths[p][h] = wv[p * H + h];
    std::vector<DexterousHandFrame> frames(T);
    for (int t = 0; t < T; ++t) {
      frames[t].object_parts = Eigen::VectorXd::Ones(P);
      for (int p = 0; p < P; ++p)
        for (int h = 0; h < H; ++h) {
          int k = (p * H + h) * 4;
          Eigen::Vector3d nw = body.poses[t].topLeftCorner<3, 3>() *
                               Eigen::Vector3d(ev[k], ev[k + 1], ev[k + 2]);
          double b = ev[k + 3] - nw.dot(body.poses[t].topRightCorner<3, 1>());
          frames[t].object_planes.push_back({nw, b});
        }
    }
    std::vector<HandObjectBody> bodies{body};
    InteractionMeshSettings settings;
    double fps = 30;
    input >> std::ws;
    if (input.peek() != std::char_traits<char>::eof()) {
      auto [ss, sv] = array(input);
      settings.object_samples = sv.at(0);
      settings.samples_per_link = sv.at(1);
      settings.cluster_size = sv.at(2);
      settings.clusters_checked = sv.at(3);
      settings.rows_per_part = sv.at(4);
      settings.max_pen_rows = sv.at(5);
      settings.max_self_rows = sv.at(6);
      settings.warmup_iters = sv.at(7);
      settings.warmup_iters_first = sv.at(8);
      settings.iters = sv.at(9);
      settings.iters_first = sv.at(10);
      settings.exit_plane_depth = sv.at(11);
      settings.output_sg_window = sv.at(12);
      settings.output_sg_order = sv.at(13);
      settings.parts_per_link = sv.at(14);
      fps = sv.at(15);
      auto [ns, nv] = array(input);
      for (int bi = 0; bi < int(nv.at(0)); ++bi) {
        HandObjectBody extra;
        auto [vs, vv] = array(input);
        for (int i = 0; i < vs[0]; ++i)
          extra.mesh.vertices.emplace_back(vv[i * 3], vv[i * 3 + 1],
                                           vv[i * 3 + 2]);
        auto [fs, fv] = array(input);
        for (int i = 0; i < fs[0]; ++i)
          extra.mesh.faces.emplace_back(fv[i * 3], fv[i * 3 + 1],
                                        fv[i * 3 + 2]);
        auto [ps, pv] = array(input);
        for (int t = 0; t < T; ++t) {
          Eigen::Matrix4d pose;
          for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
              pose(i, j) = pv[t * 16 + i * 4 + j];
          extra.poses.push_back(pose);
        }
        bodies.push_back(extra);
      }
      auto [es, ev] = array(input);
      for (int t = 0; t < T; ++t) {
        frames[t].object_planes.clear();
        for (int p = 0; p < P; ++p)
          for (int h = 0; h < H; ++h) {
            int k = ((t * P + p) * H + h) * 4;
            frames[t].object_planes.push_back(
                {Eigen::Vector3d(ev[k], ev[k + 1], ev[k + 2]), ev[k + 3]});
          }
      }
    }
    HandObjectPartsTrace trace;
    trace.plane_widths = widths;
    trace.reduced.resize(P);
    trace.body_ids.resize(P);
    for (int p = 0; p < P; ++p) {
      trace.body_ids[p] = std::min(p, int(bodies.size()) - 1);
      for (int h = 0; h < H; ++h) {
        int k = (p * H + h) * 4;
        trace.reduced[p].planes.push_back(
            {Eigen::Vector3d(ev[k], ev[k + 1], ev[k + 2]), ev[k + 3]});
      }
    }
    InteractionMeshRetargeter solver(model, settings);
    auto prep =
        solver.frame_data(kp, bodies, frames, widths, fps, nullptr, &trace);
    std::ofstream prepout(std::string(argv[4]) + ".prep");
    prepout.precision(17);
    size_t prep_bits = 0, prep_count = 0;
    double prep_error = 0;
    for (const auto &fr : prep) {
      int P = fr.planes.size(), H = fr.planes[0].size();
      Eigen::MatrixXd planes(P * H, 4), widths(P, H), mask(P, 1);
      for (int p = 0; p < P; ++p) {
        mask(p, 0) = fr.part_valid[p] ? 1. : 0.;
        for (int h = 0; h < H; ++h) {
          planes.block<1, 3>(p * H + h, 0) = fr.planes[p][h].normal;
          planes(p * H + h, 3) = fr.planes[p][h].offset;
          widths(p, h) = fr.widths[p][h];
        }
      }
      for (const auto &matrix : std::vector<Eigen::MatrixXd>{
               fr.palm_rotation, fr.A, fr.C, fr.AtA, fr.AtC, fr.directions,
               planes, widths, mask}) {
        if (prepare_only) {
          auto [shape, values] = array(reference);
          if (shape != std::vector<int>{int(matrix.rows()), int(matrix.cols())})
            throw std::runtime_error("prep shape");
          for (int i = 0; i < matrix.rows(); ++i)
            for (int j = 0; j < matrix.cols(); ++j) {
              double a = matrix(i, j), b = values[i * matrix.cols() + j];
              prep_bits +=
                  std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b);
              ++prep_count;
              prep_error = std::max(prep_error, std::abs(a - b));
            }
        }
        prepout << matrix.rows() << ' ' << matrix.cols() << '\n';
        for (int i = 0; i < matrix.rows(); ++i)
          for (int j = 0; j < matrix.cols(); ++j)
            prepout << matrix(i, j) << ' ';
        prepout << '\n';
      }
    }
    if (prepare_only) {
      std::cout << "prep mismatch=" << prep_bits << "/" << prep_count
                << " max_abs=" << prep_error << "\n";
      return prep_bits ? 1 : 0;
    }
    auto r = solver.retarget(kp, bodies, frames, widths, fps, &trace);
    if (r.feasibility || r.feasible_frames())
      throw std::runtime_error("original keypoints feasibility must remain absent");
    std::ofstream out(argv[4]);
    out.precision(17);
    size_t differences = 0;
    for (const auto *a : {&r.q, &r.q_raw, &r.q_solver}) {
      auto [shape, expected] = array(reference);
      if (shape[0] != a->rows() || shape[1] != a->cols())
        throw std::runtime_error("result shape");
      double error = 0;
      size_t bits = 0;
      out << a->rows() << ' ' << a->cols() << '\n';
      for (int i = 0; i < a->rows(); ++i)
        for (int j = 0; j < a->cols(); ++j) {
          double x = (*a)(i, j), y = expected[i * a->cols() + j];
          error = std::max(error, std::abs(x - y));
          bits += std::bit_cast<uint64_t>(x) != std::bit_cast<uint64_t>(y);
          out << x << ' ';
        }
      out << '\n';
      std::cout << "mismatch=" << bits << '/' << a->size()
                << " max_abs=" << error << '\n';
      differences += bits;
    }
    for (int t = 0; t < T; ++t)
      std::cout << "frame " << t << " stages " << r.stage1_iterations[t] << ' '
                << r.stage2_iterations[t] << " pen_mm " << r.penetration_mm[t]
                << '\n';
    return differences ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
