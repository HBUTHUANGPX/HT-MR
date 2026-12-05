// Link htmr-emr-vis + htmr-emr-evaluation; optional generate_robot_oracle.py
// JSON.
#include "robot.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <nlohmann/json.hpp>
using namespace htmr::emr::vis;
using Json = nlohmann::json;
namespace {
void check(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
Matrix matrix(const Json &j, int cols = 3) {
  Matrix m(j.size(), cols);
  for (size_t i = 0; i < j.size(); ++i) {
    check(j[i].size() == size_t(cols), "matrix columns");
    for (int k = 0; k < cols; ++k)
      m(i, k) = j[i][k].get<double>();
  }
  return m;
}
Eigen::Vector3d vec(const Json &j) {
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}
void close(const Matrix &a, const Matrix &b, const std::string &why,
           double tol = 1e-10) {
  check(a.rows() == b.rows() && a.cols() == b.cols(), why + " shape");
  check(a.allFinite() && b.allFinite() &&
            (!a.size() || (a - b).cwiseAbs().maxCoeff() <= tol),
        why + " values");
}
void mesh(const Mesh &m, const Json &j, const std::string &why) {
  close(m.vertices, matrix(j.at("vertices")), why + " vertices");
  close(m.faces.cast<double>(), matrix(j.at("faces")), why + " faces/order", 0);
}
} // namespace
int main(int argc, char **argv) try {
  auto floor = floor_mesh(Eigen::Vector3d::Zero());
  check(floor.vertices.rows() == 576 && floor.faces.rows() == 288,
        "default floor count");
  check(floor.vertices(0, 0) == -3 && floor.vertices(0, 1) == -3 &&
            floor.colors(0, 0) == .8,
        "floor grid origin");
  auto negative = floor_mesh(Eigen::Vector3d(-.01, 0, 0));
  check(negative.vertices(0, 0) == -3.5 && negative.colors(0, 0) == .92,
        "negative floor parity");
  htmr::emr::HumanMotion h;
  h.joint_names = {"root", "a", "b"};
  h.parents = {-1, 0, 1};
  h.positions = {{1, 2, 3}, {2, 3, 4}, {3, 4, 5}};
  h.rest_positions = h.positions;
  h.rotations.assign(3, Eigen::Matrix3d::Identity());
  auto sk = human_skeleton(h, 2, .5, std::vector<std::string>{"b", "a"});
  check(sk.parents == std::vector<int>({1, -1}) && sk.points[0](0, 2) == 9.5,
        "human scale/order/parent");
  if (argc > 1) {
    std::ifstream file(argv[1]);
    check(bool(file), "oracle missing");
    Json oracle;
    file >> oracle;
    check(oracle.at("schema") == 1, "oracle schema");
    for (const auto &c : oracle.at("hulls")) {
      auto radii = c.at("radii").get<std::vector<double>>();
      auto got =
          hull_mesh(matrix(c.at("points")),
                    Eigen::Map<Eigen::VectorXd>(radii.data(), radii.size()));
      mesh(got, c, "hull " + c.at("name").get<std::string>());
    }
    for (const auto &c : oracle.at("floors")) {
      auto got = floor_mesh(vec(c.at("center")), c.at("half"), c.at("tile"));
      mesh({got.vertices, got.faces}, c, "floor");
      close(got.colors, matrix(c.at("colors")), "floor colors", 0);
    }
    for (const auto &c : oracle.at("skeletons")) {
      htmr::emr::HumanMotion m;
      m.joint_names = c.at("names").get<std::vector<std::string>>();
      m.parents = c.at("parents").get<std::vector<int>>();
      for (const auto &frame : c.at("positions"))
        for (const auto &p : frame)
          m.positions.push_back(vec(p));
      m.rotations.assign(m.positions.size(), Eigen::Matrix3d::Identity());
      m.rest_positions.assign(m.joint_names.size(), Eigen::Vector3d::Zero());
      std::optional<std::vector<std::string>> names;
      if (!c.at("joints").is_null())
        names = c.at("joints").get<std::vector<std::string>>();
      auto got = human_skeleton(m, c.at("scale"), c.at("floor_dz"), names);
      check(got.parents ==
                c.at("expected").at("parents").get<std::vector<int>>(),
            "skeleton parents");
      for (size_t t = 0; t < got.points.size(); ++t)
        close(got.points[t], matrix(c.at("expected").at("points")[t]),
              "skeleton points", 1e-14);
    }
    for (const auto &c : oracle.at("robots")) {
      htmr::emr::eval::RobotModel model(c.at("config_root").get<std::string>(),
                                        c.at("assets_root").get<std::string>(),
                                        c.at("robot").get<std::string>());
      if (c.value("constructor_error", false)) {
        bool threw = false;
        try {
          RobotRenderer missing(model, c.at("width"), c.at("height"),
                                c.at("view"));
        } catch (const std::invalid_argument &) {
          threw = true;
        }
        check(threw, "empty visual set must reject");
        continue;
      }
      RobotRenderer renderer(model, c.at("width"), c.at("height"),
                             c.at("view"));
      check(renderer.geoms.size() == c.at("geoms").size(), "robot geom count");
      for (size_t i = 0; i < renderer.geoms.size(); ++i) {
        const auto &g = renderer.geoms[i];
        const auto &expected = c.at("geoms")[i];
        check(g.geom == expected.at("geom"), "geom selection/order");
        mesh({g.vertices, g.faces}, expected,
             "robot geom " + std::to_string(g.geom));
        close(renderer.colors[i].transpose(),
              vec(expected.at("color")).transpose(), "geom color", 0);
      }
      for (size_t t = 0; t < c.at("q").size(); ++t) {
        auto qv = c.at("q")[t].get<std::vector<double>>();
        Eigen::VectorXd q = Eigen::Map<Eigen::VectorXd>(qv.data(), qv.size());
        model.set_qpos(q);
        auto world = renderer.geom_vertices();
        for (size_t i = 0; i < world.size(); ++i)
          close(world[i], matrix(c.at("world")[t][i]), "world vertices");
      }
      if (argc > 2 && std::string(argv[2]) == "--pixels")
        for (const auto &im : c.at("images")) {
          size_t t = im.at("frame");
          auto qv = c.at("q")[t].get<std::vector<double>>();
          Eigen::VectorXd q = Eigen::Map<Eigen::VectorXd>(qv.data(), qv.size());
          Matrix human = matrix(c.at("human")[t]);
          auto got = renderer.render_frame(
              q, im.at("human").get<bool>() ? &human : nullptr,
              c.at("parents").get<std::vector<int>>());
          std::ifstream rgb(std::filesystem::path(argv[1]).parent_path() /
                                im.at("path").get<std::string>(),
                            std::ios::binary);
          check(bool(rgb), "RGB fixture missing");
          std::vector<uint8_t> expected((std::istreambuf_iterator<char>(rgb)),
                                        {});
          check(got.pixels.size() == expected.size(), "RGB byte count");
          if (got.pixels != expected) {
            size_t differing = 0, differing_pixels = 0;
            uint64_t sum = 0;
            int maximum = 0;
            for (size_t i = 0; i < expected.size(); ++i) {
              int delta = std::abs(int(got.pixels[i]) - int(expected[i]));
              differing += delta != 0;
              sum += delta;
              maximum = std::max(maximum, delta);
              if (i % 3 == 0)
                differing_pixels += got.pixels[i] != expected[i] ||
                                    got.pixels[i + 1] != expected[i + 1] ||
                                    got.pixels[i + 2] != expected[i + 2];
            }
            auto dump = std::filesystem::path(argv[1]).parent_path() /
                        (im.at("path").get<std::string>() + ".native.rgb");
            std::ofstream output(dump, std::ios::binary);
            output.write(reinterpret_cast<const char *>(got.pixels.data()),
                         got.pixels.size());
            check(bool(output), "cannot write mismatch RGB");
            std::cerr << std::setprecision(17) << "RGB mismatch "
                      << im.at("path").get<std::string>()
                      << " MAE=" << double(sum) / expected.size()
                      << " max=" << maximum
                      << " differing_channels=" << differing << '/'
                      << expected.size()
                      << " differing_pixels=" << differing_pixels << '/'
                      << expected.size() / 3 << " native=" << dump << '\n';
            // Preserve exact posed input to separate geometry/camera rounding
            // from rasterizer differences without modifying production code.
            Json diagnostic;
            auto world = renderer.geom_vertices();
            diagnostic["world"] = Json::array();
            for (const auto &v : world) {
              Json rows = Json::array();
              for (Eigen::Index i = 0; i < v.rows(); ++i)
                rows.push_back({v(i, 0), v(i, 1), v(i, 2)});
              diagnostic["world"].push_back(rows);
            }
            Eigen::Vector3d target(q[0], q[1], .55 * std::max(q[2], .3));
            if (im.at("human").get<bool>())
              target.x() += .5;
            Eigen::Vector3d view(0, 1, -.3);
            auto camera = look_at(target - 4.2 * (view / view.norm()), target,
                                  Eigen::Vector3d(0, 0, 1), 40., .05);
            diagnostic["camera_position"] = {
                camera.position.x(), camera.position.y(), camera.position.z()};
            diagnostic["camera_rotation"] = Json::array();
            for (int i = 0; i < 3; ++i)
              diagnostic["camera_rotation"].push_back({camera.rotation(i, 0),
                                                       camera.rotation(i, 1),
                                                       camera.rotation(i, 2)});
            std::ofstream(dump.string() + ".json") << diagnostic.dump();
            throw std::runtime_error("rendered RGB mismatch");
          }
        }
      std::cout << c.at("robot").get<std::string>() << " "
                << c.at("view").get<std::string>() << ": passed\n";
    }
  }
  std::cout << "Robot visualization checks passed\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
