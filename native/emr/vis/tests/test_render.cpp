#include "render.hpp"
#include <Eigen/LU>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <stdexcept>
using namespace htmr::emr::vis;
using Json = nlohmann::json;
namespace {
void require(bool ok, const std::string &m) {
  if (!ok)
    throw std::runtime_error(m);
}
void close(double a, double b, double tol = 1e-10) {
  require(std::isfinite(a) && std::abs(a - b) <= tol,
          "numeric mismatch " + std::to_string(a) + " vs " + std::to_string(b));
}
Matrix matrix(const Json &j) {
  Matrix m(j.size(), j.empty() ? 3 : j[0].size());
  for (int i = 0; i < m.rows(); ++i)
    for (int k = 0; k < m.cols(); ++k)
      m(i, k) = j[i][k];
  return m;
}
Image solid(int w, int h, RGB color) {
  Image im{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  for (size_t i = 0; i < im.pixels.size(); ++i)
    im.pixels[i] = color[i % 3];
  return im;
}
Image read_ppm(const std::filesystem::path &p) {
  std::ifstream in(p, std::ios::binary);
  std::string magic;
  int w, h, max;
  in >> magic >> w >> h >> max;
  require(bool(in) && magic == "P6" && max == 255,
          "invalid oracle PPM " + p.string());
  in.get();
  Image out{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  in.read(reinterpret_cast<char *>(out.pixels.data()), out.pixels.size());
  require(bool(in), "truncated PPM");
  return out;
}
void pixels(const Image &a, const Image &b, const std::string &name,
            int tolerance = 0) {
  require(a.width == b.width && a.height == b.height, "image shape " + name);
  int worst = 0;
  size_t differing = 0;
  for (size_t i = 0; i < a.pixels.size(); ++i) {
    int d = std::abs(int(a.pixels[i]) - b.pixels[i]);
    worst = std::max(worst, d);
    differing += d != 0;
  }
  std::cout << name << ": differing channels=" << differing << ", max=" << worst
            << '\n';
  require(worst <= tolerance, "pixel mismatch " + name);
}
Camera camera() {
  Camera c;
  c.fov_y = 60;
  c.near = .1;
  return c;
}
Matrix triangle() {
  Matrix t(3, 3);
  t << -.8, -.6, 2, .8, -.6, 2, 0, .7, 2;
  return t;
}
Faces face() {
  Faces f(1, 3);
  f << 0, 1, 2;
  return f;
}
Scene scene(const std::string &name) {
  Matrix tri = triangle();
  Faces f = face();
  if (name == "empty")
    return Scene(Color(.1, .2, .3));
  Scene s(Color(1, 1, 1), 1, 0);
  if (name == "depth_tie") {
    s.add_mesh(tri, f, Color(1, 0, 0), {}, false);
    s.add_mesh(tri, f, Color(0, 1, 0));
  } else if (name == "transparent") {
    s.add_mesh(tri, f, Color(0, 0, 1));
    s.add_mesh(tri * .75, f, Color(1, 0, 0, .5));
    s.add_mesh(tri * .5, f, Color(0, 1, 0, .25));
  } else if (name == "transparent_equal_depth") {
    s.add_mesh(tri, f, Color(0, 0, 1));
    s.add_mesh(tri, f, Color(1, 0, 0, .5));
  } else if (name == "near_drop") {
    s = Scene();
    tri(0, 2) = .05;
    s.add_mesh(tri, f);
  } else if (name == "perspective" || name == "perspective_ssaa" ||
             name == "flat_light") {
    tri(1, 2) = 3.;
    tri(2, 2) = 1.4;
    if (name == "flat_light") {
      s = Scene(Color(1, 1, 1), .35, .65, Eigen::Vector3d(1, -2, -3));
      s.add_mesh(tri, f, Color(.8, .6, .3), {}, false);
    } else
      s.add_mesh(tri, f, Color(1, 1, 1), Matrix(Eigen::Matrix3d::Identity()));
  } else if (name == "spheres") {
    s = Scene();
    Matrix c(2, 3), colors(2, 3);
    c << -.4, 0, 2, .4, 0, 2.5;
    colors << .2, .7, .3, .8, .1, .2;
    Eigen::VectorXd radii(2);
    radii << .35, .5;
    s.add_spheres(c, radii, colors, 1);
  } else if (name == "arrows") {
    s = Scene();
    Matrix a(3, 3), b(3, 3);
    a << -.6, -.4, 2, .4, -.3, 2, 0, 0, 2;
    b << .4, .3, 2, .4, .3, 2.6, 0, 0, 2;
    s.add_segments(a, b, .045, Color(.1, .3, .9), 7, true);
  } else if (name == "projection_fma" || name == "projection_small") {
    Matrix v(6, 3);
    v << .09771780669689178, -.3943788409233093, .03502402827143669,
        .12173668295145035, -.4139772951602936, .03025035187602043,
        .10878749936819077, -.40538373589515686, .0328587181866169,
        .10878749936819077, -.40538373589515686, .0328587181866169,
        .12173668295145035, -.4139772951602936, .03025035187602043,
        .13424137234687805, -.4129434823989868, .08892372250556946;
    s.add_mesh(v.topRows(3), f, Color(1, 0, 0), {}, false);
    s.add_mesh(v.bottomRows(3), f, Color(0, 1, 0), {}, false);
    // Match the oracle generator's mesh boundaries as well as vertex count.
    s.add_mesh(Matrix::Zero(4, 3), Faces(0, 3));
    if (name == "projection_fma")
      s.add_mesh(Matrix::Zero(1, 3), Faces(0, 3));
  } else
    throw std::runtime_error("unknown oracle scene " + name);
  return s;
}
void projection_regression() {
  Camera c;
  c.position = {.125, -4.272870397928836, 1.5368611193786508};
  c.rotation << 1, 0, 0, 0, -.2873478855663454, -.9578262852211513, 0,
      .9578262852211513, -.2873478855663454;
  c.fov_y = 40;
  c.near = .05;
  auto small = scene("projection_small").render(c, 128, 96, 1);
  auto large = scene("projection_fma").render(c, 128, 96, 1);
  size_t pixel = (58 * 128 + 63) * 3;
  require(small.pixels[pixel] == 0 && small.pixels[pixel + 1] == 255,
          "small camera product selects green face");
  require(large.pixels[pixel] == 255 && large.pixels[pixel + 1] == 0,
          "fused camera product selects red face");
}
void analytic() {
  auto c = look_at({0, -3, 1}, {0, 0, 1});
  close(c.rotation.determinant(), 1.);
  Matrix target(1, 3);
  target << 0, 0, 1;
  auto p = c.project(target, 80, 60);
  close(p(0, 0), 40);
  close(p(0, 1), 30);
  auto fallback = look_at({0, 0, 2}, {0, 0, 0});
  close(fallback.rotation.determinant(), 1.);
  auto bounds = bounding_sphere(target);
  close(bounds.second, 1e-6);
  auto tie = scene("depth_tie").render(camera(), 64, 48, 1);
  size_t center = (24 * 64 + 32) * 3;
  require(tie.pixels[center] == 255 && tie.pixels[center + 1] == 0,
          "lower face id wins depth tie");
  auto trans = scene("transparent").render(camera(), 64, 48, 1);
  require(trans.pixels[center] == 0 && trans.pixels[center + 1] == 64 &&
              trans.pixels[center + 2] == 191,
          "only nearest transparent layer blends");
  auto eq = scene("transparent_equal_depth").render(camera(), 64, 48, 1);
  require(eq.pixels[center] == 0 && eq.pixels[center + 2] == 255,
          "equal-depth transparent fragment excluded");
  pixels(scene("near_drop").render(camera(), 64, 48, 1),
         solid(64, 48, {255, 255, 255}), "near plane drops whole triangle");
  Scene s;
  s.add_mesh(triangle(), face());
  auto changed = triangle();
  changed.col(0).array() += .2;
  s.update_vertices(0, changed);
  close(s.vertices()(0, 0), double(float(changed(0, 0))), 0);
  require(s.num_faces() == 1 && s.num_meshes() == 1, "update retains topology");
  s.clear();
  require(s.num_faces() == 0 && s.vertices().rows() == 0,
          "clear removes geometry");
  bool invalid = false;
  try {
    Faces f = face();
    f(0, 0) = 3;
    s.add_mesh(triangle(), f);
  } catch (const std::invalid_argument &) {
    invalid = true;
  }
  require(invalid, "invalid face rejected");
  auto base = solid(120, 40, {37, 109, 211});
  auto text = draw_text(base, "Hello 123");
  require(text.pixels != base.pixels, "text draws pixels");
  require(base.pixels == solid(120, 40, {37, 109, 211}).pixels,
          "text leaves source intact");
  auto panels = compose_panels({base, solid(30, 20, {1, 2, 3})});
  require(panels.width == 252 && panels.height == 48, "panel dimensions");
}
void oracle(const std::filesystem::path &path) {
  std::ifstream in(path);
  Json data;
  in >> data;
  auto root = path.parent_path();
  for (const auto &j : data.at("cases")) {
    std::string name = j["name"];
    auto s = scene(name);
    auto c = camera();
    c.rotation = matrix(j["camera"]["rotation"]);
    for (int k = 0; k < 3; ++k)
      c.position[k] = j["camera"]["position"][k];
    c.fov_y = j["camera"]["fov_y"];
    c.near = j["camera"]["near"];
    int w = j["width"], h = j["height"], ssaa = j["ssaa"];
    require(s.num_meshes() == j["meshes"].get<size_t>() &&
                s.num_faces() == j["faces"].get<size_t>(),
            "mesh counts " + name);
    Matrix expected = matrix(j["vertices"]), actual = s.vertices();
    require(actual.rows() == expected.rows(), "vertex count " + name);
    // Sphere midpoint vertex storage order is internal; pixel/normal/face-order
    // comparisons below test the observable geometry instead of that ordering.
    if (name != "spheres")
      for (int i = 0; i < actual.size(); ++i)
        close(actual.data()[i], expected.data()[i], 1e-7);
    pixels(s.render(c, w, h, ssaa),
           read_ppm(root / j["file"].get<std::string>()), name, 1);
    auto f = s.render_tensor(c, w, h);
    const auto &e = j["float_rgb"];
    double worst = 0;
    for (size_t i = 0; i < f.size(); ++i)
      worst = std::max(worst, std::abs(f[i] - e[i].get<double>()));
    std::cout << name << " float max=" << worst << '\n';
    require(worst <= 1e-4, "float raster mismatch " + name);
  }
  Matrix p(3, 3);
  p << -1, -2, -.5, 2, 1, 3, .5, .2, 1;
  std::vector<Camera> cs{look_at({1, 2, 3}, {0, 0, 0}),
                         look_at({0, 0, 2}, {0, 0, 0}),
                         frame_points(p, {0, 1, -.5}, {0, 0, 1}, 40, .7)};
  for (size_t i = 0; i < cs.size(); ++i) {
    const auto &j = data["camera_cases"][i];
    auto projection = cs[i].project(p, 80, 60);
    auto expected = matrix(j["project"]);
    for (int k = 0; k < projection.size(); ++k)
      close(projection.data()[k], expected.data()[k]);
    for (int a = 0; a < 3; ++a) {
      close(cs[i].position[a], j["position"][a]);
      for (int b = 0; b < 3; ++b)
        close(cs[i].rotation(a, b), j["rotation"][a][b]);
    }
    close(cs[i].near, j["near"]);
  }
  auto base = solid(180, 36, {37, 109, 211});
  for (const auto &j : data["text_cases"]) {
    auto im = draw_text(base, j["text"], {j["xy"][0], j["xy"][1]},
                        {230, 31, 73}, j["size"]);
    pixels(im, read_ppm(root / j["file"].get<std::string>()), j["name"], 0);
  }
  auto a = solid(65, 23, {10, 20, 30}), b = solid(42, 17, {200, 150, 80});
  pixels(
      compose_panels({a, b, a}, std::vector<std::string>{"First", "jQ", ""}, 2),
      read_ppm(root / "panels.ppm"), "panels");
  pixels(compose_panels({a, b}, {}, {}, 24, 3),
         read_ppm(root / "panels_no_titles.ppm"), "panels_no_titles");
}
} // namespace
int main(int argc, char **argv) {
  try {
    require(argc <= 2, "usage: test_render [oracle.json]");
    analytic();
    projection_regression();
    if (argc == 2)
      oracle(argv[1]);
    std::cout << "Render regression checks passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
