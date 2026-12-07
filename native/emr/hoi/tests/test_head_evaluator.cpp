#include "head_evaluator.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <mujoco/mujoco.h>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("original evaluator fixture required");
    nlohmann::json ref;
    std::ifstream(argv[1]) >> ref;
    if (ref.contains("config")) {
      auto robot = compose_hoi_robot(ref["config"].get<std::string>(),
                                     ref["config_root"].get<std::string>(),
                                     ref["assets_root"].get<std::string>());
      auto e =
          compose_head_evaluator(ref["config_root"].get<std::string>(),
                                 ref["assets_root"].get<std::string>(), robot);
      const auto &m = e.model();
      size_t count = 0;
      if (m.nq != ref["nq"] || m.nv != ref["nv"] ||
          e.collision_geoms() != ref["collision"].get<std::vector<int>>() ||
          e.visual_geoms() != ref["visual"].get<std::vector<int>>() ||
          e.supplement_geoms() != ref["supplement"].get<std::vector<int>>())
        throw std::runtime_error("combined evaluator dimensions/geoms");
      auto check = [&](const std::string &key, const auto *data,
                       const nlohmann::json &expected) {
        std::vector<double> values;
        for (auto &row : expected)
          if (row.is_array())
            for (auto &v : row)
              values.push_back(v.get<double>());
          else
            values.push_back(row.get<double>());
        size_t bad = 0;
        for (size_t i = 0; i < values.size(); ++i) {
          ++count;
          if (std::bit_cast<uint64_t>(double(data[i])) !=
              std::bit_cast<uint64_t>(values[i])) {
            if (bad++ < 3)
              std::cerr << key << "[" << i << "] " << std::hexfloat
                        << double(data[i]) << " expected " << values[i]
                        << std::defaultfloat << "\n";
          }
        }
        if (bad)
          throw std::runtime_error(key + " mismatches " + std::to_string(bad));
      };
#define CHECK_MODEL(n) check(#n, m.n, ref["arrays"][#n])
      CHECK_MODEL(body_pos);
      CHECK_MODEL(body_quat);
      CHECK_MODEL(body_ipos);
      CHECK_MODEL(body_iquat);
      CHECK_MODEL(body_inertia);
      CHECK_MODEL(body_mass);
      CHECK_MODEL(jnt_pos);
      CHECK_MODEL(jnt_axis);
      CHECK_MODEL(jnt_range);
      CHECK_MODEL(geom_pos);
      CHECK_MODEL(geom_quat);
      CHECK_MODEL(geom_size);
      CHECK_MODEL(mesh_vert);
      CHECK_MODEL(mesh_face);
      CHECK_MODEL(mesh_pos);
      CHECK_MODEL(mesh_quat);
      CHECK_MODEL(mesh_scale);
      CHECK_MODEL(qpos0);
#undef CHECK_MODEL
      std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(&m),
                                                          mj_deleteData);
      for (auto &frame : ref["frames"]) {
        auto q = frame["qpos"].get<std::vector<double>>();
        std::copy(q.begin(), q.end(), d->qpos);
        mj_forward(&m, d.get());
        check("xpos", d->xpos, frame["xpos"]);
        check("xquat", d->xquat, frame["xquat"]);
        check("geom_xpos", d->geom_xpos, frame["geom_xpos"]);
        check("geom_xmat", d->geom_xmat, frame["geom_xmat"]);
      }
      std::cout << count << " combined evaluator scalars byte exact\n";
      return 0;
    }
    size_t count = 0;
    for (auto &c : ref["cases"]) {
      auto cfg = umr::parse_json(
          std::string(
              "{\"root_link\":\"torso_link\",\"evaluation\":{\"geometry\":\"") +
          c["mode"].get<std::string>() + "\"}}");
      auto e = load_head_evaluator(ref["model"].get<std::string>(), cfg);
      auto &m = e.model();
      if (m.nq != c["nq"] || m.nv != c["nv"] ||
          e.collision_geoms() != c["collision"].get<std::vector<int>>() ||
          e.visual_geoms() != c["visual"].get<std::vector<int>>() ||
          e.supplement_geoms() != c["supplement"].get<std::vector<int>>())
        throw std::runtime_error(
            "evaluation compiled model/ordered geometry differs");
      auto check = [&](double a, double b) {
        ++count;
        if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b))
          throw std::runtime_error("evaluation numeric mismatch");
      };
      for (int g = 0; g < m.ngeom; ++g) {
        for (int k = 0; k < 3; ++k)
          check(m.geom_pos[3 * g + k], c["geom_pos"][g][k]);
        for (int k = 0; k < 4; ++k)
          check(m.geom_quat[4 * g + k], c["geom_quat"][g][k]);
      }
      for (int i = 0; i < m.nmeshvert; ++i)
        for (int k = 0; k < 3; ++k)
          check(m.mesh_vert[3 * i + k], c["mesh_vert"][i][k]);
      auto expected_order = e.collision_geoms();
      expected_order.insert(expected_order.end(), e.supplement_geoms().begin(),
                            e.supplement_geoms().end());
      std::sort(expected_order.begin(), expected_order.end());
      expected_order.insert(expected_order.end(), e.visual_geoms().begin(),
                            e.visual_geoms().end());
      if (e.ordered_head_geoms() != expected_order)
        throw std::runtime_error("head geometry order");
      bool rejected = false;
      try {
        e.require_head("torso_link", "missing_head", StandardHead{});
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error("missing enabled head silently accepted");
    }
    std::cout << count << " evaluator scalars byte exact\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
