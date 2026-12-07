#pragma once
#include "emr/dexterous/production_geometry.hpp"
#include <nlohmann/json.hpp>
namespace htmr::emr::setup {
int derive_dex5_main(int, char **);
namespace dex5_detail {
using Json = nlohmann::ordered_json;
HandPoints remove_close(const HandPoints &, double radius);
HandMesh convex_shell(const HandPoints &);
HandMesh slab_union(const HandMesh &, int axis = 1, double slab = .005,
                    double pad = .001);
Eigen::Vector3d tip_offset(const HandMesh &);
HandMesh fingertip_cap(const HandMesh &);
double volume(const HandMesh &);
double area(const HandMesh &);
void write_stl(const std::filesystem::path &, const HandMesh &);
Json derive(const std::string &side, const std::filesystem::path &src,
            const std::filesystem::path &dst,
            const std::filesystem::path &assets);
} // namespace dex5_detail
} // namespace htmr::emr::setup
