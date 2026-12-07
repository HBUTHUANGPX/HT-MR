// Deliberately restricted exporter for the pinned PiPlus 40V 260908 asset.
// FK is validated independently against the original MJCF by test_fk.cpp.
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
using Node = boost::property_tree::ptree;
std::string attr(const Node& n, const std::string& k, const std::string& fallback = "")
{
    return n.get<std::string>("<xmlattr>." + k, fallback);
}
Eigen::Vector3d xyz(const std::string&s)
{
    Eigen::Vector3d v;
    std::istringstream in(s);
    if (!(in >> v.x() >> v.y() >> v.z())) throw std::runtime_error("invalid xyz");
    return v;
}
Eigen::Quaterniond quat(const Node&n)
{
    std::istringstream in(attr(n, "quat", "1 0 0 0"));
    double w, x, y, z;
    if (!(in >> w >> x >> y >> z)) throw std::runtime_error("invalid quaternion");
    Eigen::Quaterniond q(w, x, y, z);
    if (q.norm() == 0) throw std::runtime_error("zero quaternion");
    return q.normalized();
}
std::string triple(const Eigen::Vector3d&v)
{
    std::ostringstream o;
    o << std::setprecision(17) << v.x() << ' ' << v.y() << ' ' << v.z();
    return o.str();
}
std::string rpy(const Eigen::Quaterniond&q)
{
    auto r = q.toRotationMatrix();
    double pitch = std::atan2(-r(2, 0), std::hypot(r(0, 0), r(1, 0)));
    return triple({std::atan2(r(2, 1), r(2, 2)), pitch, std::atan2(r(1, 0), r(0, 0))});
}
void require(bool ok, const std::string&s)
{
    if (!ok) throw std::runtime_error(s);
}
int main(int argc, char**argv)
{
    try{
        require(argc == 3, "usage: export-piplus ORIGINAL.xml OUTPUT.urdf");
        Node doc;
        read_xml(argv[1], doc);
        auto&m = doc.get_child("mujoco");
        require(attr(m, "model") == "PiPlus_S_12L8A0G2H0W_LSE_ZedMini_40V_260908", "unexpected model");
        require(attr(m.get_child("compiler"), "angle") == "radian" && attr(m.get_child("compiler"), "meshdir") == "meshes", "unexpected compiler conventions");
        require(!m.get_child_optional("default")&&!m.get_child_optional("include"), "defaults/includes are unsupported");
        std::map<std::string, std::string> meshes;
        for (auto&[tag, node]:m) if (tag == "asset") for (auto&[kind, a]:node) if (kind == "mesh"){
                        auto file = attr(a, "file");
                        require(attr(a, "scale", "1 1 1") == "1 1 1"&&std::filesystem::path(file).filename() == file, "unexpected mesh transform/path");
                        meshes.emplace(attr(a, "name"), file);
                    }
        std::ostringstream out;
        out << std::setprecision(17) << "<?xml version=\"1.0\"?>\n<!-- Generated from piplus_40v_260908_no_hyperextension.xml by native/emr/piplus/export_urdf.cpp.\n     Floating base is provided by EMR; base height 0.385 belongs in config.\n     Velocity 14.9 rad/s is an explicit retargeting policy, not a manufacturer rating. -->\n<robot name=\"piplus_40v_0908\">\n";
        int bodies = 0, hinges = 0;
        std::map<std::string, bool> seen;
        auto body = [&](auto&& self, const Node&b, const std::string&parent)->void {
                        auto name = attr(b, "name");
                        require(!name.empty()&&seen.emplace(name, true).second, "duplicate/unnamed body");
                        ++bodies;
                        require(attr(b, "quat", "1 0 0 0") == "1 0 0 0"&&attr(b, "euler").empty()&&attr(b, "axisangle").empty(), "rotated body unsupported in this asset exporter");
                        const Node*j = nullptr;
                        for (auto&[tag, n]:b) if (tag == "joint"){
                                require(!j, "multiple body joints unsupported");
                                j = &n;
                            }
                        if (parent.empty()){
                            require(name == "base_link"&&j&&attr(*j, "type") == "free"&&attr(b, "pos") == "0 0 0.385", "unexpected floating root");
                        }
                        else {
                            auto type = j?"revolute":"fixed";
                            std::string joint = j?attr(*j, "name"):name + "_fixed_joint";
                            out << "  <joint name=\"" << joint << "\" type=\"" << type << "\">\n    <parent link=\"" << parent << "\"/><child link=\"" << name << "\"/>\n    <origin xyz=\"" << attr(b, "pos", "0 0 0") << "\" rpy=\"0 0 0\"/>\n";
                            if (j){
                                ++hinges;
                                require(attr(*j, "type", "hinge") == "hinge"&&attr(*j, "pos", "0 0 0") == "0 0 0"&&attr(*j, "ref", "0") == "0", "unsupported hinge semantics");
                                double lo, hi;
                                std::istringstream range(attr(*j, "range"));
                                require(bool(range >> lo >> hi), "missing hinge range");
                                double effort_lo, effort_hi;
                                std::istringstream effort(attr(*j, "actuatorfrcrange"));
                                require(bool(effort >> effort_lo >> effort_hi), "missing effort range");
                                out << "    <axis xyz=\"" << attr(*j, "axis") << "\"/><limit lower=\"" << lo << "\" upper=\"" << hi << "\" effort=\"" << std::max(std::abs(effort_lo), std::abs(effort_hi)) << "\" velocity=\"14.9\"/>\n    <dynamics damping=\"" << attr(*j, "damping", "0") << "\"/>\n";
                            }
                            out << "  </joint>\n";
                        }
                        out << "  <link name=\"" << name << "\">\n";
                        if (auto inertia = b.get_child_optional("inertial")){
                            auto R = quat(*inertia).toRotationMatrix();
                            Eigen::Matrix3d I = R * xyz(attr(*inertia, "diaginertia")).asDiagonal() * R.transpose();
                            out << "    <inertial><origin xyz=\"" << attr(*inertia, "pos", "0 0 0") << "\" rpy=\"0 0 0\"/><mass value=\"" << attr(*inertia, "mass") << "\"/><inertia ixx=\"" << I(0, 0) << "\" ixy=\"" << I(0, 1) << "\" ixz=\"" << I(0, 2) << "\" iyy=\"" << I(1, 1) << "\" iyz=\"" << I(1, 2) << "\" izz=\"" << I(2, 2) << "\"/></inertial>\n";
                        }
                        int index = 0;
                        for (auto&[tag, g]:b) if (tag == "geom"){
                                auto type = attr(g, "type", "sphere");
                                auto pos = xyz(attr(g, "pos", "0 0 0"));
                                auto q = quat(g);
                                int id = index++;
                                if (type == "mesh"){
                                    require(attr(g, "contype") == "0"&&attr(g, "conaffinity") == "0", "unexpected collision mesh");
                                    out << "    <visual><origin xyz=\"" << triple(pos) << "\" rpy=\"" << rpy(q) << "\"/><geometry><mesh filename=\"meshes/" << meshes.at(attr(g, "mesh")) << "\" scale=\"1 1 1\"/></geometry><material name=\"" << name << "_material\"><color rgba=\"" << attr(g, "rgba", "0.75 0.75 0.75 1") << "\"/></material></visual>\n";
                                    continue;
                                }
                                std::istringstream sizes(attr(g, "size"));
                                double x = 0, y = 0, z = 0;
                                sizes >> x >> y >> z;
                                auto collision = [&](const Eigen::Vector3d&p, const std::string&geometry, const std::string&suffix){
                                                     out << "    <collision name=\"" << name << "_" << id << suffix << "\"><origin xyz=\"" << triple(p) << "\" rpy=\"" << rpy(q) << "\"/><geometry>" << geometry << "</geometry></collision>\n";
                                                 };
                                auto scalar = [](double v){
                                                  std::ostringstream s;
                                                  s << std::setprecision(17) << v;
                                                  return s.str();
                                              };
                                if (type == "box") collision(pos, "<box size=\"" + triple({2 * x, 2 * y, 2 * z}) + "\"/>", "");
                                else if (type == "sphere") collision(pos, "<sphere radius=\"" + scalar(x) + "\"/>", "");
                                else if (type == "capsule"){
                                    collision(pos, "<cylinder radius=\"" + scalar(x) + "\" length=\"" + scalar(2 * y) + "\"/>", "_cylinder");
                                    for (int sign:{-1, 1}) collision(pos + q * Eigen::Vector3d(0, 0, sign * y), "<sphere radius=\"" + scalar(x) + "\"/>", sign < 0?"_minus":"_plus");
                                }
                                else throw std::runtime_error("unsupported geom " + type);
                            }out << "  </link>\n";
                        for (auto&[tag, n]:b) if (tag == "body") self(self, n, name);
                    };
        for (auto&[tag, w]:m) if (tag == "worldbody") for (auto&[kind, b]:w) if (kind == "body") body(body, b, "");
        require(bodies == 41&&hinges == 22&&meshes.size() == 27, "asset counts changed");
        out << "</robot>\n";
        std::ofstream file(argv[2]);
        require(bool(file), "cannot write URDF");
        file << out.str();
        file.close();
        require(bool(file), "URDF write failed");
        std::cout << "exported 41 bodies, 22 hinges, 27 meshes\n";
    }
    catch (const std::exception&e){
        std::cerr << e.what() << '\n';
        return 1;
    }
}
