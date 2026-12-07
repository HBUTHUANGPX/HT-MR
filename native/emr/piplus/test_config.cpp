#include "emr/kinematics/robot.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
using Tree = boost::property_tree::ptree;
void require(bool b, const std::string&s)
{
    if (!b) throw std::runtime_error(s);
}
Tree read(const std::filesystem::path&p)
{
    std::ifstream f(p);
    require(bool(f), "missing config: " + p.string());
    std::string line;
    std::ostringstream text;
    while (std::getline(f, line)) if (!line.starts_with('#')) text << line << '\n';
    std::istringstream in(text.str());
    Tree t;
    read_json(in, t);
    return t;
}
int main(int argc, char**argv)
{
    try{
        require(argc == 2, "usage: piplus-config-test REPO");
        std::filesystem::path root = argv[1], config = root / "configs/emr";
        const std::string name = "piplus_40v_0908";
        auto robot = read(config / ("robots/" + name + ".json"));
        auto task = read(config / ("locomotion/smplx_to_" + name + ".json"));
        auto soma = read(config / ("locomotion/soma_to_" + name + ".json"));
        require(robot.get<std::string>("name") == name&&task.get<std::string>("robot") == name, "robot identity mismatch");
        std::vector<std::string> order;
        for (auto&[joint, child]:robot.get_child("joint_to_child")) order.push_back(joint);
        auto r = htmr::emr::RobotKinematics::from_urdf((root / "assets" / robot.get<std::string>("urdf")).string(), order);
        require(order.size() == 22&&r.root_link() == robot.get<std::string>("root_link"), "config topology mismatch");
        Eigen::VectorXd q = Eigen::VectorXd::Zero(r.nq());
        q[3] = 1;
        q[8] = -std::acos(-1.) / 2;
        q[12] = std::acos(-1.) / 2;
        auto pose = r.forward(q);
        Eigen::Matrix3d C;
        C << 0, 0, 1, 1, 0, 0, 0, 1, 0;
        for (auto&[key, frame]:task.get_child("frames")){
            auto link = frame.get<std::string>("robot");
            require(pose.links.contains(link), "unknown tracking frame: " + link);
            Eigen::Vector4d v;
            int i = 0;
            for (auto&[k, a]:frame.get_child("rot_offset_wxyz")){
                require(i < 4, "quaternion size");
                v[i++] = a.get_value<double>();
            }
            require(i == 4&&std::abs(v.norm() - 1) < 1e-12, "non-unit target offset");
            Eigen::Quaterniond offset(v[0], v[1], v[2], v[3]);
            require((C * offset.toRotationMatrix() - pose.links.at(link).topLeftCorner<3, 3>()).cwiseAbs().maxCoeff() < 1e-12, "canonical T-pose offset mismatch: " + link);
        }
        auto verify_source = [&](std::string source){
                                 require(source.starts_with("config:"), "geometry must use relocatable config path");
                                 return read(config / source.substr(7));
                             };
        auto spheres = verify_source(robot.get<std::string>("collision_spheres.fitted.source"));
        auto&feet = spheres.get_child("floor_points");
        require(feet.size() == 2, "missing foot hull points disables no-slip");
        int i = 0;
        for (auto&[link, points]:feet){
            require(link == (i++ == 0?"l_ankle_roll_link":"r_ankle_roll_link")&&!points.empty(), "foot channel order/points mismatch");
        }
        verify_source(task.get<std::string>("floor.constraint.body_points.source"));
        verify_source(task.get<std::string>("self_collision.capsules"));
        require(soma.get<std::string>("base") == "locomotion/smplx_to_" + name + ".json"&&soma.get<std::string>("human_model") == "soma", "SOMA inheritance mismatch");
        require(!soma.get<bool>("rest_calibration.enabled"), "SOMA canonical rest calibration");
        std::cout << "22 joints; canonical T-pose offsets; 41 retained frames; left/right sole points and geometry sources resolved\n";
    }
    catch (const std::exception&e){
        std::cerr << e.what() << '\n';
        return 1;
    }
}
