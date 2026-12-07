#include "emr/kinematics/robot.hpp"
#include <mujoco/mujoco.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <iomanip>
#include <memory>
#include <random>
#include <stdexcept>
#include <vector>

void require(bool ok, const std::string& message)
{
    if (!ok) throw std::runtime_error(message);
}
int main(int argc, char**argv)
{
    try{
        require(argc == 3, "usage: test-piplus-fk ORIGINAL.xml DERIVED.urdf");
        require(std::filesystem::is_regular_file(argv[2]), "PiPlus URDF is missing");
        require(mj_version() == mjVERSION_HEADER, "MuJoCo header/runtime version mismatch");
        char error[2048]{};
        std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
        require(bool(m), error);
        require(m->nbody == 42 && m->nq == 29 && m->nv == 28 && m->njnt == 23, "unexpected PiPlus22 model dimensions");
        std::vector<std::string> names;
        std::vector<int> joints;
        for (int j = 0; j < m->njnt; ++j) if (m->jnt_type[j] != mjJNT_FREE){
                require(m->jnt_type[j] == mjJNT_HINGE, "expected hinge");
                names.emplace_back(mj_id2name(m.get(), mjOBJ_JOINT, j));
                joints.push_back(j);
            }
        auto r = htmr::emr::RobotKinematics::from_urdf(argv[2], names);
        require(r.root_link() == "base_link" && r.nq() == 29 && r.nv() == 28 && r.joints().size() == 40, "URDF topology mismatch");
        for (int i = 0; i < 22; ++i){
            int j = joints[i];
            require(m->jnt_qposadr[j] == 7 + i, "joint order mismatch");
            require(r.lower_limits()[i] == m->jnt_range[2 * j] && r.upper_limits()[i] == m->jnt_range[2 * j + 1], "joint limit mismatch: " + names[i]);
        }
        std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
        double worst = 0;
        std::string worst_body;
        int cases = 0;
        size_t comparisons = 0;
        auto check = [&](const Eigen::VectorXd&q){
                         std::copy(q.data(), q.data() + q.size(), d->qpos);
                         mj_forward(m.get(), d.get());
                         auto pose = r.forward(q);
                         require(pose.links.values.size() == 41, "URDF must retain all 41 named bodies");
                         for (int b = 1; b < m->nbody; ++b){
                             std::string name = mj_id2name(m.get(), mjOBJ_BODY, b);
                             auto&t = pose.links.at(name);
                             for (int row = 0; row < 3; ++row) for (int col = 0; col < 4; ++col){
                                     double ref = col == 3?d->xpos[3 * b + row]:d->xmat[9 * b + 3 * row + col];
                                     double diff = std::abs(t(row, col) - ref);
                                     require(std::isfinite(t(row, col))&&std::isfinite(ref), "nonfinite FK");
                                     if (diff > worst){
                                         worst = diff;
                                         worst_body = name;
                                     }
                                     ++comparisons;
                                     require(diff < 1e-12, "FK mismatch body=" + name + " case=" + std::to_string(cases));
                                 }
                         }
                         ++cases;
                     };
        Eigen::VectorXd q = Eigen::VectorXd::Zero(29);
        q[2] = .385;
        q[3] = 1;
        check(q);
        q[8] = -std::acos(-1.) / 2;
        q[12] = std::acos(-1.) / 2;
        check(q);
        q.tail(22).setZero();
        for (int i = 0; i < 22; ++i) for (double value:{r.lower_limits()[i], r.upper_limits()[i], .5 * (r.lower_limits()[i] + r.upper_limits()[i])}){
                q[7 + i] = value;
                check(q);
                q[7 + i] = 0;
            }
        q.tail(22) = r.lower_limits();
        check(q);
        q.tail(22) = r.upper_limits();
        check(q);
        std::mt19937_64 gen(260908);
        std::uniform_real_distribution<double> u(0., 1.);
        for (int sample = 0; sample < 2048; ++sample){
            for (int k = 0; k < 3; ++k) q[k] = 4 * u(gen) - 2;
            Eigen::Quaterniond rotation(2 * u(gen) - 1, 2 * u(gen) - 1, 2 * u(gen) - 1, 2 * u(gen) - 1);
            rotation.normalize();
            q.segment<4>(3) << rotation.w(), rotation.x(), rotation.y(), rotation.z();
            for (int i = 0; i < 22; ++i) q[7 + i] = r.lower_limits()[i] + u(gen) * (r.upper_limits()[i] - r.lower_limits()[i]);
            check(q);
        }
        std::cout << std::setprecision(17) << "{\"cases\":" << cases << ",\"bodies\":41,\"scalar_comparisons\":" << comparisons << ",\"max_abs_error\":" << worst << ",\"worst_body\":\"" << worst_body << "\",\"threshold\":1e-12}\n";
    }
    catch (const std::exception&e){
        std::cerr << e.what() << '\n';
        return 1;
    }
}
