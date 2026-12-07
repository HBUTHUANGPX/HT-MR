#include "link_floor.hpp"
#include <filesystem>
#include <fstream>
#include <stdexcept>
using namespace htmr::emr;
int main(){
 const auto path=std::filesystem::temp_directory_path()/"htmr-emr-link-floor-test.urdf";
 {std::ofstream f(path);f<<R"(<robot name="test"><link name="base"/><link name="foot"/><joint name="fixed" type="fixed"><parent link="base"/><child link="foot"/><origin xyz="0 0 1"/></joint></robot>)";}
 const auto robot=RobotKinematics::from_urdf(path.string(),{});
 std::filesystem::remove(path);
 Eigen::VectorXd q(7);q<<0,0,0,1,0,0,0;
 const auto pose=robot.forward(q);
 std::vector<LinkFloorPoints> points{{"base",{{0,0,2},{1,0,0},{2,0,0}}},{"foot",{{0,0,-1},{0,0,1}}}};
 const auto r=link_point_floor(robot,pose,points,4,10.,123.,.1);
 if(r.rows.G.rows()!=4||r.selected[0]!=std::vector<int>({1,2})||r.selected[1]!=std::vector<int>({0,1}))throw std::runtime_error("shared minimum count / stable tie / link-major order");
 if(r.rows.h[0]!=-1.||r.rows.h[1]!=-1.||r.rows.h[2]!=-1.||r.rows.h[3]!=19.)throw std::runtime_error("world heights");
 for(int i=0;i<4;++i)if(r.rows.G(i,2)!=-1.||r.rows.penalty[i]!=123.)throw std::runtime_error("floor rows");
 bool failed=false;try{link_point_floor(robot,pose,{},4);}catch(const std::invalid_argument&){failed=true;}if(!failed)throw std::runtime_error("empty input");
}
