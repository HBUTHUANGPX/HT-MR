#include "step.hpp"
#include "robot.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>

template<class T> T read(std::istream& in) {
  T value; in.read(reinterpret_cast<char*>(&value), sizeof(value));
  if (!in) throw std::runtime_error("truncated integration-context fixture");
  return value;
}
int main(int argc, char** argv) { try {
  using namespace htmr::emr;
  if (argc != 4) return 2;
  std::ifstream input(argv[1], std::ios::binary), matrices(argv[2], std::ios::binary);
  const auto cases=read<uint64_t>(input), nq=read<uint64_t>(input), nv=read<uint64_t>(input), outputs=read<uint64_t>(input);
  if (nq!=36 || nv!=35 || outputs!=40 || read<uint64_t>(matrices)!=cases || read<uint64_t>(matrices)!=3 || read<uint64_t>(matrices)!=4)
    throw std::runtime_error("invalid integration-context fixture dimensions");
  const std::filesystem::path fixtures=argv[3];
  std::ifstream names_file(fixtures/"joint_order.txt"); std::vector<std::string> names;
  for (std::string name; std::getline(names_file,name);) if (!name.empty()) names.push_back(name);
  const auto robot=RobotKinematics::from_urdf((fixtures/"g1_29dof_rev_1_0.urdf").string(),names);
  std::array<size_t,4> values{}, different{};
  const std::array<const char*,4> labels{"stored_q","fk_quaternion","root_transform","legacy_q"};
  auto check=[&](int field,double actual,double expected){++values[field];if(std::memcmp(&actual,&expected,sizeof(double)))++different[field];};
  for (uint64_t i=0;i<cases;++i) {
    Eigen::VectorXd q(nq),v(nv); for(double& x:q)x=read<double>(input);for(double& x:v)x=read<double>(input);
    const double dt=read<double>(input);
    const auto context=integrate_quaternion_base_context(q,v,dt);
    const auto& stored=context.q;
    const auto& fk=context.fk_quaternion;
    const auto pose=robot.forward_with_root_quaternion(stored,fk);
    const auto legacy=integrate_quaternion_base(q,v,dt);
    for(int k=0;k<36;++k){const double expected=read<double>(input);check(0,stored[k],expected);check(3,legacy[k],expected);}
    for(int k=0;k<4;++k)check(1,fk[k],read<double>(input));
    const auto& root=pose.links.at(robot.root_link());
    for(int row=0;row<3;++row)for(int col=0;col<4;++col)check(2,root(row,col),read<double>(matrices));
  }
  if(input.peek()!=std::char_traits<char>::eof() || matrices.peek()!=std::char_traits<char>::eof())throw std::runtime_error("trailing fixture data");
  size_t total=0;for(int field=0;field<4;++field){std::cout<<labels[field]<<" values="<<values[field]<<" different="<<different[field]<<'\n';total+=different[field];}
  return total?1:0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;} }
