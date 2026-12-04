#include "pipeline.hpp"
#include "../config/config.hpp"
#include "soma.hpp"
#include <cstring>
#include <fstream>
#include <stdexcept>

int main(int argc,char**argv){
 using namespace htmr::emr;
 if(argc!=2)return 2;
 const std::filesystem::path root=argv[1];
 std::ifstream config_file(root/"configs/emr/robots/unitree_g1.json");
 const auto robot=umr::parse_json(std::string(std::istreambuf_iterator<char>(config_file),{}));
 std::vector<std::string> names;
 for(const auto&[name,value]:robot.find("joint_to_child")->entries)names.push_back(name);
 const auto r=RobotKinematics::from_urdf((root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf").string(),names);
 const auto config=load_locomotion_config("locomotion/soma_to_unitree_g1.json",root/"configs/emr");
 const auto motion=load_prepared_soma_npz(root/"native/emr/human/fixtures/soma-random.npz");
 const auto geometry=resolve_geometry_assets(r,config,robot,root/"configs/emr");
 const auto settings=configure_engine(r,config,robot,motion.fps,geometry);
 const auto options=configure_human_frames(motion,r,config,robot,settings);
 const auto frames=frames_from_human(motion,options);
 std::ifstream expected(root/"native/emr/tests/fixtures/targets-expected.bin",std::ios::binary);
 std::size_t count=0;
 auto check=[&](double actual){double value;expected.read(reinterpret_cast<char*>(&value),sizeof(value));
  if(!expected||std::memcmp(&actual,&value,sizeof(value)))throw std::runtime_error("target reference mismatch at double "+std::to_string(count));
  ++count;};
 for(const auto&frame:frames){
  for(const auto&target:frame.targets){for(double value:target.position)check(value);for(int i=0;i<3;++i)for(int j=0;j<3;++j)check(target.rotation(i,j));}
  for(double value:frame.contact)check(value);
  if(frame.root_velocity)for(double value:*frame.root_velocity)check(value);
 }
 if(frames.size()!=100||count!=17300||expected.peek()!=EOF)throw std::runtime_error("target reference dimensions");
}
