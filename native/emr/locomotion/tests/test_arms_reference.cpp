#include "arms.hpp"
#include <filesystem>
#include <fstream>
#include <cstring>
#include <stdexcept>
int main(int argc,char**argv){if(argc!=2)return 2;auto root=std::filesystem::path(argv[1]);std::ifstream input(root/"arms-input.bin",std::ios::binary),expected(root/"arms-expected.bin",std::ios::binary);std::vector<htmr::emr::ArmFrame>a(100);for(auto&f:a){for(auto*m:{&f.shoulder_rotation,&f.elbow_rotation})for(int i=0;i<3;++i)for(int j=0;j<3;++j)input.read(reinterpret_cast<char*>(&(*m)(i,j)),8);for(auto*p:{&f.shoulder,&f.elbow,&f.wrist})for(auto&x:*p)input.read(reinterpret_cast<char*>(&x),8);}if(!input||input.peek()!=EOF)throw std::runtime_error("arm input fixture");auto out=htmr::emr::bone_arm_rotations(a);for(auto&[u,v]:out)for(auto*m:{&u,&v})for(int i=0;i<3;++i)for(int j=0;j<3;++j){double e;expected.read(reinterpret_cast<char*>(&e),8);if(!expected||std::memcmp(&e,&(*m)(i,j),8))throw std::runtime_error("arm exact reference");}if(expected.peek()!=EOF)throw std::runtime_error("arm reference tail");}
