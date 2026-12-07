#include "smoothing.hpp"
#include <filesystem>
#include <fstream>
#include <cstring>
#include <stdexcept>
int main(int argc,char**argv){if(argc!=2)return 2;auto root=std::filesystem::path(argv[1]);std::ifstream input(root/"smooth-input.bin",std::ios::binary),expected(root/"smooth-expected.bin",std::ios::binary);Eigen::MatrixXd x(100,35);for(int i=0;i<100;++i)for(int j=0;j<35;++j)input.read(reinterpret_cast<char*>(&x(i,j)),8);if(!input||input.peek()!=EOF)throw std::runtime_error("smoothing input fixture shape");auto out=htmr::emr::smooth_poses(x,1./30.,.02,.03);for(int i=0;i<100;++i)for(int j=0;j<35;++j){double value;expected.read(reinterpret_cast<char*>(&value),8);if(!expected||std::memcmp(&value,&out(i,j),8))throw std::runtime_error("smoothing strict reference");}if(expected.peek()!=EOF)throw std::runtime_error("smoothing reference tail");}
