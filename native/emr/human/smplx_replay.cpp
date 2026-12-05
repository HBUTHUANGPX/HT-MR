#include "smplx.hpp"
#include <fstream>
#include <iostream>
#include <ATen/Parallel.h>
int main(int argc,char**argv){try{if(argc<4||argc>5)return 2;auto p=htmr::emr::read_smplx_npz(argv[1]);auto m=htmr::emr::smplx_motion(p,argv[2],argc==5?std::stoi(argv[4]):2048);std::ofstream f(argv[3],std::ios::binary);auto write=[&](double v){f.write(reinterpret_cast<const char*>(&v),8);};for(auto&v:m.rest_positions)for(auto x:v)write(x);write(m.rest_ground);for(size_t i=0;i<m.positions.size();++i){for(auto x:m.positions[i])write(x);for(int a=0;a<3;++a)for(int b=0;b<3;++b)write(m.rotations[i](a,b));}if(!f)throw std::runtime_error("SMPL-X output write failed");std::cout<<m.num_frames()<<" frames, "<<m.joint_names.size()<<" joints\n";}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
