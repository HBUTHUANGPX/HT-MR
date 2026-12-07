#include "soma.hpp"
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){try{if(argc!=2)return 2;auto m=htmr::emr::load_prepared_soma_npz(argv[1]);std::cout<<std::setprecision(17);for(size_t i=0;i<m.positions.size();++i){for(auto x:m.positions[i])std::cout<<x<<' ';for(int r=0;r<3;++r)for(int c=0;c<3;++c)std::cout<<m.rotations[i](r,c)<<' ';std::cout<<'\n';}}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
