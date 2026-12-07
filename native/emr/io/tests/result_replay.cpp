#include "result.hpp"
#include <iostream>
int main(int argc,char**argv){try{if(argc!=3)throw std::runtime_error("usage: result-replay input.npz output.npz");htmr::emr::LocomotionResult::load(argv[1]).save(argv[2]);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
