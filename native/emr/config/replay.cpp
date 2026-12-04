#include "config.hpp"
#include <iostream>
int main(int argc,char**argv){try{if(argc!=3)return 2;std::cout<<htmr::emr::load_locomotion_config(argv[2],argv[1]).json()<<'\n';}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
