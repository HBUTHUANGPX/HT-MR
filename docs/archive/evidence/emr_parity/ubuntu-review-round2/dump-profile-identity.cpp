#include "config.hpp"
#include <iostream>
#include <fstream>
int main(int argc,char**argv){
 auto root=std::filesystem::path(argv[1]);
 for(auto name:{"smplx","soma"}){
  auto v=htmr::emr::load_locomotion_config(root/"locomotion"/(std::string(name)+"_to_unitree_g1.json"),root);v.set("path",umr::Value{});std::cout<<v.json()<<'\n';
 }
 std::ifstream f(root/"robots/unitree_g1.json");std::cout<<umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{})).json()<<'\n';
}
