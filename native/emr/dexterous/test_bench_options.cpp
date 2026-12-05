#include "bench_options.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::dexterous;
using V=umr::Value;
namespace {
BenchOptions parse(std::vector<std::string> words){words.insert(words.begin(),"test");std::vector<char*> argv;for(auto& s:words)argv.push_back(s.data());return parse_bench_options(argv.size(),argv.data());}
void check(bool p,const char* why){if(!p)throw std::runtime_error(why);}
template<class F>void rejects(F&& f){try{f();}catch(const std::invalid_argument&){return;}throw std::runtime_error("invalid options accepted");}
}
int main(){try{
  auto d=parse({});check(d.get("--dataset")=="grab"&&d.get("--robot")=="sharpa_wave","default dataset/robot");
  check(d.methods==std::vector<std::string>{"contact_frax"}&&d.sides==std::vector<std::string>{"right"},"default methods/sides");
  check(d.integer("--pair-rounds",-1)==0,"default single hand rounds");
  auto b=parse({"--object-parts","parts","--sides","left","right","--methods","contact_frax","contact_surface","contact_frax","interaction_mesh"});
  check(b.methods==std::vector<std::string>{"contact_frax","contact_surface","interaction_mesh"},"stable method deduplication");
  check(b.integer("--pair-rounds",-1)==2,"default surface pair rounds");
  check(parse({"--dataset=oakink2"}).sides==std::vector<std::string>{"right","left"},"OakInk2 default sides");
  rejects([]{parse({"--methods","interaction_mesh"});});rejects([]{parse({"--max-frames","abc"});});
  rejects([]{parse({"--dataset","arctic","--fix-penetration"});});rejects([]{parse({"--pair-rounds","2","--anchor-source","keypoints"});});
  rejects([]{parse({"--sides","both"});});rejects([]{parse({"--unknown","1"});});
  check(bench_sha1("abc")=="a9993e364706816aba3e25717850c26c9cd0d89d","SHA-1");
  auto v=umr::parse_json(R"({"z":1000000000.0,"a":[0.00001,0.0001,1.0,-0.0]})");
  check(bench_json(v,true)==R"({"a": [1e-05, 0.0001, 1.0, -0.0], "z": 1000000000.0})","Python canonical settings JSON");
  check(bench_label("s1/cup_drink_1.npz")=="s1_cup_drink_1","clip labels");
  std::cout<<"dexterous CLI options, defaults, deduplication, validation and settings hashing passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
