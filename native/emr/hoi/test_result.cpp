#include "hoi_result.hpp"
#include <fstream>
#include <iostream>
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{if(argc!=2)throw std::runtime_error("output dir");HoiResult r;r.robot="unitree_g1_sharpa_wave";r.clip="synthetic";r.joint_names={"joint"};r.q=Matrix::Zero(3,8);r.q.col(3).setOnes();r.object_poses.assign(3,Pose::Identity());r.object_poses[2](0,3)=.25;r.frames={2,4,6};r.table_poses=r.object_poses;
 auto p=save_hoi_result(argv[1],r);auto arrays=umr::load_cache(p);if(arrays.size()!=5)throw std::runtime_error("HOI NPZ schema");for(auto&[name,a]:arrays){if(name=="q"&&a.shape!=std::vector<size_t>{3,8})throw std::runtime_error("q shape");if(name=="part_poses"&&a.shape!=std::vector<size_t>{3,1,4,4})throw std::runtime_error("part shape");}
 std::ifstream f(p.parent_path()/"synthetic.json");auto v=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));if(v.entries.size()!=12||v.find("format")->text!="emr_hoi_result_v1"||v.find("part_names")->items[0].text!="object")throw std::runtime_error("HOI JSON schema");
 r.meta.set("bad",umr::Value::string("/absolute/path"));bool rejected=false;try{save_hoi_result(argv[1],r);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("absolute metadata accepted");r.meta=umr::Value::object();r.frames.pop_back();rejected=false;try{save_hoi_result(argv[1],r);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("truncated source frames accepted");
 std::cout<<"HOI output schema, shapes and validation passed\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
