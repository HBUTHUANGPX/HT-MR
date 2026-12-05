#include "head_asset.hpp"
#include "reference_comparison.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace htmr::emr::hoi;
using Json=nlohmann::json;
Matrix matrix(const Json&j){Matrix out(j.size(),j[0].size());for(int r=0;r<out.rows();++r)for(int c=0;c<out.cols();++c)out(r,c)=j[r][c];return out;}
Vec3 vector(const Json&j){return {j[0].get<double>(),j[1].get<double>(),j[2].get<double>()};}
int main(int argc,char**argv){try{
  if(argc!=3 && argc!=4)throw std::runtime_error("usage: test_real_head model.npz reference.json [--exact]");
  bool exact=argc==4;if(exact && std::string(argv[3])!="--exact")throw std::runtime_error("unknown mode");
  std::ifstream input(argv[2]);Json j;input>>j;
  const auto asset=load_neutral_head(argv[1]);test::Comparison stats;bool tolerance_ok=true;
  auto check=[&](double a,double e,const std::string&label){const auto before=stats.differing_values;stats.observe(a,e);
    if(stats.differing_values && !before)std::cerr<<std::setprecision(17)<<"first difference "<<label<<" actual="<<a<<" expected="<<e<<'\n';
    if(!std::isfinite(a) || std::abs(a-e)>2e-12)tolerance_ok=false;
  };
  auto point=[&](const Vec3&a,const Json&e,const std::string&label){for(int k=0;k<3;++k)check(a(k),e[k],label+"["+std::to_string(k)+"]");};
  if(asset.vertex_count!=j["vertices"] || asset.joints.rows()!=static_cast<int>(j["joints"].size()) || asset.joints.cols()!=3)throw std::runtime_error("real model shape mismatch");
  for(int r=0;r<asset.joints.rows();++r)for(int c=0;c<3;++c)check(asset.joints(r,c),j["joints"][r][c],"joint["+std::to_string(r)+","+std::to_string(c)+"]");
  for(const auto&[name,p]:asset.head.points)point(p,j["standard"]["points"][name],name);
  point(asset.head.box_min,j["standard"]["box"][0],"box_min");point(asset.head.box_max,j["standard"]["box"][1],"box_max");check(asset.head.eye_distance,j["standard"]["eye_dist"],"eye distance");
  std::cout<<std::setprecision(17)<<"SMPLX extraction compared="<<stats.compared<<" differing_values="<<stats.differing_values<<" differing_bytes="<<stats.differing_bytes<<" max_abs="<<stats.max_abs<<'\n';
  const auto names=j["names"].get<std::vector<std::string>>();
  for(size_t t=0;t<j["human"].size();++t){const auto p=human_head_points(asset.head,names,vector(j["head_positions"][t]),matrix(j["head_rotations"][t]),vector(j["rest"][0]),vector(j["rest"][1]),vector(j["rest"][2]));
    for(size_t k=0;k<p.size();++k)point(p[k],j["human"][t][k],"human_head frame "+std::to_string(t)+" "+names[k]);}
  std::cout<<std::setprecision(17)<<"SMPLX real head mode="<<(exact?"exact":"tolerance")<<" compared="<<stats.compared<<" differing_values="<<stats.differing_values<<" differing_bytes="<<stats.differing_bytes<<" nonfinite="<<stats.nonfinite<<" max_abs="<<stats.max_abs<<'\n';
  return exact?(stats.differing_bytes || stats.nonfinite?1:0):(tolerance_ok?0:1);
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
