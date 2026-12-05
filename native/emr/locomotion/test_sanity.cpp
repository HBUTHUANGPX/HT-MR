#include "sanity.hpp"
#include <fstream>
#include <iostream>
#include <cstring>
#include <cmath>
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::filesystem::path root=argv[1];std::ifstream f(root/"native/emr/tests/fixtures/linux-x86_64/sanity.json");auto fixture=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));auto&rows=fixture.find("q")->items;Eigen::MatrixXd q(rows.size(),36);for(size_t i=0;i<rows.size();++i)for(int j=0;j<36;++j)q(i,j)=rows[i].items[j].real;
 size_t count=0,different=0;
 for(auto key:{"default","disabled","alternate"}){
  htmr::emr::RunnerOptions o;o.repository_root=root;if(std::string(key)=="disabled"){o.floor=false;o.self_collision=false;}if(std::string(key)=="alternate")o.spheres="fitted_collision_geoms";
  htmr::emr::LocomotionRunner runner(o);auto actual=htmr::emr::trajectory_sanity(runner,q);const auto&expected=*fixture.find("cases")->find(key);
  if(actual.entries.size()!=expected.entries.size())throw std::runtime_error("sanity field count");
  for(const auto&[name,value]:expected.entries){auto*p=actual.find(name);if(!p)throw std::runtime_error("missing sanity field "+name);++count;if(std::memcmp(&p->real,&value.real,8)){++different;std::cerr<<key<<' '<<name<<' '<<std::hexfloat<<p->real<<" != "<<value.real<<'\n';}}
  if(auto*diagnostics=fixture.find("per_frame")){
   const auto&reference=diagnostics->find(key)->find("feet")->items;
   for(int t=0;t<q.rows();++t){auto pose=runner.robot().forward_sanity(q.row(t).transpose());int foot=0;for(auto side:{"left_foot","right_foot"}){const auto&ee=*runner.robot_config().find("end_effectors")->find(side);const auto&offset=ee.find("offset")->items;auto number=[](const umr::Value&v){return v.kind==umr::Value::Kind::Float?v.real:std::stod(v.text);};Eigen::Vector3d local(number(offset[0]),number(offset[1]),number(offset[2]));auto link=runner.robot_config().find("joint_to_child")->find(ee.find("parent_joint")->text)->text;auto tf=runner.robot().frame(pose,link);double z=0.;for(int k=0;k<3;++k)z+=tf(2,k)*local[k];z+=tf(2,3);double expected_z=reference[t].items[foot++].real;++count;if(std::memcmp(&z,&expected_z,8)){++different;std::cerr<<key<<" foot frame="<<t<<" side="<<side<<" native="<<std::hexfloat<<z<<" expected="<<expected_z<<'\n';}}}
  }
 }
 if(auto*special=fixture.find("special_cases")){htmr::emr::RunnerOptions o;o.repository_root=root;htmr::emr::LocomotionRunner runner(o);
  for(const auto&[name,test]:special->entries){const auto&input=test.find("q")->items;Eigen::MatrixXd values(input.size(),36);for(size_t i=0;i<input.size();++i)for(int j=0;j<36;++j)values(i,j)=input[i].items[j].real;auto actual=htmr::emr::trajectory_sanity(runner,values);
   for(const auto&[key,expected]:test.find("expected")->entries){auto*p=actual.find(key);if(!p)throw std::runtime_error("missing special sanity field");++count;if(!(std::isnan(p->real)&&std::isnan(expected.real))&&std::memcmp(&p->real,&expected.real,8)){++different;std::cerr<<name<<' '<<key<<' '<<p->real<<" != "<<expected.real<<'\n';}}
  }
 }
 std::cout<<count<<" sanity values, "<<different<<" different\n";return different?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
