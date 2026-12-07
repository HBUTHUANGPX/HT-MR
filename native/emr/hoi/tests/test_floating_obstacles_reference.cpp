#include "floating_obstacles.hpp"
#include "umr/value.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=4)throw std::runtime_error("geometry URDF original-json required");std::ifstream f(argv[1]);auto model=DexterousHandModel::load(f,argv[2]);std::ifstream file(argv[3]);if(!file)throw std::runtime_error("missing original fixture");auto ref=umr::parse_json(std::string(std::istreambuf_iterator<char>(file),{}));auto get=[](const umr::Value&v,const char*k)->const umr::Value&{auto*p=v.find(k);if(!p)throw std::runtime_error("fixture field missing");return *p;};auto num=[](const umr::Value&v){return v.kind==umr::Value::Kind::Float?v.real:std::stod(v.text);};
 const auto&rows=get(ref,"q");Eigen::MatrixXd q(rows.items.size(),model.robot().nv());for(int t=0;t<q.rows();++t){if(rows.items[t].items.size()!=size_t(q.cols()))throw std::runtime_error("fixture q dimensions");for(int j=0;j<q.cols();++j)q(t,j)=num(rows.items[t].items[j]);}Eigen::Matrix3d mirror=Eigen::Matrix3d::Identity();mirror(1,1)=-1;auto actual=floating_hand_obstacles(model,q,mirror);const auto&expected=get(ref,"pieces").items;if(expected.empty()||expected.size()!=actual.size())throw std::runtime_error("fixture hull count");
 size_t values=0,diff=0;auto check=[&](double a,double b){++values;if(std::bit_cast<uint64_t>(a)!=std::bit_cast<uint64_t>(b)){if(diff++<5)std::cerr<<values<<' '<<std::hexfloat<<a<<" vs "<<b<<std::defaultfloat<<'\n';}};
 for(size_t p=0;p<actual.size();++p){const auto&verts=get(expected[p],"vertices").items;const auto&poses=get(expected[p],"poses").items;if(verts.size()!=actual[p].parts[0].size()||poses.size()!=actual[p].poses.size())throw std::runtime_error("fixture hull/pose dimensions");for(size_t v=0;v<verts.size();++v)for(int k=0;k<3;++k)check(actual[p].parts[0][v][k],num(verts[v].items[k]));for(size_t t=0;t<poses.size();++t)for(int i=0;i<4;++i)for(int j=0;j<4;++j)check(actual[p].poses[t](i,j),num(poses[t].items[i].items[j]));}
 std::cout<<values<<" values "<<diff<<" differences\n";return diff?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
