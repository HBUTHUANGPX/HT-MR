#include "hoi_result.hpp"
#include <cmath>
#include <cstring>
#include <fstream>
#include <numeric>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
using V=umr::Value;
void need(bool ok,const char*s){if(!ok)throw std::invalid_argument(s);}
void relative(const V&v){if(v.kind==V::Kind::String){const auto&s=v.text;need(s.empty()||(s[0]!='/'&&!(s.size()>2&&s[1]==':'&&(s[2]=='/'||s[2]=='\\'))),"HOI metadata contains an absolute path");}for(const auto&[k,x]:v.entries)relative(x);for(const auto&x:v.items)relative(x);}
V strings(const std::vector<std::string>&names){V out=V::array();for(auto&n:names)out.items.push_back(V::string(n));return out;}
std::vector<std::byte> bytes(const void*p,size_t n){std::vector<std::byte>b(n);if(n)std::memcpy(b.data(),p,n);return b;}
umr::Array matrix(const Matrix&m){std::vector<double>v;v.reserve(m.size());for(int i=0;i<m.rows();++i)for(int j=0;j<m.cols();++j)v.push_back(m(i,j));return umr::make_array("<f8",{size_t(m.rows()),size_t(m.cols())},false,bytes(v.data(),v.size()*8));}
umr::Array poses(const std::vector<Pose>&ps){std::vector<double>v;for(auto&p:ps){need(p.allFinite(),"nonfinite HOI pose");for(int i=0;i<4;++i)for(int j=0;j<4;++j)v.push_back(p(i,j));}return umr::make_array("<f8",{ps.size(),4,4},false,bytes(v.data(),v.size()*8));}
}
std::filesystem::path save_hoi_result(const std::filesystem::path&dir,const HoiResult&r){
 const size_t T=r.q.rows();need(T>0&&r.q.cols()==7+static_cast<int>(r.joint_names.size())&&r.q.allFinite()&&r.object_poses.size()==T,"HOI result trajectory dimensions");
 need(std::isfinite(r.fps)&&r.fps>0&&std::isfinite(r.object_scale)&&std::isfinite(r.table_scale),"HOI result scales/fps");
 need(!r.clip.empty()&&r.clip!="."&&r.clip!=".."&&r.clip.find_first_of("/\\")==std::string::npos,"HOI invalid output clip name");relative(r.meta);relative(r.diagnostics);
 auto parts=r.part_poses;auto names=r.part_names;if(parts.empty()){parts={r.object_poses};names={names.empty()?"object":names[0]};}need(parts.size()==names.size(),"HOI result part names");for(auto&p:parts)need(p.size()==T,"HOI result part frame count");
 auto fr=r.frames;if(fr.empty()){fr.resize(T);std::iota(fr.begin(),fr.end(),int64_t(0));}need(fr.size()==T,"HOI result source frames");
 V info=V::object();info.set("format",V::string("emr_hoi_result_v1"));info.set("robot",V::string(r.robot));info.set("method",V::string(r.method));info.set("clip",V::string(r.clip));info.set("fps",V::floating(r.fps));info.set("joint_names",strings(r.joint_names));info.set("part_names",strings(names));info.set("object_scale",V::floating(r.object_scale));info.set("table_scale",V::floating(r.table_scale));info.set("timing",r.timing);info.set("diagnostics",r.diagnostics);info.set("meta",r.meta);
 std::vector<double>part_data;for(size_t t=0;t<T;++t)for(auto&p:parts){need(p[t].allFinite(),"nonfinite HOI part pose");for(int i=0;i<4;++i)for(int j=0;j<4;++j)part_data.push_back(p[t](i,j));}
 umr::Cache out{{"q",matrix(r.q)},{"object_poses",poses(r.object_poses)},
 {"frames",umr::make_array("<i8",{T},false,bytes(fr.data(),T*8))},
 {"part_poses",umr::make_array("<f8",{T,parts.size(),4,4},false,bytes(part_data.data(),part_data.size()*8))}};
 if(r.table_poses){need(r.table_poses->size()==T,"HOI result table frame count");out.emplace_back("table_poses",poses(*r.table_poses));}
 for(auto&[key,array]:r.extra)out.emplace_back("extra_"+key,array);
 std::filesystem::create_directories(dir);auto path=dir/(r.clip+".npz");umr::save_result_npz(path,out,true);std::ofstream f(dir/(r.clip+".json"));f<<info.json()<<'\n';if(!f)throw std::runtime_error("HOI JSON write failed");return path;
}
}
