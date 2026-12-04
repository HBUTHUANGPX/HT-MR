#include "geometry_assets.hpp"
#include <fstream>
#include <set>
#include <map>
#include <numeric>
namespace htmr::emr {
namespace {
using V=umr::Value;
const V& get(const V&v,const std::string&k){auto*p=v.find(k);if(!p)throw std::invalid_argument("missing geometry field "+k);return *p;}
double num(const V&v){return v.kind==V::Kind::Float?v.real:std::stod(v.text);}
Eigen::Vector3d vec(const V&v){return {num(v.items.at(0)),num(v.items.at(1)),num(v.items.at(2))};}
V source(const std::string&s,const std::filesystem::path&root){if(!s.starts_with("config:"))throw std::invalid_argument("native geometry source must currently be config: path");std::ifstream f(root/s.substr(7));if(!f)throw std::invalid_argument("missing geometry source "+s);return umr::parse_yaml(std::string(std::istreambuf_iterator<char>(f),{}));}
std::vector<LinkFloorPoints> points(const V&doc,const std::set<std::string>&exclude={}){std::vector<LinkFloorPoints>out;auto*p=doc.find("floor_points");if(p)for(auto&[link,array]:p->entries)if(!exclude.contains(link)){LinkFloorPoints row{link,{}};for(auto&v:array.items)row.points.push_back(vec(v));out.push_back(std::move(row));}return out;}
std::pair<std::string,std::string> pair(const V&v){auto a=v.items.at(0).text,b=v.items.at(1).text;if(b<a)std::swap(a,b);return {a,b};}
}
ResolvedEngineGeometry resolve_geometry_assets(const RobotKinematics&r,const V&cfg,const V&robot,const std::filesystem::path&root){
 ResolvedEngineGeometry out;auto name=get(robot,"default_spheres").text;auto set=get(get(robot,"collision_spheres"),name);auto sphere=source(set.kind==V::Kind::String?set.text:get(set,"source").text,root);const auto&floor=get(cfg,"floor");
 auto foot_points=points(sphere);if(get(floor,"link_points").truth())out.floor_points=foot_points;std::set<std::string>replaced;for(auto&p:out.floor_points)replaced.insert(p.link);
 const auto&body=get(floor,"body_points");if(body.kind!=V::Kind::Null)out.body_points=points(source(body.text,root),replaced);for(auto&p:out.body_points)replaced.insert(p.link);
 // Frax flat sphere order: floating root, then explicit actuated joint order.
 std::vector<std::string>owners{get(robot,"root_link").text};for(auto&[joint,child]:get(robot,"joint_to_child").entries)owners.push_back(child.text);
 const auto&spheres=get(sphere,"collision_spheres");for(auto&owner:owners)if(!replaced.contains(owner)){auto*p=spheres.find(owner);if(p)for(auto&s:p->items)out.floor_spheres.push_back({owner,vec(get(s,"center")),num(get(s,"radius"))});}out.floor_resolved=true;
 const auto&contact=get(cfg,"contact_lock");int sample=static_cast<int>(num(get(contact,"no_slip_points")));int foot=0;
 for(auto&p:foot_points){std::vector<int>ids;if(sample<=0||sample>=static_cast<int>(p.points.size())){ids.resize(p.points.size());std::iota(ids.begin(),ids.end(),0);}else{ids.push_back(0);std::vector<double>d;for(auto&v:p.points)d.push_back((v-p.points[0]).norm());for(int k=1;k<sample;++k){int chosen=std::max_element(d.begin(),d.end())-d.begin();ids.push_back(chosen);for(std::size_t i=0;i<d.size();++i)d[i]=std::min(d[i],(p.points[i]-p.points[chosen]).norm());}}for(int i:ids)out.feet.push_back({p.link,p.points[i],foot});++foot;}out.feet_resolved=true;
 const auto&sc=get(cfg,"self_collision");if(get(sc,"selection").text!="capsules")return out;
 auto caps=source(get(sc,"capsules").text,root);std::map<std::string,std::vector<int>>indices;
 for(auto&[link,values]:get(caps,"capsules").entries)for(auto&v:values.items){indices[link].push_back(out.capsules.size());out.capsules.push_back({link,vec(get(v,"p0")),vec(get(v,"p1")),num(get(v,"radius"))});}
 std::set<std::pair<std::string,std::string>>pairs;const V*pair_config=set.find("self_collision");if(!pair_config)pair_config=robot.find("self_collision");if(pair_config)if(auto*p=pair_config->find("pairs"))for(auto&v:p->items)pairs.insert(pair(v));for(auto&v:get(sc,"extra_pairs").items)pairs.insert(pair(v));if(auto*p=caps.find("exclude_pairs"))for(auto&v:p->items)pairs.erase(pair(v));
 double margin=num(get(sc,"margin"));for(auto&[a,b]:pairs){if(!indices.contains(a)||!indices.contains(b))throw std::invalid_argument("missing capsule link");for(int i:indices[a])for(int j:indices[b])out.capsule_pairs.push_back({i,j,margin});}
 if(get(sc,"zero_pose_clearance").truth()&&!out.capsule_pairs.empty()){Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q[2]=num(get(robot,"default_base_height"));q[3]=1.;auto zero_pairs=out.capsule_pairs;for(auto&p:zero_pairs)p.margin=0.;auto zero=capsule_rows(r,r.forward(q),out.capsules,zero_pairs,-1,1.,1.);for(std::size_t i=0;i<out.capsule_pairs.size();++i)out.capsule_pairs[i].margin=std::min(margin,zero.clearance[i]);}out.collision_resolved=true;return out;
}
}
