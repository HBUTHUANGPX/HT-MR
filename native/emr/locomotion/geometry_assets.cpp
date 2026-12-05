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
std::string mirror(const std::string&s){if(s.starts_with("left_"))return "right_"+s.substr(5);if(s.starts_with("right_"))return "left_"+s.substr(6);return s;}
using LinkPair=std::pair<std::string,std::string>;
std::vector<LinkPair> sphere_link_pairs(const V&set,const V&robot,const V&sc){
 const V*config=set.find("self_collision");if(!config)config=robot.find("self_collision");
 std::vector<LinkPair> out;std::set<LinkPair> seen;
 auto add=[&](LinkPair p){if(p.second<p.first)std::swap(p.first,p.second);if(seen.insert(p).second)out.push_back(p);};
 if(config){bool mirrored=config->find("mirror")&&config->find("mirror")->truth();if(auto*ps=config->find("pairs"))for(const auto&v:ps->items){auto p=pair(v);add(p);if(mirrored)add({mirror(p.first),mirror(p.second)});}}
 // load_humanoid checks extras against the original pairs only. Preserve extra
 // orientation and even repeated extras; collapsing them changes sc_pairs indices.
 for(const auto&v:get(sc,"extra_pairs").items)if(!seen.contains(pair(v)))out.emplace_back(v.items.at(0).text,v.items.at(1).text);
 return out;
}
SphereCollisionGeometry sphere_geometry(const RobotKinematics&r,const V&spheres,const V&set,const V&robot,const V&sc){
 SphereCollisionGeometry g;std::map<std::string,std::vector<int>> indices;
 std::vector<std::string> owners{"x_link","y_link","z_link","roll_link","pitch_link",get(robot,"root_link").text};
 for(const auto&[joint,child]:get(robot,"joint_to_child").entries)owners.push_back(child.text);
 for(std::size_t frame=0;frame<owners.size();++frame)if(auto*array=spheres.find(owners[frame])){
  int slot=0;for(const auto&s:array->items){indices[owners[frame]].push_back(g.spheres.size());g.spheres.push_back({owners[frame],vec(get(s,"center")),num(get(s,"radius")),static_cast<int>(frame),slot++,false});}
 }
 // Frax's fixed world root is virtual x_link, not the moving robot pelvis.
 const auto*fixed=spheres.find("x_link");if(fixed&&!fixed->items.empty()){
  auto&ids=indices["x_link"];ids.clear();int slot=0;
  for(const auto&s:fixed->items){ids.push_back(g.spheres.size());g.spheres.push_back({"x_link",vec(get(s,"center")),num(get(s,"radius")),-1,slot++,true});}
 }
 std::vector<SpherePair> root_pairs;
 for(auto[a,b]:sphere_link_pairs(set,robot,sc)){
  if(a==b)throw std::invalid_argument("self collision link pair must use different links");
  if(!indices.contains(a)||indices[a].empty()||!indices.contains(b)||indices[b].empty())throw std::invalid_argument("missing collision spheres for link pair "+a+" / "+b);
  // Expand first, then orient each root/body pair. Swapping links before the
  // Cartesian product changes pair order when both links have several spheres.
  for(int i:indices[a])for(int j:indices[b]){SpherePair p{i,j,0.,0.};if(b=="x_link")std::swap(p.a,p.b);if(a=="x_link"||b=="x_link")root_pairs.push_back(p);else g.pairs.push_back(p);}
 }
 // Frax has_sc_data requires a body pair, even when root pairs exist.
 if(g.pairs.empty())throw std::invalid_argument("self collision needs body sphere pairs");
 g.pairs.insert(g.pairs.end(),root_pairs.begin(),root_pairs.end());
 const double margin=num(get(sc,"margin"));
 if(get(sc,"zero_pose_clearance").truth()){
  if(get(sc,"selection").text!="links")throw std::invalid_argument("zero_pose_clearance needs links or capsules");
  Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q[2]=num(get(robot,"default_base_height"));q[3]=1.;
  auto d=sphere_collision_distances(r,r.forward(q),g);for(std::size_t i=0;i<g.pairs.size();++i)g.pairs[i].margin=std::min(margin,d[i]);
 }else for(auto&p:g.pairs)p.margin=margin;
 if(get(sc,"selection").text=="links")prepare_sphere_collision_blocks(g);
 return g;
}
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
 const auto&sc=get(cfg,"self_collision");if(get(sc,"selection").text!="capsules"){
  const auto selection=get(sc,"selection").text;if(selection!="spheres"&&selection!="links")throw std::invalid_argument("unknown collision selection");
  out.sphere_collision=sphere_geometry(r,spheres,set,robot,sc);out.collision_resolved=true;return out;
 }
 auto caps=source(get(sc,"capsules").text,root);std::map<std::string,std::vector<int>>indices;
 for(auto&[link,values]:get(caps,"capsules").entries)for(auto&v:values.items){indices[link].push_back(out.capsules.size());out.capsules.push_back({link,vec(get(v,"p0")),vec(get(v,"p1")),num(get(v,"radius"))});}
 std::set<std::pair<std::string,std::string>>pairs;const V*pair_config=set.find("self_collision");if(!pair_config)pair_config=robot.find("self_collision");if(pair_config)if(auto*p=pair_config->find("pairs"))for(auto&v:p->items)pairs.insert(pair(v));for(auto&v:get(sc,"extra_pairs").items)pairs.insert(pair(v));if(auto*p=caps.find("exclude_pairs"))for(auto&v:p->items)pairs.erase(pair(v));
 double margin=num(get(sc,"margin"));for(auto&[a,b]:pairs){if(!indices.contains(a)||!indices.contains(b))throw std::invalid_argument("missing capsule link");for(int i:indices[a])for(int j:indices[b])out.capsule_pairs.push_back({i,j,margin});}
 if(get(sc,"zero_pose_clearance").truth()&&!out.capsule_pairs.empty()){Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q[2]=num(get(robot,"default_base_height"));q[3]=1.;auto zero_pairs=out.capsule_pairs;for(auto&p:zero_pairs)p.margin=0.;auto zero=capsule_rows(r,r.forward(q),out.capsules,zero_pairs,-1,1.,1.);for(std::size_t i=0;i<out.capsule_pairs.size();++i)out.capsule_pairs[i].margin=std::min(margin,zero.clearance[i]);}out.collision_resolved=true;return out;
}
}
