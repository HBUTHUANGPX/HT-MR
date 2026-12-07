#include "geometry_assets.hpp"
#include "emr/config/config.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <bit>
#include <cstdint>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>
using namespace htmr::emr;
using V=umr::Value;
const V& at(const V& v,const char* key){auto p=v.find(key);if(!p)throw std::runtime_error(key);return *p;}
double number(const V&v){return v.kind==V::Kind::Float?v.real:std::stod(v.text);}
Eigen::VectorXd vector(const V&v){Eigen::VectorXd x(v.items.size());for(int i=0;i<x.size();++i)x[i]=number(v.items[i]);return x;}
void require(bool ok,const std::string& message){if(!ok)throw std::runtime_error(message);}
struct DifferenceStats {
 std::uint64_t scalars=0,different=0,bytes=0,nonfinite_actual=0,nonfinite_expected=0;
 double max_abs=0.;V first;
 void add(const std::string&where,double actual,double expected){
  ++scalars;nonfinite_actual+=!std::isfinite(actual);nonfinite_expected+=!std::isfinite(expected);
  if(std::isfinite(actual)&&std::isfinite(expected))max_abs=std::max(max_abs,std::abs(actual-expected));
  auto a=std::bit_cast<std::uint64_t>(actual),b=std::bit_cast<std::uint64_t>(expected);
  if(a==b)return;++different;
  for(int i=0;i<8;++i)bytes+=((a>>(i*8))&255)!=((b>>(i*8))&255);
  if(first.kind==V::Kind::Null){
   auto bits=[](std::uint64_t v){std::ostringstream s;s<<"0x"<<std::hex<<std::setfill('0')<<std::setw(16)<<v;return s.str();};
   auto value=[](double v){std::ostringstream s;s<<std::hexfloat<<v;return s.str();};
   first=V::object();first.set("location",V::string(where));first.set("actual_bits",V::string(bits(a)));first.set("expected_bits",V::string(bits(b)));first.set("actual_hexfloat",V::string(value(actual)));first.set("expected_hexfloat",V::string(value(expected)));
  }
 }
 V json()const{V v=V::object();auto count=[&](const char*k,std::uint64_t n){v.set(k,V::integer(std::to_string(n)));};count("scalars",scalars);count("bytes",scalars*8);count("different_scalars",different);count("different_bytes",bytes);count("nonfinite_actual",nonfinite_actual);count("nonfinite_expected",nonfinite_expected);v.set("max_abs",V::floating(max_abs));v.set("first_mismatch",first);return v;}
};
int main(int argc,char**argv){try{
 if(argc<2||argc>4)return 2;bool exact=false,compiled=false;for(int i=2;i<argc;++i){std::string arg=argv[i];if(arg=="--exact")exact=true;else if(arg=="--compiled")compiled=true;else return 2;}std::filesystem::path root=argv[1];
 std::ifstream f(root/"tests/fixtures/emr/locomotion/sphere-collision-oracle.json");require(bool(f),"missing original oracle fixture");auto fixture=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 V compiled_fixture;if(compiled){std::ifstream cf(root/"tests/fixtures/emr/locomotion/sphere-collision-compiled-rows.json");require(bool(cf),"missing original compiled rows fixture");compiled_fixture=umr::parse_json(std::string(std::istreambuf_iterator<char>(cf),{}));}
 int cases=0;double max_error=0.;bool tolerance_failed=false;DifferenceStats total;std::map<std::string,DifferenceStats> fields;V reports=V::array();
 for(const auto&model:at(fixture,"models").items){
  auto robot=at(model,"robot");
  auto rewrite_paths=[](auto&self,V&node)->void{
   if(node.kind==V::Kind::String){
    const std::string old_sub="../../native/emr/locomotion/fixtures/";
    if(auto pos=node.text.find(old_sub);pos!=std::string::npos)node.text.replace(pos,old_sub.size(),"../../tests/fixtures/emr/locomotion/");
   }else{
    for(auto&item:node.items)self(self,item);
    for(auto&[k,val]:node.entries)self(self,val);
   }
  };
  rewrite_paths(rewrite_paths,robot);
  std::vector<std::string>order;for(const auto&[n,v]:at(robot,"joint_to_child").entries)order.push_back(n);
  auto r=RobotKinematics::from_urdf((root/"tests/fixtures/emr/kinematics/g1_29dof_rev_1_0.urdf").string(),order);
  for(const auto&test:at(model,"cases").items){
   const std::string label=at(model,"name").text+"/"+at(test,"mode").text+"/case="+std::to_string(cases);DifferenceStats stats;
   const auto& expected=compiled?at(compiled_fixture,"cases").items.at(cases):test;if(compiled)require(at(expected,"case").text==label,"compiled fixture case identity");
   auto compare=[&](const std::string&field,const std::string&index,double a,double b){auto location=label+"/"+field+"/"+index;total.add(location,a,b);fields[field].add(location,a,b);stats.add(location,a,b);};
   auto cfg=load_locomotion_config("locomotion/soma_to_unitree_g1.json",root/"configs/emr");auto&sc=*cfg.find("self_collision");
   for(auto key:{"max_rows","pairs_per_link","multi_links","zero_pose_clearance","margin","gain"})sc.set(key,at(test,key));sc.set("selection",at(test,"mode"));sc.set("penalty",at(test,"penalty_config"));sc.set("extra_pairs",at(model,"extra_pairs"));
   cfg.find("contact_lock")->set("enabled",V::logical(false));
   auto geometry=resolve_geometry_assets(r,cfg,robot,root/"configs/emr");require(geometry.collision_resolved,"sphere/link geometry must resolve");
   geometry.sphere_collision.context=compiled?SphereCollisionContext::Compiled:SphereCollisionContext::EagerLinux;
   const auto&g=geometry.sphere_collision;
   require(g.spheres.size()==at(model,"spheres").items.size(),"floor replacement must not remove self collision spheres");
   for(std::size_t i=0;i<g.spheres.size();++i){const auto&want=at(model,"spheres").items[i];const auto&got=g.spheres[i];
    require(got.link==at(want,"link").text&&got.frame==number(at(want,"frame"))&&got.slot==number(at(want,"slot"))&&got.fixed_world==(want.find("fixed_world")&&at(want,"fixed_world").truth()),"frax flat sphere frame/slot ordering");
    require((got.center-vector(at(want,"center"))).norm()==0.&&got.radius==number(at(want,"radius")),"sphere local geometry mismatch");
    for(int k=0;k<3;++k)compare("sphere_center",std::to_string(i)+","+std::to_string(k),got.center[k],number(at(want,"center").items[k]));compare("sphere_radius",std::to_string(i),got.radius,number(at(want,"radius")));
   }
   require(g.pairs.size()==at(model,"pairs").items.size(),"pair expansion must preserve base/extra ordering and duplicates");
   for(std::size_t i=0;i<g.pairs.size();++i){const auto&want=at(model,"pairs").items[i];const auto&got=g.pairs[i];
    require(got.a==number(want.items[0])&&got.b==number(want.items[1]),"original sphere pair orientation/order mismatch");
    compare("pair_tolerance",std::to_string(i),got.tolerance,number(at(model,"tols").items[i]));compare("pair_margin",std::to_string(i),got.margin,number(at(test,"margins").items[i]));
    tolerance_failed|=got.tolerance!=number(at(model,"tols").items[i])||std::abs(got.margin-number(at(test,"margins").items[i]))>=2e-15;
   }
   auto s=configure_engine(r,cfg,robot,60.,geometry,false,true);auto q=vector(at(test,"q"));auto pose=compiled?r.forward(q):sphere_collision_eager_pose(r,q);EngineFrame frame;
   const auto selected=sphere_collision_rows(r,pose,s.sphere_collision,s.collision_links,s.collision_rows,s.collision_gain,s.collision_penalty,s.collision_pairs_per_link,s.collision_multi_links);
   require(selected.selected.size()==at(test,"keep").items.size(),"selected pair count");
   for(std::size_t i=0;i<selected.selected.size();++i)require(selected.selected[i]==number(at(test,"keep").items[i]),"dense/top-k selected pair order mismatch: "+at(model,"name").text+" "+at(test,"mode").text+" case="+std::to_string(cases)+" row="+std::to_string(i));
   for(const auto&t:s.tracks){auto tf=r.frame(pose,t.link);frame.targets.push_back({tf.topRightCorner<3,1>(),tf.topLeftCorner<3,3>()});}
   auto qp=linearize_frame(r,q,frame,s).qp;int n=at(expected,"h").items.size();require(qp.G.rows()==2*(r.nv()-6)+n,"missing or extra collision rows");
   auto h=vector(at(expected,"h"));double err=(qp.h.tail(n)-h).cwiseAbs().maxCoeff();
   for(int i=0;i<n;++i){
    compare("h",std::to_string(i),qp.h[qp.h.size()-n+i],h[i]);compare("penalty",std::to_string(i),qp.penalty[qp.penalty.size()-n+i],number(at(test,"penalty")));
    for(int j=0;j<r.nv();++j){double actual=qp.G(qp.G.rows()-n+i,j),wanted=number(at(expected,"G").items[i].items[j]);compare("G",std::to_string(i)+","+std::to_string(j),actual,wanted);err=std::max(err,std::abs(actual-wanted));}
   }
   tolerance_failed|=!(err<2e-12)||!(qp.penalty.tail(n).array()==number(at(test,"penalty"))).all();max_error=std::max(max_error,err);
   require(s.trajectory.smooth.local_weight==0.,"sphere/link rows must not enable capsule activity smoothing");++cases;
   auto disabled=configure_engine(r,cfg,robot,60.,geometry,false,false);
   require(linearize_frame(r,q,frame,disabled).qp.G.rows()==2*(r.nv()-6),"self_collision=false must omit sphere rows");
   if(at(model,"name").text=="fixed"){
    sc.set("selection",V::string("links"));bool rejected=false;
    try{resolve_geometry_assets(r,cfg,robot,root/"configs/emr");}catch(const std::invalid_argument&){rejected=true;}
    require(rejected,"links must reject spheres fixed to world root");
   }
   auto entry=stats.json();entry.set("case",V::string(label));reports.items.push_back(std::move(entry));
  }
 }

 if(compiled){
  require(cases==static_cast<int>(at(compiled_fixture,"cases").items.size()),"compiled fixture case count");
  const V*model=nullptr;for(const auto&m:at(fixture,"models").items)if(at(m,"name").text=="g1")model=&m;require(model,"missing G1 fixture model");
  const auto&robot=at(*model,"robot");std::vector<std::string>order;for(const auto&[name,v]:at(robot,"joint_to_child").entries)order.push_back(name);
  auto r=RobotKinematics::from_urdf((root/"tests/fixtures/emr/kinematics/g1_29dof_rev_1_0.urdf").string(),order);
  for(const auto&expected:at(compiled_fixture,"full_qp_cases").items){
   const auto label=at(expected,"case").text;const bool links=at(expected,"mode").text=="links";DifferenceStats stats;
   auto cfg=load_locomotion_config("locomotion/soma_to_unitree_g1.json",root/"configs/emr");cfg.find("self_collision")->set("selection",at(expected,"mode"));cfg.find("self_collision")->set("zero_pose_clearance",V::logical(links));
   auto geometry=resolve_geometry_assets(r,cfg,robot,root/"configs/emr");auto settings=configure_engine(r,cfg,robot,60.,geometry);auto q=vector(at(expected,"q"));
   auto got=sphere_collision_rows(r,r.forward(q),settings.sphere_collision,settings.collision_links,settings.collision_rows,settings.collision_gain,settings.collision_penalty,settings.collision_pairs_per_link,settings.collision_multi_links);
   require(got.selected.size()==at(expected,"keep").items.size(),"full QP selected row count");
   auto compare=[&](const std::string&field,const std::string&index,double a,double e){auto where=label+"/"+field+"/"+index;stats.add(where,a,e);fields[field].add(where,a,e);total.add(where,a,e);};
   for(int i=0;i<got.rows.G.rows();++i){require(got.selected[i]==number(at(expected,"keep").items[i]),"full QP selected pair order");compare("h",std::to_string(i),got.rows.h[i],number(at(expected,"h").items[i]));for(int j=0;j<r.nv();++j)compare("G",std::to_string(i)+","+std::to_string(j),got.rows.G(i,j),number(at(expected,"G").items[i].items[j]));}
   tolerance_failed|=stats.max_abs>=2e-12;max_error=std::max(max_error,stats.max_abs);auto report=stats.json();report.set("case",V::string(label));reports.items.push_back(report);++cases;
  }
 }
V report=total.json();report.set("oracle_context",V::string(compiled?"jax.jit(rows) + full QP collision slices":"eager rows"));report.set("mode",V::string(exact?"exact":"geometry_tolerance"));report.set("cases",V::integer(std::to_string(cases)));report.set("row_max_abs",V::floating(max_error));report.set("case_reports",reports);V field_reports=V::object();for(auto&[name,stats]:fields)field_reports.set(name,stats.json());report.set("fields",field_reports);
 const bool failed=total.nonfinite_actual||total.nonfinite_expected||(exact?total.different!=0:tolerance_failed);report.set("passed",V::logical(!failed));std::cout<<report.json()<<'\n';return failed?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
