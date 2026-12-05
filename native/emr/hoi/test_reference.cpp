#include "head_fit.hpp"
#include "reference_comparison.hpp"
#include "numpy_math.hpp"
#include <cstdint>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::hoi;
using Json=nlohmann::json;
namespace {
test::Comparison statistics;
std::map<std::string,test::Comparison> stage_statistics;
bool exact=false,first_difference=true;
Matrix matrix(const Json& j){Matrix m(j.size(),j.empty()?0:j[0].size());for(int r=0;r<m.rows();++r)for(int c=0;c<m.cols();++c)m(r,c)=j[r][c];return m;}
Vector vector(const Json& j){Vector v(j.size());for(int i=0;i<v.size();++i)v(i)=j[i];return v;}
Vec3 vec3(const Json& j){return vector(j);}
Points points(const Json& j){Points out;for(const auto& p:j)out.push_back(vec3(p));return out;}
std::vector<Pose> poses(const Json& j){std::vector<Pose> out;for(const auto&p:j)out.push_back(matrix(p));return out;}
void scalar(double actual,double expected,const std::string& label,double atol=2e-12,double rtol=0){
  const bool identical=statistics.observe(actual,expected);
  stage_statistics[label.substr(0,label.find(' '))].observe(actual,expected);
  if(exact){
    if(!identical && first_difference){
      first_difference=false;
      std::cerr<<std::setprecision(17)<<"first byte mismatch "<<label
        <<": actual="<<actual<<" expected="<<expected
        <<" actual_bits=0x"<<std::hex<<std::bit_cast<std::uint64_t>(actual)
        <<" expected_bits=0x"<<std::bit_cast<std::uint64_t>(expected)<<std::dec<<'\n';
    }
    // Count the complete fixture, even when many values exceed tolerance.
    return;
  }
  if(!std::isfinite(actual) || std::abs(actual-expected)>atol+rtol*std::abs(expected)){
    std::cerr<<std::setprecision(17)<<label<<": actual="<<actual<<" expected="<<expected<<" abs="<<std::abs(actual-expected)<<'\n';
    throw std::runtime_error("original HOI oracle mismatch");
  }
}
void compare(const Matrix& a,const Matrix& e,const std::string& label,double atol=2e-12,double rtol=0){
  if(a.rows()!=e.rows()||a.cols()!=e.cols())throw std::runtime_error("oracle shape mismatch: "+label);
  for(int r=0;r<a.rows();++r)for(int c=0;c<a.cols();++c)scalar(a(r,c),e(r,c),label+"["+std::to_string(r)+","+std::to_string(c)+"]",atol,rtol);
}
void compare_points(const Points& a,const Json& e,const std::string& label){if(a.size()!=e.size())throw std::runtime_error("oracle points shape");for(size_t i=0;i<a.size();++i)compare(a[i],vector(e[i]),label);}
void rows(const Json& all,bool singular_only,bool include_all=false){int index=-1;for(const auto& j:all){
  ++index;
  // Case 2 has two null directions. Its last SVD vector is LAPACK-backend
  // dependent and is deliberately retained as a separate parity gate.
  if (!include_all && (index==2)!=singular_only) continue;
  NormalBlock b{matrix(j["H0"]),vector(j["g0"])};ElbowFrame f;ArmColumns c;
  for(int s=0;s<2;++s){f.arms[s].shoulder=vec3(j["Pa"][s][0]);f.arms[s].elbow=vec3(j["Pa"][s][1]);f.arms[s].shoulder_jacobian=matrix(j["Ja"][s][0]);f.arms[s].elbow_jacobian=matrix(j["Ja"][s][1]);f.palm_jacobians[s]=matrix(j["Jp"][s]);for(int k=0;k<7;++k)c[s][k]=j["cols"][s][k];}
  add_elbow_rows(b,f,c,{vec3(j["u"][0]),vec3(j["u"][1])},vector(j["w"]));
  compare(b.H,matrix(j["H"]),"elbow H case "+std::to_string(index),1e-10,5e-13);
  compare(b.g,vector(j["g"]),"elbow g case "+std::to_string(index),1e-10,5e-13);
}}
void knees(const Json& all){for(const auto& j:all){std::vector<KneeFrame> frames(j["P"].size());
  for(size_t t=0;t<frames.size();++t)for(int s=0;s<2;++s){frames[t].hip[s]=vec3(j["P"][t][3*s]);frames[t].knee[s]=vec3(j["P"][t][3*s+1]);frames[t].ankle[s]=vec3(j["P"][t][3*s+2]);frames[t].hip_lateral[s]=matrix(j["R"][t][3*s]).col(0);}
  compare(human_knee_flexion(frames,j["sigma"],vector(j["qmin"]),vector(j["qmax"])),matrix(j["theta"]),"knee filtered target");
}}
void leg_rows(const Json& all){for(const auto&j:all)for(size_t t=0;t<j["H"].size();++t){
  NormalBlock b{matrix(j["H0"][t]),vector(j["g0"][t])};const double w=j["weight"];
  add_knee_rows(b,vector(j["y"][t]),{j["cols"][0],j["cols"][1]},vector(j["theta"][t]),w);
  add_hip_centre_rows(b,vector(j["p"][t]),matrix(j["J"][t]),vector(j["target"][t]),w*5);
  compare(b.H,matrix(j["H"][t]),"leg H",1e-10,5e-13);compare(b.g,vector(j["g"][t]),"leg g",1e-10,5e-13);
}}
void objects(const Json& all){for(const auto& j:all){ObjectClip c;c.object_poses=poses(j["op"]);for(const auto&p:j["parts"])c.parts.push_back({points(p["vertices"]),poses(p["poses"])});
  if(!j["table_vertices"].is_null())c.table=Table{points(j["table_vertices"]),poses(j["table_poses"])};
  SceneMap s{j["scale"],vec3(j["offset"])};const auto delta=place_object(c,s);
  compare_points(delta,j["delta"],"placement delta");compare(lowest_points(c),vector(j["low"]),"lowest height");
  const auto low=lowest_vertices(c,delta);compare_points(low,j["lowest"],"lowest vertex");compare(support_heights(c,s,low),vector(j["support"]),"support height");
  compare(support_lift(c,s,points(j["shifted"])),vector(j["lift"]),"support lift");
  auto hold=rest_hold(c,poses(j["robot"]),.01,4);if(!hold)throw std::runtime_error("missing rest hold");
  compare_points(hold->offsets,j["hold"],"rest hold");scalar(hold->runs,j["stats"]["rest_hold_runs"],"rest runs");scalar(hold->frames,j["stats"]["rest_hold_frames"],"rest frames");scalar(hold->millimetres_max,j["stats"]["rest_hold_mm_max"],"rest max",2e-10);
}}
void head(const Json& j){const auto stdh=standard_head(matrix(j["vertices"]),matrix(j["joints"]),matrix(j["weights"]));const auto&e=j["standard"];
  for(const auto&[n,p]:stdh.points)compare(p,vector(e["points"][n]),"standard landmark "+n);
  compare(stdh.box_min,vector(e["box"][0]),"head min");compare(stdh.box_max,vector(e["box"][1]),"head max");scalar(stdh.eye_distance,e["eye_dist"],"eye distance");
  const auto fitted=fit_head_points(points(j["robot"]),stdh);for(const auto&[n,p]:fitted)compare(p,vector(j["fit"][n]),"fit "+n);
  auto names=j["names"].get<std::vector<std::string>>();
  for(size_t t=0;t<j["P"].size();++t)compare_points(human_head_points(stdh,names,vec3(j["P"][t][0]),matrix(j["R"][t][0]),vec3(j["rest"][0]),vec3(j["rest"][1]),vec3(j["rest"][2])),j["human"][t],"human head");
}
}
int main(int argc,char**argv){try{
  if(argc<2)throw std::runtime_error("usage: test_reference fixture.json [--exact] [--singular-only]");
  bool singular=false;
  std::cout<<"HOI elementary_math="<<(numpy_exp_uses_svml()?"numpy-2.5.5-svml-avx512":"scalar-libm")<<'\n';
  for(int i=2;i<argc;++i){
    const std::string option=argv[i];
    if(option=="--exact" && !exact)exact=true;
    else if(option=="--singular-only" && !singular)singular=true;
    else throw std::runtime_error("unknown or repeated reference mode: "+option);
  }
  std::ifstream in(argv[1]);Json all;in>>all;
  rows(all.at("rows"),singular,exact && !singular);
  if(!singular){
  knees(all.at("knees"));leg_rows(all.at("leg_rows"));objects(all.at("objects"));head(all.at("head"));
  const auto&d=all.at("directions");for(size_t t=0;t<d["u"].size();++t)for(int s=0;s<2;++s)compare(target_direction(vec3(d["u"][t][s]),matrix(d["Rh"][t]),matrix(d["Rr"][t])),vector(d["target"][t][s]),"torso transfer");
  for(const auto&j:all.at("blend")){std::vector<unsigned char> mask;for(const auto&v:j["mask"])mask.push_back(v.get<bool>());compare(contact_blend(mask,j["ramp"]),vector(j["expected"]),"contact ramp");}
  }
  for(const auto&[name,s]:stage_statistics)std::cout<<std::setprecision(17)<<"stage="<<name<<" compared="<<s.compared<<" differing_values="<<s.differing_values<<" differing_bytes="<<s.differing_bytes<<" max_abs="<<s.max_abs<<'\n';
  std::cout<<std::setprecision(17)<<"HOI oracle mode="<<(exact?"exact":"tolerance")
    <<" scope="<<(singular?"singular-only":(exact?"all":"regular"))
    <<" compared="<<statistics.compared<<" compared_bytes="<<statistics.compared*sizeof(double)
    <<" differing_values="<<statistics.differing_values<<" differing_bytes="<<statistics.differing_bytes
    <<" nonfinite="<<statistics.nonfinite<<" max_abs="<<statistics.max_abs<<'\n';
  if(exact && (statistics.differing_bytes || statistics.nonfinite)){
    std::cerr<<"FAIL: original HOI fixture is not byte-identical\n";return 1;
  }
  std::cout<<(exact?"Byte-identical fixture check passed":"Tolerance formula check passed; NOT bitwise acceptance")<<'\n';
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
