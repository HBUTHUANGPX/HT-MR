#include "hand_metrics.hpp"
#include <bit>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <cmath>
using namespace htmr::emr;
using J=umr::Value;
const J& at(const J&v,const std::string&k){auto*p=v.find(k);if(!p)throw std::runtime_error("missing "+k);return *p;}
double num(const J&v){return v.kind==J::Kind::Integer?std::stod(v.text):v.real;}
Eigen::Vector3d vec(const J&v){return {num(v.items.at(0)),num(v.items.at(1)),num(v.items.at(2))};}
HandMesh mesh(const J&v){HandMesh m;for(auto&p:at(v,"vertices").items)m.vertices.push_back(vec(p));for(auto&f:at(v,"faces").items)m.faces.push_back(vec(f).cast<int>());return m;}
size_t checked=0,failed=0;
void compare(const J&a,const J&b,const std::string&path){
 bool ok=true;
 if(b.kind==J::Kind::String&&b.text=="NaN")ok=a.kind==J::Kind::Float&&std::isnan(a.real);
 else if(b.kind==J::Kind::String&&(b.text=="Infinity"||b.text=="-Infinity")){ok=a.kind==J::Kind::Float&&std::isinf(a.real)&&(std::signbit(a.real)==(b.text=="-Infinity"));++checked;}
 else if(b.kind==J::Kind::Float||b.kind==J::Kind::Integer){ok=(a.kind==J::Kind::Float||a.kind==J::Kind::Integer)&&std::bit_cast<uint64_t>(num(a))==std::bit_cast<uint64_t>(num(b));++checked;}
 else if(b.kind==J::Kind::Object){for(auto&[k,v]:b.entries){if(auto*p=a.find(k))compare(*p,v,path+"."+k);else{ok=false;std::cerr<<"missing "<<path<<"."<<k<<'\n';}}}
 else if(b.kind==J::Kind::Array){ok=a.kind==b.kind&&a.items.size()==b.items.size();if(ok)for(size_t i=0;i<b.items.size();++i)compare(a.items[i],b.items[i],path+"["+std::to_string(i)+"]");}
 else ok=a.kind==b.kind&&a.text==b.text&&a.boolean==b.boolean;
 if(!ok){if(failed<30)std::cerr<<path<<" actual="<<a.json()<<" expected="<<b.json()<<'\n';++failed;}
}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage fixture.json");std::ifstream f(argv[1]);if(!f)throw std::runtime_error(std::string("cannot open hand metrics fixture: ")+argv[1]);auto asset=[&](const std::string& original){auto adjacent=std::filesystem::path(argv[1]).parent_path()/std::filesystem::path(original).filename();return std::filesystem::exists(adjacent)?adjacent.string():original;};J root=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 if(auto*cases=root.find("primitives")){for(auto&c:cases->items){HandProductionGeometry g;g.spec.urdf=asset(at(c,"urdf").text);g.solver.link_names={"palm","index"};g.solver.joint_names={"hinge"};DexterousHandPad pad;pad.link=0;g.solver.pads.push_back(pad);auto m=prepare_hand_metrics_model(g);auto&mesh=m.pad_components[0][0];HandPoints pts;for(auto&p:at(c,"points").items)pts.push_back(vec(p));J d=J::array();for(double x:hand_metrics_mesh_distance(mesh,pts))d.items.push_back(J::floating(x));compare(d,at(c,"distance"),at(c,"kind").text+".distance");}std::cout<<"checked="<<checked<<" mismatches="<<failed<<'\n';return failed?1:0;}
 if(root.kind==J::Kind::Array){for(auto&c:root.items){auto m=mesh(at(c,"mesh"));HandPoints p;for(auto&v:at(c,"points").items)p.push_back(vec(v));auto d=hand_metrics_mesh_distance(m,p);J a=J::array();for(double x:d)a.items.push_back(J::floating(x));compare(a,at(c,"distance"),at(c,"name").text+".distance");auto p2=p;for(auto&v:p2)v+=Eigen::Vector3d(.002,.001,0);auto pen=hand_metrics_penetration({p,p2},{m,{}});a=J::array();for(double x:pen)a.items.push_back(J::floating(x));compare(a,at(c,"penetration"),at(c,"name").text+".penetration");}std::cout<<"checked="<<checked<<" mismatches="<<failed<<'\n';return failed?1:0;}
 std::vector<HandClipMetrics> results;
 HandMetricsModel m;m.robot=RobotKinematics::from_urdf(asset(at(root,"urdf").text),{"hinge"});m.geometry.solver.link_names={"palm","index"};m.geometry.solver.joint_names={"hinge"};m.geometry.region_pad.fill(-1);m.geometry.region_pad[15]=m.geometry.region_pad[16]=0;m.geometry.region_pad[3]=m.geometry.region_pad[4]=1;m.pad_finger={"palm","index"};
 for(int i=0;i<2;++i){DexterousHandPad p;p.link=i;std::vector<bool> pal;for(size_t j=0;j<at(root,"samples").items.size();++j){DexterousHandSample s;s.point=vec(at(root,"samples").items[j]);s.normal=vec(at(root,"normals").items[j]);s.valid=s.solver_valid=true;p.samples.push_back(s);pal.push_back(root.find("palmar")?at(root,"palmar").items.at(j).boolean:j%2==0);m.geometry.solver.surface.push_back({i,s.point});}m.geometry.solver.pads.push_back(p);m.geometry.palmar_masks.push_back(pal);m.pad_components.push_back({mesh(at(root,"mesh"))});}
 m.geometry.spec.urdf=asset(at(root,"urdf").text);m.geometry.spec.fingers[1].segments[0]="index";m=prepare_hand_metrics_model(m.geometry);if(auto*p=root.find("robot_config"))m=prepare_hand_metrics_model(load_hand_robot_spec(p->text,at(root,"assets").text));
 for(auto&c:at(root,"cases").items){const auto&jq=at(c,"q");Eigen::MatrixXd q(jq.items.size(),m.robot.nv());for(int t=0;t<q.rows();++t)for(int j=0;j<q.cols();++j)q(t,j)=num(jq.items[t].items[j]);HandAnchors a(q.rows());for(int t=0;t<q.rows();++t)for(int r=0;r<18;++r){auto&v=at(c,"anchors").items[t].items[r].items;for(int j=0;j<3;++j){a[t][r].point[j]=num(v[j]);a[t][r].direction[j]=num(v[j+3]);}a[t][r].force=num(v[6]);a[t][r].active=num(v[7])!=0;}
 std::vector<HandObjectBody>bodies;for(auto&b:at(c,"bodies").items){HandObjectBody o;o.mesh=mesh(b);for(auto&p:at(b,"poses").items){Eigen::Matrix4d P;for(int i=0;i<4;++i)for(int j=0;j<4;++j)P(i,j)=num(p.items[i].items[j]);o.poses.push_back(P);}bodies.push_back(o);}
 std::vector<std::optional<HandCavitySolid>> solids;for(auto&s:at(c,"solids").items){if(s.kind==J::Kind::Null){solids.push_back({});continue;}HandCavitySolid g;g.origin=vec(at(s,"origin"));g.pitch=num(at(s,"pitch"));g.shape=vec(at(s,"shape")).cast<int>();for(auto&d:at(s,"depth").items)g.depth.push_back(float(num(d)));solids.push_back(g);}
 HandMetricsOptions o;o.name=at(c,"name").text;o.eq15=at(c,"eq15").text;auto result=evaluate_hand_clip(m,q,a,bodies,solids,o);if(auto*f=c.find("field")){HandMetricConvexField field;field.points.emplace_back();for(auto&p:at(*f,"points").items)field.points[0].push_back(vec(p));for(auto&p:at(*f,"poses").items){Eigen::Matrix4d P;for(int i=0;i<4;++i)for(int j=0;j<4;++j)P(i,j)=num(p.items[i].items[j]);field.poses.push_back(P);}result=evaluate_hand_field_clip(m,q,a,field,o);}results.push_back(result);compare(result.to_value(),at(c,"expected"),*o.name);compare(result.with_delta_c(.004,m.pad_finger).summary(),at(c,"retarget"),*o.name+".retarget");
 }
 if(auto*p=root.find("aggregate"))compare(aggregate_hand_metrics(results),*p,"aggregate");
 if(auto*p=root.find("combined")){std::vector<HandClipMetrics>a(results.begin(),results.begin()+5),b(results.begin()+5,results.end());compare(combine_hand_metric_beds({aggregate_hand_metrics(a),aggregate_hand_metrics(b)}),*p,"combined");}
 std::cout<<"checked="<<checked<<" mismatches="<<failed<<'\n';return failed?1:0;
 }catch(std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
