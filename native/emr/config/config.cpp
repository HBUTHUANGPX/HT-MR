#include "config.hpp"
#include <fstream>
#include <sstream>
#include <cmath>
#include <set>
namespace htmr::emr {
namespace {
using V=ConfigValue;
V json(const char*s){return umr::parse_json(s);}
const V& required(const V&v,const std::string&k){auto*p=v.find(k);if(!p)throw std::invalid_argument("missing config field: "+k);return *p;}
V get(const V&v,const std::string&k,V fallback={}){auto*p=v.find(k);return p?*p:fallback;}
V object(const V&v,const std::string&k){return get(v,k,V::object());}
void defaults(V&v,const char*s){for(auto&[k,x]:json(s).entries)if(!v.find(k))v.set(k,x);}
double number(const V&v){if(v.kind==V::Kind::Float)return v.real;if(v.kind==V::Kind::Bool)return v.boolean?1:0;return std::stod(v.text);}
double norm(const V&v){double n=0;for(auto&x:v.items)n+=number(x)*number(x);return std::sqrt(n);}
V rename(V v,const V&m){if(v.kind==V::Kind::Array){for(auto&x:v.items)x=rename(x,m);}else if(v.kind==V::Kind::String){if(auto*p=m.find(v.text))v=*p;}return v;}
void mapped(V&v,const char*k,const char*def,const V&m){v.set(k,rename(get(v,k,json(def)),m));}
V only(const V& v,const char* keys){V out=V::object();std::istringstream in(keys);std::string key;while(in>>key)out.set(key,required(v,key));return out;}
V read(const std::filesystem::path&p){std::ifstream f(p);if(!f)throw std::runtime_error("config not found: "+p.string());std::ostringstream s;s<<f.rdbuf();return umr::parse_json(s.str());}
}
ConfigValue apply_joint_map(ConfigValue out,const ConfigValue&m){
 auto frames= get(out,"frames",V::array());for(auto&f:frames.items){f.set("human",rename(required(f,"human"),m));if(get(f,"human_rot").kind!=V::Kind::Null)f.set("human_rot",rename(required(f,"human_rot"),m));}if(out.find("frames"))out.set("frames",frames);
 auto sc=object(out,"scaling");mapped(sc,"hip_center","[\"left_hip\",\"right_hip\"]",m);for(auto key:{"leg","upper"}){auto c=object(sc,key);if(c.find("human")){c.set("human",rename(required(c,"human"),m));sc.set(key,c);}}out.set("scaling",sc);
 auto fl=object(out,"floor");mapped(fl,"human_ankles","[\"left_ankle\",\"right_ankle\"]",m);out.set("floor",fl);
 auto cl=object(out,"contact_lock");mapped(cl,"ankles","[\"left_ankle\",\"right_ankle\"]",m);mapped(cl,"toes","[\"left_foot\",\"right_foot\"]",m);out.set("contact_lock",cl);
 auto af=object(out,"arm_frames");mapped(af,"chains","[[\"left_shoulder\",\"left_elbow\",\"left_wrist\"],[\"right_shoulder\",\"right_elbow\",\"right_wrist\"]]",m);out.set("arm_frames",af);
 auto rc=object(out,"rest_calibration");if(rc.find("bones")){V b=V::object();for(auto&[k,s]:required(rc,"bones").entries){V x=s;x.items.at(0)=rename(x.items.at(0),m);b.set(rename(V::string(k),m).text,x);}rc.set("bones",b);out.set("rest_calibration",rc);}return out;
}
ConfigValue resolve_config_dict(ConfigValue data,const std::filesystem::path&root,int depth){
 if(!data.find("base"))return data;if(depth>4)throw std::invalid_argument("config 'base' chain is too deep");
 auto base=resolve_config_dict(read(root/required(data,"base").text),root,depth+1);
 auto map=object(data,"joint_map");if(map.truth())base=apply_joint_map(base,map);
 for(auto&[k,v]:data.entries)if(k!="base"&&k!="joint_map")base.set(k,v);
 base.set("base",required(data,"base"));return base;
}
ConfigValue locomotion_config(const ConfigValue&data,const std::string&path){
 V out=V::object();for(auto k:{"human_model","robot"})out.set(k,required(data,k));out.set("name",get(data,"name",V::string(path.empty()?"locomotion":std::filesystem::path(path).stem().string())));out.set("description",get(data,"description",V::string("")));out.set("path",path.empty()?V{}:V::string(path));
 auto frames=required(data,"frames");std::set<std::string>links;int roots=0;
 for(auto&f:frames.items){for(auto k:{"robot","human","pos_weight","rot_weight"})required(f,k);defaults(f,R"({"position":"upper","rot_offset_wxyz":[1,0,0,0],"human_rot":null})");auto p=required(f,"position").text;if(p!="upper"&&p!="leg"&&p!="root")throw std::invalid_argument("invalid frame position");roots+=p=="root";if(!links.insert(required(f,"robot").text).second)throw std::invalid_argument("a robot link is tracked twice");if(std::abs(norm(required(f,"rot_offset_wxyz"))-1.)>1e-6)throw std::invalid_argument("rot_offset_wxyz is not a unit quaternion");}
 if(roots!=1)throw std::invalid_argument("exactly one frame must use position 'root'");out.set("frames",frames);
 auto sc=object(data,"scaling");for(auto k:{"leg","upper"}){const auto&c=required(sc,k);required(c,"robot");required(c,"human");}if(!get(sc,"robot_hip_center").truth())throw std::invalid_argument("scaling needs 'robot_hip_center'");defaults(sc,R"({"hip_center":["left_hip","right_hip"]})");out.set("scaling",sc);
 auto fl=object(data,"floor"),con=object(fl,"constraint"),floor=V::object();floor.set("human_ankles",get(fl,"human_ankles",json("[\"left_ankle\",\"right_ankle\"]")));floor.set("constraint",get(con,"enabled",V::logical(true)));floor.set("gain",get(con,"gain",get(data,"gain",V::floating(30))));
 defaults(con,R"({"margin":0,"max_rows":null,"link_points":true,"point_max_rows":null})");for(auto k:{"margin","max_rows","link_points","point_max_rows"})floor.set(k,required(con,k));floor.set("body_points",V{});floor.set("body_rows_per_link",V::integer("4"));auto bp=get(con,"body_points");if(bp.kind!=V::Kind::Null&&get(bp,"enabled",V::logical(true)).truth()){if(get(bp,"source").kind!=V::Kind::String)throw std::invalid_argument("body_points needs source");auto rows=get(bp,"rows_per_link",V::integer("4"));if(number(rows)<1)throw std::invalid_argument("body rows must be positive");floor.set("body_points",required(bp,"source"));floor.set("body_rows_per_link",rows);}out.set("floor",floor);
 auto limits=object(data,"joint_limits"),damping=object(data,"damping");out.set("gain",get(data,"gain",V::floating(30)));out.set("joint_limit_gain",get(limits,"gain",V::floating(10)));out.set("joint_limit_overrides",object(limits,"overrides"));out.set("joint_velocity_overrides",object(limits,"velocity_overrides"));out.set("damping",get(damping,"default",V::floating(10)));V groups=V::object();for(auto&[k,v]:object(damping,"groups").entries){auto a=V::array();a.items={required(v,"joints"),required(v,"value")};groups.set(k,a);}out.set("damping_groups",groups);
 auto collision=object(data,"self_collision");defaults(collision,R"({"max_rows":64,"gain":30,"margin":0,"selection":"spheres","extra_pairs":[],"zero_pose_clearance":false,"penalty":null,"pairs_per_link":1,"multi_links":null,"capsules":null})");const auto selection=required(collision,"selection").text;if(selection!="spheres"&&selection!="links"&&selection!="capsules")throw std::invalid_argument("invalid self_collision selection");if(required(collision,"zero_pose_clearance").truth()&&selection=="spheres")throw std::invalid_argument("zero_pose_clearance needs links or capsules");if(selection=="capsules"&&required(collision,"capsules").kind!=V::Kind::String)throw std::invalid_argument("capsules source required");out.set("self_collision",collision);
 auto smoothing=object(data,"smoothing");out.set("sigma_rot",get(smoothing,"sigma_rot",V::floating(0)));out.set("sigma_pos",get(smoothing,"sigma_pos",V::floating(0)));
 auto solver=object(data,"solver");defaults(solver,R"({"solver_tol":0.00001,"converge_max_iters":300,"converge_tol":0.001,"bucket":1024,"steps_per_frame":1,"root_smooth_weight":0,"sca_smooth_weight":0,"sca_smooth_near":0.01,"sca_smooth_decay":0.85})");if(number(required(solver,"steps_per_frame"))<1)throw std::invalid_argument("steps_per_frame must be >= 1");out.set("solver",solver);
 auto contact=object(data,"contact_lock");defaults(contact,R"({"enabled":false,"ankles":["left_ankle","right_ankle"],"toes":["left_foot","right_foot"],"height_margin":0.03,"speed_thresh":0.3,"floor_percentile":5,"min_frames":3,"blend_frames":3,"ramp_in_frames":0,"target_lock_frames":0,"target_lock_settle":3,"no_slip_weight":0,"no_slip_sigma":0.01,"no_slip_points":0,"plant_weight":0,"plant_gain":null,"plant_margin":null,"plant_sigma":null})");if(number(required(contact,"no_slip_sigma"))<=0)throw std::invalid_argument("no_slip_sigma must be > 0");out.set("contact_lock",contact);
 auto arms=object(data,"arm_frames");defaults(arms,R"({"enabled":false,"chains":[["left_shoulder","left_elbow","left_wrist"],["right_shoulder","right_elbow","right_wrist"]],"forward":[0,0,1],"blend_deg":20})");for(auto&c:required(arms,"chains").items)if(c.items.size()!=3)throw std::invalid_argument("arm_frames chains require triples");auto blend=number(required(arms,"blend_deg"));if(!(blend>0&&blend<90))throw std::invalid_argument("blend_deg must be in (0,90)");out.set("arm_frames",arms);
 auto rest=object(data,"rest_calibration");defaults(rest,R"({"enabled":false,"bones":{}})");for(auto&[joint,spec]:required(rest,"bones").entries){if(spec.items.size()!=2||spec.items[1].items.size()!=3||!(norm(spec.items[1])>0))throw std::invalid_argument("invalid rest_calibration bone");if(required(rest,"enabled").truth()){bool match=false;for(auto&c:required(arms,"chains").items)if(c.items[0].text==joint&&c.items[1].text==spec.items[0].text)match=true;if(!match)throw std::invalid_argument("rest_calibration bone is not shoulder/elbow");}}if(required(rest,"enabled").truth()&&!required(arms,"enabled").truth())throw std::invalid_argument("rest_calibration needs arm_frames");out.set("rest_calibration",rest);
 for(auto&f:out.find("frames")->items)f=only(f,"robot human pos_weight rot_weight position rot_offset_wxyz human_rot");
 out.set("scaling",only(required(out,"scaling"),"leg upper hip_center robot_hip_center"));
 for(auto key:{"leg","upper"}){auto&x=*out.find("scaling")->find(key);x=only(x,"robot human");}
 out.set("self_collision",only(required(out,"self_collision"),"max_rows gain margin selection extra_pairs zero_pose_clearance penalty pairs_per_link multi_links capsules"));
 out.set("solver",only(required(out,"solver"),"solver_tol converge_max_iters converge_tol bucket steps_per_frame root_smooth_weight sca_smooth_weight sca_smooth_near sca_smooth_decay"));
 out.set("arm_frames",only(required(out,"arm_frames"),"enabled chains forward blend_deg"));
 out.set("rest_calibration",only(required(out,"rest_calibration"),"enabled bones"));
 out.set("contact_lock",only(required(out,"contact_lock"),"enabled ankles toes height_margin speed_thresh floor_percentile min_frames blend_frames ramp_in_frames target_lock_frames target_lock_settle no_slip_weight no_slip_sigma no_slip_points plant_weight plant_gain plant_margin plant_sigma"));
 return out;
}
ConfigValue load_locomotion_config(const std::filesystem::path&input,const std::filesystem::path&root){auto p=input;if(!p.is_absolute()&&!std::filesystem::exists(p))p=root/p;const auto abs=std::filesystem::canonical(p),base=std::filesystem::canonical(root);auto rel=abs.lexically_relative(base);auto display=rel.empty()||*rel.begin()==".."?p.filename().generic_string():rel.generic_string();return locomotion_config(resolve_config_dict(read(p),root),display);}
}
