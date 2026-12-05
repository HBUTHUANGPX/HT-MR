#include "pipeline_config.hpp"
#include <cmath>
#include <fstream>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
using V=umr::Value;
double number(const V&v,const char*name){const auto*p=v.find(name);if(!p||(p->kind!=V::Kind::Float&&p->kind!=V::Kind::Integer))throw std::invalid_argument(std::string("HOI: number required ")+name);double x=p->kind==V::Kind::Float?p->real:std::stod(p->text);if(!std::isfinite(x))throw std::invalid_argument("HOI: nonfinite option");return x;}
}
V load_hoi_pipeline_config(const std::filesystem::path&root,const CombinedHoiRobot&r,const V&overrides){
 if(overrides.kind!=V::Kind::Object)throw std::invalid_argument("HOI overrides must be object");
 std::ifstream f(root/"hoi/hand_first.json");if(!f)throw std::invalid_argument("HOI defaults file missing");
 auto out=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 if(out.kind!=V::Kind::Object)throw std::invalid_argument("HOI defaults must be object");
 for(const auto&[key,value]:overrides.entries){if(!out.find(key))throw std::invalid_argument("HOI unknown setting: "+key);out.set(key,value);}
 auto*hand=out.find("hand");auto*body=out.find("body_config");
 if(!hand||!body)throw std::invalid_argument("HOI defaults lacks robot fields");
 if(hand->kind==V::Kind::Null)out.set("hand",V::string(r.hand_name));
 else if(hand->kind!=V::Kind::String||hand->text!=r.hand_name)throw std::invalid_argument("HOI hand setting conflicts with robot");
 if(body->kind==V::Kind::Null)out.set("body_config",V::string("smplx_to_"+r.body_name));
 return out;
}
ObjectTrajectoryOptions hoi_object_options(const V&cfg){
 ObjectTrajectoryOptions o;o.near_m=number(cfg,"near_m");o.far_m=number(cfg,"far_m");
 o.near_position_sigma=number(cfg,"near_pos_sigma_frames");o.near_rotation_sigma=number(cfg,"near_rot_sigma_frames");
 o.free_sigma=number(cfg,"free_sigma_frames");o.palm_free_scale=number(cfg,"palm_free_scale");o.rest_speed=number(cfg,"rest_speed_mps");
 const double ramp=number(cfg,"contact_ramp");if(ramp<0||ramp>2147483647||ramp!=std::floor(ramp))throw std::invalid_argument("HOI invalid contact ramp");o.contact_ramp=static_cast<int>(ramp);return o;
}
}
