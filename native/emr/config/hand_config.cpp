#include "hand_config.hpp"
#include <fstream>
#include <set>
namespace htmr::emr {
namespace {
using V=ConfigValue;
const V& required(const V&v,const std::string&k){auto*p=v.find(k);if(!p)throw umr::Error("KeyError",k);return *p;}
V get(const V&v,const std::string&k,V fallback){auto*p=v.find(k);return p?*p:std::move(fallback);}
V strings(std::initializer_list<const char*> names){V v=V::array();for(auto*n:names)v.items.push_back(V::string(n));return v;}
void ordered(const V&v,std::initializer_list<const char*> names,const std::string&where){if(v.entries.size()!=names.size())throw umr::Error("ValueError",where+" incorrect keys/order");size_t i=0;for(auto*n:names)if(v.entries[i++].first!=n)throw umr::Error("ValueError",where+" incorrect keys/order");}
}
ConfigValue hand_config(const ConfigValue&data){
 V out=V::object(),fingers=V::object();
 for(auto&[name,spec]:required(data,"fingers").entries){
  V f=V::object();f.set("name",V::string(name));auto segments=required(spec,"segment_links");ordered(segments,{"proximal","middle","distal"},name+" segment_links");f.set("segment_links",segments);
  for(auto*k:{"tip_frame","joints","flexion_joints"})f.set(k,required(spec,k));
  if(required(spec,"flexion_joints").items.size()!=3)throw umr::Error("ValueError",name+": need one flexion joint per segment");
  f.set("abduction_joints",get(spec,"abduction_joints",V::array()));fingers.set(name,f);
 }
 ordered(fingers,{"thumb","index","middle","ring","pinky"},"fingers");
 auto keypoints=required(data,"palm_keypoint_links");ordered(keypoints,{"hand_centre","index_knuckle","middle_knuckle","pinky_knuckle"},"palm_keypoint_links");
 auto geom=umr::parse_json(R"({"pad_spacing":0.0015,"max_pad_samples":2048,"surface_spacing":0.003,"palmar_cos":0.5,"apex_distal_fraction":0.6666666666666666,"apex_plateau_tol":0.001,"belly_radius":0.003,"centerline_band":0.003,"centerline_nodes":17,"capsule_radius_percentile":95.0,"seed":0})");
 for(auto&[k,v]:get(data,"geometry",V::object()).entries){if(!geom.find(k))throw umr::Error("ValueError","unknown geometry parameter "+k);geom.set(k,v);}
 for(auto*k:{"name","urdf","palm_link","semantic_map"})out.set(k,required(data,k));
 out.set("side",get(data,"side",V::string("right")));
 auto sign=get(data,"flexion_sign",V::floating(1.));double x=sign.kind==V::Kind::Float?sign.real:std::stod(sign.text);out.set("flexion_sign",V::floating(x));
 out.set("fingers",fingers);out.set("pad_geometry",get(data,"pad_geometry",V::object()));
 auto palm=V::array();palm.items.push_back(required(data,"palm_link"));out.set("palm_group_links",get(data,"palm_group_links",palm));out.set("palm_keypoint_links",keypoints);
 out.set("capsule_segments",get(data,"capsule_segments",strings({"proximal","middle","distal"})));
 out.set("palm_test_segments",get(data,"palm_test_segments",strings({"middle","distal"})));
 out.set("palm_test_exclude",get(data,"palm_test_exclude",V::array()));out.set("palm_hull_max_planes",get(data,"palm_hull_max_planes",V{}));out.set("geometry",geom);
 out.set("description",get(data,"description",V::string("")));out.set("notes",get(data,"notes",V::array()));return out;
}
ConfigValue load_hand_config(const std::filesystem::path& name,const std::filesystem::path& root){auto path=name.extension()==".json"?name:root/"robots"/(name.string()+".json");std::ifstream f(path);if(!f)throw umr::Error("FileNotFoundError",path.string());return hand_config(umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{})));}
std::vector<std::string> semantic_links(const ConfigValue&config){std::vector<std::string>out;std::set<std::string>seen;for(auto&[k,v]:required(config,"semantic_map").entries)if(v.kind!=V::Kind::Null&&seen.insert(v.text).second)out.push_back(v.text);return out;}
ConfigValue pad_links_of(const ConfigValue&config,const std::string&link){if(auto*p=required(config,"pad_geometry").find(link))return *p;V out=V::array();out.items.push_back(V::string(link));return out;}
}
