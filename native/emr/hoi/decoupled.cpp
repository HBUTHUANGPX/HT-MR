#include "decoupled.hpp"
#include "native_hand_scenes.hpp"
#include "floating_overlap.hpp"
#include "floating_obstacles.hpp"
#include "object_pieces.hpp"
#include "../dexterous/cavity_object_parts.hpp"
#include "../locomotion/batch.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <stdexcept>

namespace htmr::emr::hoi {
namespace {
using V=umr::Value;
using Clock=std::chrono::steady_clock;
const V& field(const V&v,const char*k){auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("decoupled missing field: ")+k);return *p;}
double number(const V&v,const char*k){const auto&n=field(v,k);if(n.kind!=V::Kind::Float&&n.kind!=V::Kind::Integer)throw std::invalid_argument(std::string("decoupled number required: ")+k);double x=n.kind==V::Kind::Float?n.real:std::stod(n.text);if(!std::isfinite(x))throw std::invalid_argument("decoupled nonfinite setting");return x;}
umr::Array array(const Matrix&q){Matrix::Index n=0;std::vector<double>values(q.size());for(int t=0;t<q.rows();++t)for(int j=0;j<q.cols();++j)values[n++]=q(t,j);std::vector<std::byte>bytes(values.size()*sizeof(double));if(!bytes.empty())std::memcpy(bytes.data(),values.data(),bytes.size());return umr::make_array("<f8",{size_t(q.rows()),size_t(q.cols())},false,std::move(bytes));}
std::vector<HandPoints> load_parts(const std::filesystem::path&folder){
 std::vector<std::filesystem::path>files;std::ifstream f(folder/"collision.json");
 if(f){const auto manifest=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));const auto&geoms=field(manifest,"geoms");if(geoms.kind!=V::Kind::Array)throw std::invalid_argument("convex parts geoms must be an array");for(const auto&g:geoms.items){const auto&file=field(g,"file");if(file.kind!=V::Kind::String||file.text.empty())throw std::invalid_argument("convex part requires file");files.push_back(folder/file.text);}}
 else for(const auto*name:{"mesh.stl","mesh.obj"})if(std::filesystem::is_regular_file(folder/name)){files.push_back(folder/name);break;}
 if(files.empty())throw std::invalid_argument("no convex parts under "+folder.string());
 std::vector<HandPoints>out;for(const auto&file:files)out.push_back(load_hand_mesh(file).vertices);return out;
}
}

DecoupledMethod::DecoupledMethod(RunnerOptions options,CombinedHoiRobot combined,const V&overrides,
 std::filesystem::path thumb,std::filesystem::path evaluator):options_(std::move(options)),combined_(std::move(combined)),thumb_(std::move(thumb)),evaluator_(std::move(evaluator)){
 config_=umr::parse_json(R"({"body_robot":null,"hand":null,"variant":"surface","variant_without_parts":"fast","couple":"auto","object_parts":null,"object_parts_arctic":null,"object_parts_humoto":null,"object_max_planes":32,"delta_max_mm_with_parts":4.5})");
 config_.set("body_robot",V::string(combined_.body_name));config_.set("hand",V::string(combined_.hand_name));
 if(overrides.kind!=V::Kind::Object)throw std::invalid_argument("decoupled settings must be an object");
 for(const auto&[key,value]:overrides.entries){if(!config_.find(key))throw std::invalid_argument("decoupled unknown setting: "+key);config_.set(key,value);}
 if(field(config_,"body_robot").text!=combined_.body_name||field(config_,"hand").text!=combined_.hand_name)throw std::invalid_argument("decoupled body/hand conflicts with combined robot");
 for(auto key:{"variant","variant_without_parts"}){const auto&v=field(config_,key);if(v.kind!=V::Kind::String||(v.text!="surface"&&v.text!="fast"&&v.text!="keypoints"&&v.text!="interaction_mesh"))throw std::invalid_argument("decoupled invalid hand variant");}
 const auto&couple=field(config_,"couple");if(couple.kind!=V::Kind::Bool&&(couple.kind!=V::Kind::String||couple.text!="auto"))throw std::invalid_argument("decoupled couple must be auto, true or false");
 for(auto key:{"object_parts","object_parts_arctic","object_parts_humoto"}){const auto&v=field(config_,key);if(v.kind!=V::Kind::Null&&(v.kind!=V::Kind::String||v.text.empty()))throw std::invalid_argument("decoupled object parts must be a path or null");}
 const double planes=number(config_,"object_max_planes");if(planes<4||planes>2147483647||planes!=std::floor(planes)||number(config_,"delta_max_mm_with_parts")<0)throw std::invalid_argument("decoupled invalid collision settings");
 if(options_.config_root.empty())options_.config_root=(options_.repository_root.empty()?std::filesystem::current_path():options_.repository_root)/"configs/emr";
 options_.robot=combined_.body_name;options_.human_model="smplx";options_.self_collision=false;
}

HoiResult DecoupledMethod::retarget(const GrabHoiInput&input,const std::string&clip) const {
 return solve(input.body,input.object,grab_hand_scenes(input),input.source_frames,"grab",clip,field(input.meta,"object").text,{"object"});
}
HoiResult DecoupledMethod::retarget(const NativeHoiInput&input) const {
 if(!input.body)throw std::invalid_argument("decoupled input requires body motion");
 std::vector<std::string>names;for(auto id:input.selected_bodies)names.push_back(input.raw_bodies.at(id).name);
 auto clip=input.sequence;std::replace(clip.begin(),clip.end(),'/','_');
 return solve(input.body->motion,input.object,native_hoi_hand_scenes(input),input.source_frames,input.dataset,clip,field(input.metadata,"object").text,names);
}

HoiResult DecoupledMethod::solve(const HumanMotion&motion,const MeshClip&object,std::array<HandPairInput,2>scenes,
 const std::vector<int64_t>&frames,const std::string&dataset,const std::string&clip,const std::string&object_name,const std::vector<std::string>&part_names) const {
 const size_t T=motion.num_frames();if(!T||frames.size()!=T||object.object_poses.size()!=T)throw std::invalid_argument("decoupled input frame counts");
 if(dataset!="grab"&&dataset!="arctic"&&dataset!="humoto")throw std::invalid_argument("decoupled unsupported dataset");
 const char*parts_key=dataset=="humoto"?"object_parts_humoto":(dataset=="arctic"||object.parts.size()>1)?"object_parts_arctic":"object_parts";
 const auto&parts=field(config_,parts_key);const bool has_parts=parts.kind!=V::Kind::Null;
 const std::string preset=field(config_,has_parts?"variant":"variant_without_parts").text;
 const bool keypoints=preset=="keypoints"||preset=="interaction_mesh";
 if(!has_parts&&(keypoints||preset=="surface"))throw std::invalid_argument("decoupled floating preset requires object parts; use variant_without_parts=fast");
 if(has_parts){
  for(size_t b=0;b<scenes[0].contact.bodies.size();++b){auto folder=std::filesystem::path(parts.text)/object_name;if(object.parts.size()>1)folder/=part_names.at(b);auto convex=load_parts(folder);scenes[0].contact.bodies[b].convex_parts=convex;for(auto&part:convex)for(auto&p:part)p.x()=-p.x();scenes[1].contact.bodies.at(b).convex_parts=std::move(convex);}
 }
 const auto hand=load_hand_robot_spec(options_.config_root/"robots"/(combined_.hand_name+".json"),options_.assets_root);
 auto hand_options=load_hand_pipeline_options(options_.config_root/"dexterous"/("mano_to_"+combined_.hand_name+".json"),keypoints?"fast":preset,has_parts);
 hand_options.variant=preset;hand_options.articulated_object=object.parts.size()>1;hand_options.object_max_planes=int(number(config_,"object_max_planes"));
 if(has_parts)hand_options.preparation.sequence.solve.cost.delta_max_mm=number(config_,"delta_max_mm_with_parts");
 if(preset=="surface"){hand_options.surface.float32_limits=true;hand_options.filter_frame_window=0;hand_options.filter_frame_follow=false;hand_options.surface.surface_wt=40.;hand_options.surface.surface_wt_bodies=-1.;}
 HandThumbMap thumb;if(!keypoints)thumb=load_hand_thumb_map(thumb_.empty()?options_.config_root/"dexterous/thumb_maps"/(combined_.hand_name+"_grab_s1.json"):thumb_);
 // Without object parts retain measured proximity contacts, but let the hand
 // pipeline construct its per-frame pseudo-object instead of decomposing meshes.
 if(!has_parts)for(auto&s:scenes){const auto human=prepare_human_hand(s.human.motion,s.human.surface,s.human.mapping,hand.side);s.contact.weights=hand_proximity_contact(human.surface.vertices,s.contact.bodies,s.contact.threshold,s.contact.ray_retry_seed).weights;s.contact.bodies.clear();}
 LocomotionRunner body(options_,load_hoi_body_config(options_.config_root,combined_,V::object()));
 const auto start=Clock::now();auto body_res=retarget_many(body,{motion}).front();
 HoiResult out;out.robot=combined_.name;out.method="decoupled";out.clip=clip;out.fps=motion.fps;out.frames=frames;out.part_names=part_names;
 out.timing.set("body_solve_s",field(body_res.timing,"batch_solve_s"));out.timing.set("body_compile_s",field(body_res.timing,"batch_compile_s"));out.timing.set("body_wall_s",V::floating(std::chrono::duration<double>(Clock::now()-start).count()));
 std::array<HandPipelineResult,2>hands;
 for(int side=0;side<2;++side){const auto&s=scenes[side];hands[side]=keypoints?run_hand_keypoints(hand,s.human,s.contact,hand_options.interaction,hand_options.contact):run_hand_pipeline(hand,s.human,s.contact,thumb,hand_options);}
 const auto geometry=derive_hand_production_geometry(hand);
 const auto&couple=field(config_,"couple");
 // Like the reference, fast has no keypoint warm prior; keypoints reports
 // overlap but keeps its independent objective rather than running surface.
 if(couple.truth()&&(preset=="surface"||keypoints)){
  auto evaluator=evaluator_.empty()?compose_head_evaluator(options_.config_root,options_.assets_root,combined_):load_head_evaluator(evaluator_,combined_.humanoid);
  BodyStage binding_body(options_,combined_,V::object());
  const std::array<Matrix,2>independent={hands[0].q,hands[1].q};
  const auto overlap=floating_hand_overlap(evaluator,combined_,binding_body.bindings(),geometry.solver.joint_names,independent);
  for(const char*side:{"right","left"})out.diagnostics.set(std::string(side)+"_hand_hand_max_mm",V::floating(1000.*overlap.maxCoeff()));
  if(keypoints){for(const char*side:{"right","left"})out.diagnostics.set(std::string(side)+"_coupled",V::string("not available for keypoints"));}
  else if(couple.kind==V::Kind::Bool||1000.*overlap.maxCoeff()>5.){
   if(hand_options.init_source!="keypoints")throw std::invalid_argument("HOI coupled pass requires keypoint warm prior");
   DexterousHandModel model(geometry.solver,hand.urdf.string(),hand_options.cluster_size);
   for(int side=0;side<2;++side){const auto&scene=scenes[side];
    HandObjectPartsOptions object_options;object_options.max_planes=hand_options.object_max_planes;object_options.near_hand_m.reset();
    HandObjectPartsTrace raw;prepare_hand_object_parts(scene.contact.bodies,T,{},object_options,&raw);
    std::vector<HandObjectConvexBody>convex;for(size_t b=0;b<scene.contact.bodies.size();++b)convex.push_back({raw.decomposed_vertices.at(b),scene.contact.bodies[b].poses});
    if(convex.size()==1&&!hand_options.articulated_object&&hand_options.surface.cavity_plug_mm>=0&&!hands[side].metric_solids.empty()&&hands[side].metric_solids[0]){HandCavityPartsOptions cavity;cavity.min_depth_m=.001*hand_options.surface.cavity_plug_mm;cavity.max_planes=object_options.max_planes;auto plugs=prepare_hand_cavity_parts(*hands[side].metric_solids[0],cavity);convex[0].parts.insert(convex[0].parts.end(),plugs.parts.begin(),plugs.parts.end());}
    const auto count=convex.size();auto other=floating_hand_obstacles(model,hands[1-side].q,combined_.hand_mirror);convex.insert(convex.end(),std::make_move_iterator(other.begin()),std::make_move_iterator(other.end()));
    HandObjectPartsTrace trace;auto constraints=prepare_hand_convex_parts(convex,T,{},object_options,&trace);
    const double grow=.001*(2.+std::max(0.,hand_options.preparation.sequence.solve.cost.delta_max_mm-2.));inflate_floating_obstacles(constraints,trace,count,object_options.max_planes,grow);
    const auto prior=hands[side].q;const double independent_s=hands[side].solve_seconds;
    hands[side]=run_hand_pipeline(hand,scene.human,scene.contact,thumb,hand_options,constraints,nullptr,nullptr,nullptr,nullptr,{},nullptr,&prior);hands[side].solve_seconds+=independent_s;
    out.diagnostics.set(side?"left_coupled":"right_coupled",V::string(side?"second pass against the right hand":"second pass against the left hand"));
   }
   const std::array<Matrix,2>coupled={hands[0].q,hands[1].q};const auto after=floating_hand_overlap(evaluator,combined_,binding_body.bindings(),geometry.solver.joint_names,coupled);
   for(const char*side:{"right","left"}){out.diagnostics.set(std::string(side)+"_hand_hand_max_mm_independent",V::floating(1000.*overlap.maxCoeff()));out.diagnostics.set(std::string(side)+"_hand_hand_max_mm",V::floating(1000.*after.maxCoeff()));}
  }
 }
 std::map<std::string,int>columns;for(const auto&[name,child]:field(combined_.humanoid,"joint_to_child").entries){if(!columns.emplace(name,7+out.joint_names.size()).second)throw std::invalid_argument("decoupled duplicate joint");out.joint_names.push_back(name);}
 out.q=Matrix::Zero(T,7+out.joint_names.size());out.q.leftCols(7)=body_res.q.leftCols(7);std::vector<bool>written(out.joint_names.size(),false);
 auto copy=[&](const std::string&name,const Matrix&q,int col){const int dest=columns.at(name);if(written.at(dest-7))throw std::invalid_argument("decoupled duplicate joint assignment");written[dest-7]=true;out.q.col(dest)=q.col(col);};
 for(size_t j=0;j<body_res.joint_names.size();++j)copy(body_res.joint_names[j],body_res.q,7+j);
 for(int side=0;side<2;++side){const auto&q=hands[side].q;if(q.rows()!=int(T)||q.cols()!=6+int(geometry.solver.joint_names.size())||!q.allFinite())throw std::invalid_argument("decoupled floating hand dimensions");
  for(size_t j=0;j<geometry.solver.joint_names.size();++j){const auto it=std::find(combined_.hand_joints[0].begin(),combined_.hand_joints[0].end(),geometry.solver.joint_names[j]);if(it==combined_.hand_joints[0].end())throw std::invalid_argument("decoupled unknown hand joint");copy(combined_.hand_joints[side].at(it-combined_.hand_joints[0].begin()),q,6+j);}
  const std::string name=side?"left":"right";out.extra.emplace_back("floating_q_"+name,array(q));out.timing.set(name+"_hand_solve_s",V::floating(hands[side].solve_seconds));out.timing.set(name+"_hand_compile_s",V::floating(0));out.diagnostics.set(name+"_hand_feasible_frames",hoi_hand_feasible_frames(hands[side],keypoints));out.diagnostics.set(name+"_hand_preset",V::string(preset));out.diagnostics.set(name+"_floating_wrist",V::string("dropped (fingers copied onto the body's wrist)"));
 }
 if(std::find(written.begin(),written.end(),false)!=written.end()||!out.q.allFinite())throw std::invalid_argument("decoupled incomplete/nonfinite trajectory");
 const auto&params=field(body_res.meta,"clip_params");const auto scene=SceneMap::from_clip_params(number(params,"leg_scale"),number(params,"upper_scale"),number(params,"floor_dz"));
 for(const auto&p:object.object_poses)out.object_poses.push_back(scene.pose(p));for(const auto&part:object.parts){out.part_poses.emplace_back();for(const auto&p:part.poses)out.part_poses.back().push_back(scene.pose(p));}
 out.object_scale=1.;out.table_scale=scene.scale;if(object.table){out.table_poses.emplace();for(const auto&p:object.table->poses)out.table_poses->push_back(scene.pose(p));}
 const double solve_s=number(out.timing,"body_solve_s")+hands[0].solve_seconds+hands[1].solve_seconds;out.timing.set("solve_s",V::floating(solve_s));out.timing.set("frames",V::floating(T));out.timing.set("fps",V::floating(T/std::max(solve_s,1e-12)));out.timing.set("compile_s",field(out.timing,"body_compile_s"));
 auto scene_meta=V::object(),offset=V::array();for(int k=0;k<3;++k)offset.items.push_back(V::floating(scene.offset[k]));scene_meta.set("scale",V::floating(scene.scale));scene_meta.set("offset",offset);
 out.meta.set("method",V::string("decoupled"));out.meta.set("scene_map",scene_meta);out.meta.set("clip_params",params);out.meta.set("body_config",field(body.config(),"path"));out.meta.set("body_robot",V::string(combined_.body_name));out.meta.set("self_collision",V::logical(false));out.meta.set("hand",V::string(combined_.hand_name));out.meta.set("variant",V::string(preset));out.meta.set("dexterous_mode",V::string(has_parts?"hand_mesh_object_mesh":"hand_mesh_only"));out.meta.set("object_parts",has_parts?V::string(std::filesystem::path(parts.text).filename().string()):V{});
 return out;
}
}
