#include "hand_pipeline_io.hpp"
#include "retarget_entry.hpp"
#include "human_surface.hpp"
#ifdef HTMR_HAND_METRICS
#include "hand_metrics.hpp"
#endif
#include "hand_mirror.hpp"
#ifdef HTMR_HAND_GRAB
#include "emr/hoi/hand_grab.hpp"
#ifdef HTMR_HAND_DATASETS
#include "emr/hoi/dataset_inputs.hpp"
#include "emr/hoi/hand_input.hpp"
#endif
#endif
#ifdef HTMR_HAND_PAIR
#include "hand_pair.hpp"
#endif
#include "emr/human/numeric.hpp"
#include <fstream>
#include <iostream>
#include <map>
#include <set>
namespace {
using namespace htmr::emr;
using V=umr::Value;
void write_json(const std::filesystem::path& path,const V& value){
 std::ofstream stream(path);stream<<value.json()<<'\n';if(!stream)throw std::runtime_error("cannot write "+path.string());
}
}
int run_legacy_hand_retarget(int argc,char**argv){try{
 if(argc==1||(argc==2&&std::string(argv[1])=="--help")){
  std::cout<<"htmr-emr-hand-retarget --smplx INPUT.npz --models MODEL_ROOT --robot ROBOT.json --assets ASSETS --task TASK.json --thumb THUMB.json --output DIRECTORY [--variant fast] [--contacts CONTACTS.npz] [--sides right|left|both] [--contacts-left CONTACTS.npz] [--pair-rounds 2]\n";
  std::cout<<"Or --grab SEQUENCE --grab-root DATASET --mano MANO_ROOT [--fps 30] instead of --smplx. GRAB consumes raw MANO and original object meshes. Or --arctic SEQUENCE --arctic-root DIR, or --oakink2 PRIMITIVE_JSON --oakink2-root DIR, or --humoto SEQUENCE --humoto-root DIR.\n";
  return argc==1?2:0;
 }
 const std::set<std::string> allowed{"--smplx","--models","--robot","--assets","--task","--thumb","--output","--variant","--contacts","--sides","--contacts-left","--pair-rounds","--grab","--grab-root","--mano","--fps","--arctic","--arctic-root","--oakink2","--oakink2-root","--humoto","--humoto-root"};
 std::map<std::string,std::string> args;
 for(int i=1;i<argc;++i){std::string key=argv[i];
  if(!allowed.contains(key)||i+1==argc||args.contains(key))throw std::invalid_argument("invalid or duplicate argument: "+key);
  args.emplace(key,argv[++i]);
 }
 for(const char* key:{"--models","--robot","--assets","--task","--output"})
  if(!args.contains(key))throw std::invalid_argument(std::string("missing argument: ")+key);
 const std::string requested_variant=args.contains("--variant")?args.at("--variant"):"fast";
 const std::string variant=requested_variant=="keypoints"?"interaction_mesh":requested_variant;
 const bool keypoints=variant=="keypoints"||variant=="interaction_mesh";
 if(!keypoints&&!args.contains("--thumb"))throw std::invalid_argument("missing argument: --thumb");
 const bool raw_grab=args.contains("--grab"),arctic=args.contains("--arctic"),oakink=args.contains("--oakink2"),humoto=args.contains("--humoto");
 const bool grab=raw_grab||arctic||oakink||humoto;
 if(int(raw_grab)+int(arctic)+int(oakink)+int(humoto)+int(args.contains("--smplx"))!=1)throw std::invalid_argument("choose exactly one raw input: --smplx, --grab, --arctic, --oakink2 or --humoto");
 const std::string source_path=args.at(raw_grab?"--grab":arctic?"--arctic":oakink?"--oakink2":humoto?"--humoto":"--smplx");
 auto options=load_hand_pipeline_options(args.at("--task"),variant,grab);
 // The original production loader constructs the initializer in float32.
 options.preparation.initializer_profile=HandInitializerProfile::ProductionFloat32;
 const auto spec=load_hand_robot_spec(args.at("--robot"),args.at("--assets"));
 const auto thumb=keypoints?HandThumbMap{}:load_hand_thumb_map(args.at("--thumb"));
 std::optional<SmplxParams> params;double fps=30;V source_meta=V::object();
#ifdef HTMR_HAND_GRAB
 std::optional<std::array<HandPairInput,2>> grab_scenes;
 if(arctic||oakink||humoto){
#ifdef HTMR_HAND_DATASETS
  if(spec.side!="right"||!args.contains("--mano"))throw std::invalid_argument("raw dataset requires canonical right hand and --mano");
  hoi::NativeHoiInputOptions io;io.body_models=args.at("--models");io.mano_models=args.at("--mano");if(args.contains("--fps"))io.fps=std::stod(args.at("--fps"));
  hoi::NativeHoiInput raw;
  if(arctic)raw=hoi::load_arctic_hoi_input(args.at("--arctic-root"),source_path,io);
  else if(humoto){
#ifdef HTMR_HOI_NATIVE_HUMOTO
   hoi::HumotoInputOptions h;static_cast<hoi::NativeHoiInputOptions&>(h)=io;raw=hoi::load_humoto_hoi_input(args.at("--humoto-root"),source_path,h);
#else
   throw std::invalid_argument("this build lacks the native HUMOTO numerical profile");
#endif
  }
  else {std::ifstream stream(source_path);if(!stream)throw std::invalid_argument("cannot read OakInk2 primitive JSON");auto v=V(umr::parse_json(std::string(std::istreambuf_iterator<char>(stream),{})));auto field=[&](const char*k)->const V&{auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("missing primitive field ")+k);return *p;};hoi::OakInk2Primitive primitive;primitive.id=field("id").text;primitive.sequence=field("sequence").text;primitive.object=field("object").text;primitive.start=std::stoll(field("start").text);primitive.stop=std::stoll(field("stop").text);primitive.metadata=v;raw=hoi::load_oakink2_hoi_input(args.at("--oakink2-root"),primitive,io);}
  fps=raw.fps;source_meta=raw.metadata;options.articulated_object=raw.object.parts.size()>1;
  std::array<HandPairInput,2> scenes;HandContactSourceInput contact;contact.kind=HandContactKind::Proximity;
  if(arctic||oakink){contact.threshold=.0045;options.contact.episode_metadata=true;}
  for(size_t part=0;part<raw.selected_bodies.size();++part){const auto&b=raw.raw_bodies.at(raw.selected_bodies[part]);HandObjectBody object;object.mesh.vertices=b.mesh.vertices;object.mesh.faces=b.mesh.faces;object.poses=raw.object.parts.at(part).poses;contact.bodies.push_back(std::move(object));}
  for(int side=0;side<2;++side){scenes[side].human=mano_hand_input(raw.hands[side].world,raw.hands[side].rest,raw.fps);scenes[side].contact=contact;}
  scenes[1].human=mirror_hand_scene(scenes[1].human);scenes[1].contact=mirror_hand_contacts(contact);grab_scenes=std::move(scenes);
#else
  throw std::invalid_argument("this build lacks native ARCTIC/OakInk2/HUMOTO adapters");
#endif
 }else if(raw_grab){
  if(spec.side!="right")throw std::invalid_argument("GRAB requires canonical right robot config");
  for(const char* key:{"--grab-root","--mano"})if(!args.contains(key))throw std::invalid_argument(std::string("missing argument: ")+key);
  hoi::GrabInputOptions raw_options;
  if(args.contains("--fps")){size_t used=0;raw_options.fps=std::stod(args.at("--fps"),&used);if(used!=args.at("--fps").size())throw std::invalid_argument("invalid --fps");}
  auto raw=hoi::load_grab_hoi_input(source_path,args.at("--grab-root"),args.at("--models"),args.at("--mano"),raw_options);
  fps=raw.object.fps;source_meta=raw.meta;grab_scenes=hoi::grab_hand_scenes(raw);
 }else
#else
 if(grab)throw std::invalid_argument("this build lacks raw GRAB/MANO support");
#endif
 {params=read_smplx_npz(source_path);fps=params->fps;source_meta=params->meta;}
 if(!grab&&(args.contains("--grab-root")||args.contains("--mano")||args.contains("--fps")))throw std::invalid_argument("GRAB-only argument with SMPL-X input");
 if(grab&&(args.contains("--contacts")||args.contains("--contacts-left")))throw std::invalid_argument("GRAB derives contact from raw object meshes");
 const std::string sides=args.contains("--sides")?args.at("--sides"):spec.side;
 if(sides!="right"&&sides!="left"&&sides!="both")throw std::invalid_argument("--sides must be right, left or both");
 if(args.contains("--sides")&&spec.side!="right")throw std::invalid_argument("--sides requires canonical right-hand robot config");
 if(sides!="both"&&args.contains("--pair-rounds"))throw std::invalid_argument("--pair-rounds requires --sides both");
 auto load_contacts=[&](const NativeHumanHandInput& input,const std::string& key){
  const size_t T=input.surface.vertices.size(),N=input.surface.regions.size();
  HandContactSourceInput source;source.kind=HandContactKind::Video;source.weights=Eigen::MatrixXd::Zero(T,N);
  if(args.contains(key)){
   const auto arrays=umr::load_cache(args.at(key));const umr::Array* weights=nullptr;
   for(const auto& [name,value]:arrays)if(name=="vertex_weights")weights=&value;
   if(!weights||weights->shape!=std::vector<size_t>{T,N})throw std::invalid_argument("contacts need vertex_weights [T,hand_vertices]");
   const auto values=umr::contiguous_array(*weights);
   for(size_t t=0;t<T;++t)for(size_t v=0;v<N;++v)source.weights(t,v)=htmr::emr::detail::numeric_value(values,t*N+v);
  }return source;
 };
 std::vector<std::pair<std::string,HandPipelineResult>> results;V pair_report=V::object();
 std::map<std::string,HandContactSourceInput> evaluation_sources;
 if(sides=="both"){
#ifdef HTMR_HAND_PAIR
  HandPairInput right,left;
#ifdef HTMR_HAND_GRAB
  if(grab_scenes){right=std::move((*grab_scenes)[0]);left=std::move((*grab_scenes)[1]);}else
#endif
  {right.human=smplx_hand_input(*params,args.at("--models"),"right",128,SmplxHandReductionProfile::ProductionAmbient);
   left.human=mirror_hand_scene(smplx_hand_input(*params,args.at("--models"),"left",128,SmplxHandReductionProfile::ProductionAmbient));
   right.contact=load_contacts(right.human,"--contacts");left.contact=load_contacts(left.human,"--contacts-left");}
  HandPairOptions pair_options;
  if(args.contains("--pair-rounds")){size_t used=0;pair_options.rounds=std::stoi(args.at("--pair-rounds"),&used);if(used!=args.at("--pair-rounds").size())throw std::invalid_argument("invalid --pair-rounds");}
  if(keypoints){
   if(args.contains("--pair-rounds"))throw std::invalid_argument("keypoints has no coupled pass");
   results.emplace_back("right",run_hand_keypoints(spec,right.human,right.contact,options.interaction,options.contact));
   results.emplace_back("left",run_hand_keypoints(spec,left.human,left.contact,options.interaction,options.contact));
  }else{
   auto pair=run_hand_pair(spec,right,left,thumb,options,pair_options);pair_report=pair.report;
   results.emplace_back("right",std::move(pair.right));results.emplace_back("left",std::move(pair.left_mirrored));
  }
  evaluation_sources.emplace("right",std::move(right.contact));evaluation_sources.emplace("left",std::move(left.contact));
#else
  throw std::invalid_argument("both-hands requires the native ATen pair build");
#endif
 }else{
  NativeHumanHandInput input;HandContactSourceInput source;
#ifdef HTMR_HAND_GRAB
  if(grab_scenes){auto& scene=(*grab_scenes)[sides=="left"?1:0];input=std::move(scene.human);source=std::move(scene.contact);}else
#endif
  {input=smplx_hand_input(*params,args.at("--models"),sides,128,SmplxHandReductionProfile::ProductionAmbient);
   if(sides=="left"&&spec.side=="right")input=mirror_hand_scene(input);
   source=load_contacts(input,sides=="left"&&args.contains("--contacts-left")?"--contacts-left":"--contacts");}
  results.emplace_back(sides,keypoints?run_hand_keypoints(spec,input,source,options.interaction,options.contact):run_hand_pipeline(spec,input,source,thumb,options));
  evaluation_sources.emplace(sides,std::move(source));
 }
 const std::filesystem::path output=args.at("--output");std::filesystem::create_directories(output);
 const auto geometry=derive_hand_production_geometry(spec);auto summaries=V::array();
#ifdef HTMR_HAND_METRICS
 const auto metric_model=prepare_hand_metrics_model(geometry);
#endif
 for(const auto& [side,result]:results){
  const size_t T=result.q.rows();
  const std::string name=std::filesystem::path(source_path).stem().string()+"_"+side;
  auto meta=source_meta;meta.set("source",V::string(source_path));meta.set("side",V::string(side));
  meta.set("human_model",V::string(grab?"mano":"smplx"));meta.set("robot",V::string(spec.name));
  std::optional<Eigen::MatrixXd> left_robot;
  if(side=="left"&&spec.side=="right"){meta.set("mirrored",V::string("x"));left_robot=hand_left_from_mirrored(result.q,spec.name,geometry.solver.joint_names);}
  save_hand_pipeline_npz(output/(name+".npz"),result,fps,variant,meta,V::object(),left_robot?&*left_robot:nullptr);
  auto timing=V::object();timing.set("preparation_s",V::floating(result.preparation_seconds));
  timing.set("solve_s",V::floating(result.solve_seconds));timing.set("filter_s",V::floating(result.filter_seconds));
  timing.set("polish_s",V::floating(result.polish_seconds));
  timing.set("surface_s",V::floating(result.surface_seconds));
  auto method=V::object();
#ifdef HTMR_HAND_METRICS
  HandMetricsOptions metric_options;metric_options.name=name;metric_options.ray_retry_seed=evaluation_sources.at(side).ray_retry_seed;
  const auto metrics=evaluate_hand_clip(metric_model,result.q,result.anchors,evaluation_sources.at(side).bodies,result.metric_solids,metric_options);
  method.set("summary",metrics.summary());write_json(output/(name+".metrics.json"),metrics.to_value());
#else
  method.set("summary",V{});
#endif
  method.set("timing",timing);
  method.set("solve_seconds",V::floating(result.solve_seconds));
  method.set("fps",V::floating(T/std::max(1e-12,result.solve_seconds)));
  if(sides=="both"){auto diagnostics=V::object();diagnostics.set("pair_solve",pair_report);method.set("diagnostics",std::move(diagnostics));}
  auto methods=V::object();methods.set(variant,std::move(method));
  auto summary=V::object();summary.set("clip",V::string(name));summary.set("side",V::string(side));
  summary.set("frames",V::integer(std::to_string(T)));summary.set("methods",std::move(methods));
  summary.set("settings",options.settings);summary.set("settings_key",V::string(variant));
  write_json(output/(name+".json"),summary);summaries.items.push_back(summary);
  std::cout<<"native hand "<<name<<" frames="<<T<<" output="<<(output/(name+".npz")).string()<<'\n';
 }
 write_json(output/"summary.json",results.size()==1?summaries.items[0]:summaries);
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}
