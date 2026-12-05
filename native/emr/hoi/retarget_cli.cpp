#include "pipeline.hpp"
#include "decoupled.hpp"
#include "retarget_entry.hpp"
#include "pipeline_config.hpp"
#include "head_evaluator.hpp"
#include "hoi_result.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <cstring>
#include <map>
#include <charconv>
#include <limits>
namespace {
using namespace htmr::emr;using namespace htmr::emr::hoi;using V=umr::Value;
V read_json(const std::filesystem::path&p){std::ifstream f(p);if(!f)throw std::invalid_argument("cannot read JSON: "+p.string());return umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));}
umr::Array array(const std::vector<double>&v,std::vector<size_t>shape){std::vector<std::byte>b(v.size()*sizeof(double));if(!b.empty())std::memcpy(b.data(),v.data(),b.size());return umr::make_array("<f8",shape,false,std::move(b));}
umr::Array array(const Matrix&m){std::vector<double>v;for(int i=0;i<m.rows();++i)for(int j=0;j<m.cols();++j)v.push_back(m(i,j));return array(v,{size_t(m.rows()),size_t(m.cols())});}
const V& field(const V&v,const char*k){auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("missing config field: ")+k);return *p;}
}
int run_hoi_retarget(int argc,char**argv){try{
 std::map<std::string,std::string>args;for(int i=1;i<argc;++i){std::string k=argv[i];if(k=="--help"){std::cout<<"htmr-emr-hoi-retarget --grab FILE --grab-root DIR --models DIR --mano DIR --assets DIR --config-root DIR --robot NAME --output DIR [--eval-model FILE] [--settings FILE] [--thumb FILE] [--method {hand_first,decoupled}] [--max-frames N]\nDefault method: hand_first. --max-frames keeps the first N sampled frames after cropping/windowing.\nOr --arctic SEQUENCE --arctic-root DIR, or --humoto SEQUENCE --humoto-root DIR instead of --grab/--grab-root. Optional raw window: --window-start START --window-stop STOP (half-open source-frame indices).\n";return 0;}if(k.rfind("--",0)||i+1==argc)throw std::invalid_argument("expected --option value");if(!args.emplace(k,argv[++i]).second)throw std::invalid_argument("duplicate option: "+k);}
 const std::vector<std::string>known{"--grab","--grab-root","--models","--mano","--assets","--config-root","--robot","--eval-model","--output","--settings","--thumb","--arctic","--arctic-root","--humoto","--humoto-root","--trace","--window-start","--window-stop","--method","--max-frames"};for(auto&[k,v]:args)if(std::find(known.begin(),known.end(),k)==known.end())throw std::invalid_argument("unknown option: "+k);
 auto need=[&](const char*k)->std::string{auto it=args.find(k);if(it==args.end()||it->second.empty())throw std::invalid_argument(std::string("required option ")+k);return it->second;};
 const std::string method=args.contains("--method")?need("--method"):"hand_first";
 if(method!="hand_first"&&method!="decoupled")throw std::invalid_argument("invalid HOI method: "+method+" (expected hand_first or decoupled)");
 std::optional<size_t> max_frames;
 if(args.contains("--max-frames")){const auto text=need("--max-frames");size_t n=0;const auto parsed=std::from_chars(text.data(),text.data()+text.size(),n);if(parsed.ec!=std::errc{}||parsed.ptr!=text.data()+text.size()||n==0||n>size_t(std::numeric_limits<int>::max()))throw std::invalid_argument("invalid --max-frames: expected a positive integer");max_frames=n;}
 if(method=="decoupled"&&args.contains("--trace"))throw std::invalid_argument("--trace records hand_first topology stages; unavailable for decoupled");
 const int input_count=int(args.contains("--grab"))+int(args.contains("--arctic"))+int(args.contains("--humoto"));
 if(input_count!=1)throw std::invalid_argument("choose exactly one raw input (--grab/--arctic/--humoto); window options require one raw input");
 std::optional<std::pair<int64_t,int64_t>> raw_window;
 if(args.contains("--window-start")||args.contains("--window-stop")){
  if(!args.contains("--window-start")||!args.contains("--window-stop"))throw std::invalid_argument("raw window requires both --window-start and --window-stop");
  auto index=[&](const char*key){const auto text=need(key);size_t consumed=0;const auto value=std::stoll(text,&consumed);if(consumed!=text.size()||value<0)throw std::invalid_argument(std::string("invalid nonnegative window index: ")+key);return int64_t(value);};
  const auto start=index("--window-start"),stop=index("--window-stop");
  if(stop<=start)throw std::invalid_argument("raw window stop must exceed start");
  raw_window={{start,stop}};
 }
 const std::filesystem::path root=need("--config-root"),assets=need("--assets"),models=need("--models"),destination=need("--output");
 const std::string robot_name=args.contains("--robot")?args.at("--robot"):"unitree_g1_sharpa_wave";
 auto combined=compose_hoi_robot(root/"robots"/(robot_name+".json"),root,assets);
 GrabHoiInput input;std::optional<NativeHoiInput>dataset;std::string clip_name;std::vector<std::string>part_names;
 if(args.contains("--grab")){GrabInputOptions grab_options;grab_options.window=raw_window;grab_options.max_frames=max_frames;input=load_grab_hoi_input(need("--grab"),need("--grab-root"),models,need("--mano"),grab_options);clip_name=std::filesystem::path(need("--grab")).stem().string();part_names={"object"};}
 else {NativeHoiInputOptions io;io.window=raw_window;io.max_frames=max_frames;io.body_models=models;io.mano_models=need("--mano");if(args.contains("--arctic"))dataset=load_arctic_hoi_input(need("--arctic-root"),need("--arctic"),io);else{
#ifdef HTMR_HOI_NATIVE_HUMOTO
 HumotoInputOptions h;static_cast<NativeHoiInputOptions&>(h)=io;dataset=load_humoto_hoi_input(need("--humoto-root"),need("--humoto"),h);
#else
 throw std::invalid_argument("this build lacks the native HUMOTO numerical profile");
#endif
 }if(!dataset->body)throw std::invalid_argument("dataset body model data unavailable");input.body=dataset->body->motion;input.object=dataset->object;input.source_frames=dataset->source_frames;clip_name=dataset->sequence;std::replace(clip_name.begin(),clip_name.end(),'/','_');for(auto id:dataset->selected_bodies)part_names.push_back(dataset->raw_bodies.at(id).name);}
 if(method=="decoupled"){
  RunnerOptions options;options.config_root=root;options.assets_root=assets;
  DecoupledMethod solver(options,combined,args.contains("--settings")?read_json(args.at("--settings")):V::object(),args.contains("--thumb")?args.at("--thumb"):"",args.contains("--eval-model")?args.at("--eval-model"):"");
  auto result=dataset?solver.retarget(*dataset):solver.retarget(input,clip_name);
  auto output=save_hoi_result(destination,result);std::cout<<"native HOI method=decoupled frames="<<result.q.rows()<<" q=["<<result.q.rows()<<", "<<result.q.cols()<<"] output="<<output.string()<<'\n';return 0;
 }
 auto cfg=load_hoi_pipeline_config(root,combined,args.contains("--settings")?read_json(args.at("--settings")):V::object());
 auto neutral=load_neutral_head(models/"smplx/SMPLX_NEUTRAL.npz");const auto head_options=head_avoidance_options(cfg);
 std::optional<RobotHeadGeometry> head;std::optional<NativeHeadEvaluator> evaluator;
 auto normalized=load_hoi_body_config(root,combined,cfg);std::string torso;
 // The original head attachment is the human torso tracking frame.
 for(auto&f:field(normalized,"frames").items)if(field(f,"human").text=="spine3")torso=field(f,"robot").text;
 if(torso.empty())throw std::invalid_argument("HOI config lacks spine3 torso frame");
 evaluator.emplace(args.contains("--eval-model")?load_head_evaluator(args.at("--eval-model"),combined.humanoid):compose_head_evaluator(root,assets,combined));
 {const auto&ev=field(combined.humanoid,"evaluation");auto mesh=ev.find("head_mesh");const auto geoms=evaluator->ordered_head_geoms();head=robot_head_from_mujoco(evaluator->model(),torso,mesh?mesh->text:"head_link",geoms,neutral.head,{},head_options);if(!head&&(head_options.head_relation||(head_options.object_topology&&head_options.topo_head)))throw std::invalid_argument("HOI requires configured evaluator head geometry");}
 Landmarks labels;auto combined_json=read_json(root/"robots"/(robot_name+".json"));auto body_json=read_json(root/"robots"/(combined.body_name+".json"));const auto*landmark_config=combined_json.find("head_landmarks");if(!landmark_config)landmark_config=body_json.find("head_landmarks");if(landmark_config){for(const auto&[name,point]:field(*landmark_config,"points").entries){if(point.items.size()!=3)throw std::invalid_argument("head landmark requires xyz");Vec3 v;for(int k=0;k<3;++k)v[k]=point.items[k].kind==V::Kind::Float?point.items[k].real:std::stod(point.items[k].text);labels.emplace(name,v);}}
 if(head){head->fit=head_landmarks(head->fit,labels);head->eye=.5*(head->fit.at("left_eye")+head->fit.at("right_eye"));}
 HeadAvoidance avoidance(head,head_options);RunnerOptions options;options.config_root=root;options.assets_root=assets;
 BodyStage body(options,combined,cfg,head?head->center:Vec3::Zero(),head?std::span<const std::string>(head->fixed_joints):std::span<const std::string>{});
 const auto hand=load_hand_robot_spec(root/"robots"/(combined.hand_name+".json"),assets);const std::string preset=field(cfg,"preset").text;
 auto hand_options=load_hand_pipeline_options(root/"dexterous"/("mano_to_"+combined.hand_name+".json"),preset=="keypoints"?"fast":preset,true);hand_options.variant=preset;hand_options.object_max_planes=std::stoi(field(cfg,"object_max_planes").text);
 const auto&delta_setting=field(cfg,"delta_max_mm_with_parts");hand_options.preparation.sequence.solve.cost.delta_max_mm=delta_setting.kind==V::Kind::Float?delta_setting.real:std::stod(delta_setting.text);
 if(preset=="surface"){hand_options.surface.float32_limits=true;hand_options.filter_frame_window=0;hand_options.filter_frame_follow=false;hand_options.surface.surface_wt=40.;hand_options.surface.surface_wt_bodies=-1.;}
 const double surface_pad_depth=load_hand_pipeline_options(root/"dexterous"/("mano_to_"+combined.hand_name+".json"),"surface",true).surface.cavity_plug_mm;
 HandThumbMap thumb;if(preset!="keypoints")thumb=load_hand_thumb_map(need("--thumb"));
 auto solved=dataset?retarget_hoi(*dataset,combined,body,hand,thumb,hand_options,neutral.head,avoidance,cfg,*evaluator,surface_pad_depth):retarget_hoi(input,combined,body,hand,thumb,hand_options,neutral.head,avoidance,cfg,*evaluator,surface_pad_depth);
 if(args.contains("--trace")){umr::Cache trace;trace.emplace_back("topology_body_q",array(solved.topology_body_q));trace.emplace_back("topology_delta",array(solved.topology_delta));umr::save_result_npz(args.at("--trace"),trace,false);}
 HoiResult result;result.robot=robot_name;result.clip=clip_name;result.fps=input.body.fps;result.q=solved.q;result.joint_names=body.robot().joint_order();result.frames=input.source_frames;
 result.object_poses=solved.object.object_poses;result.part_poses=solved.object.part_poses;result.part_names=part_names;
 result.table_scale=solved.human_targets.scene.scale;if(input.object.table){result.table_poses.emplace();for(auto&p:input.object.table->poses)result.table_poses->push_back(solved.human_targets.scene.pose(p));}
 result.timing=solved.timing;result.diagnostics=solved.diagnostics;result.meta=solved.meta;result.meta.set("method",V::string("hand_first"));result.meta.set("hand",V::string(combined.hand_name));result.meta.set("preset",V::string(preset));
 result.extra.emplace_back("floating_q_right",array(solved.hands[0].q));result.extra.emplace_back("floating_q_left",array(solved.hands[1].q));
 std::vector<double>delta,palms,blend;for(size_t t=0;t<input.source_frames.size();++t){for(int k=0;k<3;++k)delta.push_back(solved.object.delta[t][k]);for(int side=0;side<2;++side){const auto&p=solved.human_targets.object.hands[side];for(int r=0;r<4;++r)for(int c=0;c<4;++c)palms.push_back(p.target[t](r,c));blend.push_back(p.blend[t]);}}
 result.extra.emplace_back("object_offset",array(delta,{input.source_frames.size(),3}));result.extra.emplace_back("palm_target",array(palms,{input.source_frames.size(),2,4,4}));result.extra.emplace_back("palm_blend",array(blend,{input.source_frames.size(),2}));
 auto output=save_hoi_result(destination,result);std::cout<<"native HOI frames="<<result.q.rows()<<" output="<<output.string()<<'\n';return 0;
 }catch(const std::exception&e){std::cerr<<"htmr-emr-hoi-retarget: "<<e.what()<<'\n';return 1;}}

#ifndef HTMR_EMR_CLI_LIBRARY
int main(int argc, char** argv) { return run_hoi_retarget(argc, argv); }
#endif
