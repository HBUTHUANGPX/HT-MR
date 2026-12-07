#include "pipeline.hpp"
#include "decoupled.hpp"
#include "retarget_entry.hpp"
#include "pipeline_config.hpp"
#include "head_evaluator.hpp"
#include "hoi_result.hpp"
#include "hoi_clips.hpp"
#include "object_parts_io.hpp"
#include "emr/config/registry.hpp"
#include "emr/locomotion/cli_options.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <sched.h>
#include <unistd.h>

extern char** environ;
namespace {
using namespace htmr::emr;
using namespace htmr::emr::hoi;
using V = umr::Value;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
double seconds(Clock::time_point start) { return std::chrono::duration<double>(Clock::now() - start).count(); }
V read_json(const fs::path& p) {
  std::ifstream f(p);
  if (!f) throw std::invalid_argument("cannot read JSON: " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
}
const V& field(const V& v, const char* k) {
  auto* p = v.find(k);
  if (!p) throw std::invalid_argument(std::string("missing field: ") + k);
  return *p;
}
double number(const V& v) { return v.kind == V::Kind::Float ? v.real : std::stod(v.text); }
umr::Array array(const std::vector<double>& v, std::vector<size_t> shape) {
  std::vector<std::byte> b(v.size() * sizeof(double));
  if (!b.empty()) std::memcpy(b.data(), v.data(), b.size());
  return umr::make_array("<f8", shape, false, std::move(b));
}
umr::Array array(const Matrix& m) {
  std::vector<double> v;
  for (int i = 0; i < m.rows(); ++i) for (int j = 0; j < m.cols(); ++j) v.push_back(m(i,j));
  return array(v, {size_t(m.rows()), size_t(m.cols())});
}
int integer(const std::string& s) {
  int n = 0;
  auto r = std::from_chars(s.data(), s.data() + s.size(), n);
  if (r.ec != std::errc{} || r.ptr != s.data() + s.size()) throw std::invalid_argument("invalid integer: " + s);
  return n;
}
struct Options {
  std::map<std::string, std::string> values;
  std::vector<std::string> clips{"hoi_small17"}, settings, argv;
  bool overwrite = false, worker = false, help = false, legacy = false;
  std::optional<size_t> max_frames;
  std::optional<std::pair<int64_t, int64_t>> window;
  std::string get(const std::string& key, const std::string& fallback = "") const {
    auto it = values.find(key); return it == values.end() ? fallback : it->second;
  }
};
Options parse_options(int argc, char** argv) {
  Options out;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i]; auto eq = a.find('=');
    if (a.starts_with("--") && eq != std::string::npos) {
      out.argv.push_back(a.substr(0, eq)); out.argv.push_back(a.substr(eq + 1));
    } else out.argv.push_back(a);
  }
  const std::set<std::string> singles{
    "--method", "--robot", "--out-dir", "--tag", "--object-parts", "--arctic-parts", "--humoto-parts",
    "--max-frames", "--hand-template", "--cores", "--clips-per-process",
    "--grab", "--grab-root", "--arctic", "--arctic-root", "--humoto", "--humoto-root",
    "--models", "--mano", "--assets", "--config-root", "--output", "--settings", "--thumb",
    "--eval-model", "--trace", "--window-start", "--window-stop"};
  for (size_t i = 0; i < out.argv.size(); ++i) {
    const auto& k = out.argv[i];
    if (k == "--help" || k == "-h") { out.help = true; return out; }
    if (k == "--overwrite") out.overwrite = true;
    else if (k == "--worker") out.worker = true;
    else if (k == "--clips" || k == "--set") {
      auto& list = k == "--clips" ? out.clips : out.settings; list.clear();
      while (i + 1 < out.argv.size() && !out.argv[i + 1].starts_with("--")) list.push_back(out.argv[++i]);
      if (k == "--clips" && list.empty()) throw std::invalid_argument("--clips requires at least one item");
    } else {
      if (!singles.contains(k)) throw std::invalid_argument("unknown option: " + k);
      if (i + 1 == out.argv.size() || out.argv[i + 1].starts_with("--")) throw std::invalid_argument("missing value for " + k);
      out.values[k] = out.argv[++i];
    }
  }
  const int inputs = out.values.count("--grab") + out.values.count("--arctic") + out.values.count("--humoto");
  if (inputs > 1) throw std::invalid_argument("choose one legacy raw input");
  out.legacy = inputs == 1;
  if (auto method = out.get("--method", "hand_first"); method != "hand_first" && method != "decoupled")
    throw std::invalid_argument("invalid HOI method: " + method + " (expected hand_first or decoupled)");
  if (out.get("--method") == "decoupled" && out.values.contains("--trace")) throw std::invalid_argument("--trace is unavailable for decoupled");
  const auto hand = out.get("--hand-template", "auto");
  if (hand != "auto" && hand != "subject" && hand != "mean") throw std::invalid_argument("invalid --hand-template");
  if (out.values.contains("--max-frames")) {
    const int n = integer(out.get("--max-frames"));
    if (n <= 0) throw std::invalid_argument("--max-frames must be positive");
    out.max_frames = n;
  }
  if (out.values.contains("--window-start") || out.values.contains("--window-stop")) {
    if (!out.legacy || !out.values.contains("--window-start") || !out.values.contains("--window-stop"))
      throw std::invalid_argument("legacy window requires a raw input and both start and stop");
    const auto a = integer(out.get("--window-start")), b = integer(out.get("--window-stop"));
    if (a < 0 || b <= a) throw std::invalid_argument("invalid raw window");
    out.window = {a, b};
  }
  if (out.legacy && (out.worker || out.values.contains("--cores"))) throw std::invalid_argument("--cores requires --clips mode");
  if (out.values.contains("--clips-per-process")) integer(out.get("--clips-per-process"));
  return out;
}
V method_config(const Options& args) {
  auto cfg = args.values.contains("--settings") ? read_json(args.get("--settings")) : V::object();
  for (const auto& [arg, key] : std::vector<std::pair<std::string, std::string>>{
      {"--object-parts","object_parts"}, {"--arctic-parts","object_parts_arctic"}, {"--humoto-parts","object_parts_humoto"}})
    if (args.values.contains(arg)) cfg.set(key, V::string(fs::weakly_canonical(fs::absolute(args.get(arg))).string()));
  for (const auto& kv : args.settings) {
    auto eq = kv.find('=');
    const auto k = kv.substr(0, eq), v = eq == std::string::npos ? "" : kv.substr(eq + 1);
    V value;
    if (v == "True" || v == "False") value = V::logical(v == "True");
    else if (v != "None") {
      try { value = umr::parse_json(v); } catch (const std::exception&) { value = V::string(v); }
    }
    cfg.set(k, value);
  }
  return cfg;
}
struct Paths {
  fs::path executable, repository, models, mano, grab, arctic, humoto, destination;
  EmrRoots roots;
  Paths(const Options& args) {
    executable = fs::canonical("/proc/self/exe");
    repository = environment_root("HTMR_EMR_ROOT", cli_repository_root(executable, HTMR_EMR_SOURCE_ROOT), fs::current_path());
    roots = emr_roots(repository);
    models = args.get("--models", environment_root("EMR_BODY_MODELS_DIR", roots.data/"body_models", repository).string());
    mano = args.get("--mano", environment_root("EMR_MANO_DIR", roots.data/"body_models", repository).string());
    grab = args.get("--grab-root", environment_root("EMR_GRAB_DIR", roots.data/"raw_datasets/dexterous/grab", repository).string());
    arctic = args.get("--arctic-root", environment_root("EMR_ARCTIC_DIR", roots.data/"raw_datasets/dexterous/arctic", repository).string());
    humoto = args.get("--humoto-root", environment_root("EMR_HUMOTO_DIR", roots.data/"raw_datasets/hoi/humoto", repository).string());
    roots.config = args.get("--config-root", roots.config.string());
    roots.assets = args.get("--assets", roots.assets.string());
    if (args.legacy) {
      if (args.get("--output").empty()) throw std::invalid_argument("required option --output");
      destination = args.get("--output");
    } else destination = roots.outputs/args.get("--out-dir","hoi")/(args.get("--method","hand_first")+args.get("--tag"));
  }
  std::string show(const fs::path& p) const {
    auto rel=fs::absolute(p).lexically_normal().lexically_relative(fs::absolute(repository).lexically_normal());
    return !rel.empty() && *rel.begin()!=".." ? rel.generic_string() : p.filename().string();
  }
};
struct LoadedClip {
  GrabHoiInput input;
  std::optional<NativeHoiInput> dataset;
  std::string name;
  std::vector<std::string> part_names;
  V metadata=V::object();
};
LoadedClip load_clip(const ClipEntry& entry,const Options& args,const Paths& p) {
  LoadedClip out;
  const auto window=args.legacy?args.window:entry.window;
  if(entry.dataset=="grab") {
    GrabInputOptions o;o.window=window;o.max_frames=args.max_frames;
    auto hand=args.get("--hand-template","auto");
    o.hand_template=hand=="mean"?HandTemplate::Mean:hand=="subject"?HandTemplate::Subject:HandTemplate::Auto;
    out.input=load_grab_hoi_input(entry.sequence,p.grab,p.models,p.mano,o);
    out.part_names={"object"};out.metadata=out.input.meta;
    out.metadata.set("hand_template",V::string(out.input.hand_template[0]));
    out.name=args.legacy?fs::path(entry.sequence).stem().string():entry.name();
  } else {
    NativeHoiInputOptions o;o.window=window;o.max_frames=args.max_frames;o.body_models=p.models;o.mano_models=p.mano;
    if(entry.dataset=="arctic")out.dataset=load_arctic_hoi_input(p.arctic,entry.sequence,o);
    else {
#ifdef HTMR_HOI_NATIVE_HUMOTO
      HumotoInputOptions h;static_cast<NativeHoiInputOptions&>(h)=o;
      out.dataset=load_humoto_hoi_input(p.humoto,entry.sequence,h);
#else
      throw std::invalid_argument("this build lacks the native HUMOTO numerical profile");
#endif
    }
    if(!out.dataset->body)throw std::invalid_argument("dataset body model data unavailable");
    out.input.body=out.dataset->body->motion;out.input.object=out.dataset->object;out.input.source_frames=out.dataset->source_frames;
    out.metadata=out.dataset->metadata;
    if(entry.dataset=="arctic"){
      out.metadata.set("hand_template",V::string(out.dataset->hands[0].template_name));
      auto seq=fs::path(entry.sequence).filename().string();auto a=seq.find('_'),b=seq.rfind('_');
      out.metadata.set("intent",V::string(a!=std::string::npos&&b>a?seq.substr(a+1,b-a-1):""));
    }
    for(auto id:out.dataset->selected_bodies)out.part_names.push_back(out.dataset->raw_bodies.at(id).name);
    out.name=args.legacy?out.dataset->sequence:entry.name();std::replace(out.name.begin(),out.name.end(),'/','_');
  }
  if(!args.legacy){
    // Source-frame ids are provenance; HOIResult.frames indexes the sampled clip.
    auto frames=V::array(),tags=V::array();
    for(auto f:out.input.source_frames)frames.items.push_back(V::integer(std::to_string(f)));
    auto values=entry.tags.empty()?std::vector<std::string>{entry.dataset=="arctic"?"articulated":"rigid"}:entry.tags;
    for(const auto&tag:values)tags.items.push_back(V::string(tag));
    out.metadata.set("clip_id",V::string(entry.id()));out.metadata.set("dataset",V::string(entry.dataset));
    if(!out.metadata.find("sequence"))out.metadata.set("sequence",V::string(entry.sequence));
    out.metadata.set("source_frames",frames);out.metadata.set("tags",tags);
  }
  return out;
}
class ClipSolver {
  const Options& args_;
  CombinedHoiRobot combined_;
  V cfg_;
  std::unique_ptr<DecoupledMethod> decoupled_;
  NeutralHeadAsset neutral_;
  std::optional<NativeHeadEvaluator> evaluator_;
  std::unique_ptr<HeadAvoidance> avoidance_;
  std::unique_ptr<BodyStage> body_;
  HandRobotSpec hand_;
  HandPipelineOptions hand_options_;
  HandThumbMap thumb_;
  double surface_pad_depth_=0;
public:
  ClipSolver(const Options& args,const Paths& p):args_(args){
    const auto& root=p.roots.config;const auto& assets=p.roots.assets;
    const auto robot_name=args.get("--robot","unitree_g1_sharpa_wave");
    combined_=compose_hoi_robot(root/"robots"/(robot_name+".json"),root,assets);
    RunnerOptions options;options.config_root=root;options.assets_root=assets;options.repository_root=p.repository;
    const auto overrides=method_config(args);
    if(args.get("--method","hand_first")=="decoupled"){
      decoupled_=std::make_unique<DecoupledMethod>(options,combined_,overrides,args.get("--thumb"),args.get("--eval-model"));return;
    }
    cfg_=load_hoi_pipeline_config(root,combined_,overrides);
    neutral_=load_neutral_head(p.models/"smplx/SMPLX_NEUTRAL.npz");
    const auto head_options=head_avoidance_options(cfg_);
    auto normalized=load_hoi_body_config(root,combined_,cfg_);std::string torso;
    for(const auto&f:field(normalized,"frames").items)if(field(f,"human").text=="spine3")torso=field(f,"robot").text;
    if(torso.empty())throw std::invalid_argument("HOI config lacks spine3 torso frame");
    evaluator_.emplace(args.values.contains("--eval-model")?load_head_evaluator(args.get("--eval-model"),combined_.humanoid):compose_head_evaluator(root,assets,combined_));
    const auto&ev=field(combined_.humanoid,"evaluation");auto mesh=ev.find("head_mesh");
    auto head=robot_head_from_mujoco(evaluator_->model(),torso,mesh?mesh->text:"head_link",evaluator_->ordered_head_geoms(),neutral_.head,{},head_options);
    if(!head&&(head_options.head_relation||(head_options.object_topology&&head_options.topo_head)))throw std::invalid_argument("HOI requires evaluator head geometry");
    Landmarks labels;
    auto cj=read_json(root/"robots"/(robot_name+".json")),bj=read_json(root/"robots"/(combined_.body_name+".json"));
    auto* landmarks=cj.find("head_landmarks");if(!landmarks)landmarks=bj.find("head_landmarks");
    if(landmarks)for(const auto&[name,point]:field(*landmarks,"points").entries){
      if(point.items.size()!=3)throw std::invalid_argument("head landmark requires xyz");
      Vec3 v;for(int k=0;k<3;++k)v[k]=number(point.items[k]);labels.emplace(name,v);
    }
    if(head){head->fit=head_landmarks(head->fit,labels);head->eye=.5*(head->fit.at("left_eye")+head->fit.at("right_eye"));}
    avoidance_=std::make_unique<HeadAvoidance>(head,head_options);
    body_=std::make_unique<BodyStage>(options,combined_,cfg_,head?head->center:Vec3::Zero(),head?std::span<const std::string>(head->fixed_joints):std::span<const std::string>{});
    hand_=load_hand_robot_spec(root/"robots"/(combined_.hand_name+".json"),assets);
    const auto preset=field(cfg_,"preset").text;const bool keypoints=preset=="keypoints"||preset=="interaction_mesh";
    bool has_parts=false;for(const auto*key:{"object_parts","object_parts_arctic","object_parts_humoto"})has_parts|=field(cfg_,key).kind!=V::Kind::Null;
    hand_options_=load_hand_pipeline_options(root/"dexterous"/("mano_to_"+combined_.hand_name+".json"),keypoints?"fast":preset,has_parts||args.legacy);
    hand_options_.variant=preset;hand_options_.object_max_planes=int(number(field(cfg_,"object_max_planes")));
    if(has_parts||args.legacy)hand_options_.preparation.sequence.solve.cost.delta_max_mm=number(field(cfg_,"delta_max_mm_with_parts"));
    if(preset=="surface"){hand_options_.surface.float32_limits=true;hand_options_.filter_frame_window=0;hand_options_.filter_frame_follow=false;hand_options_.surface.surface_wt=40.;hand_options_.surface.surface_wt_bodies=-1.;}
    surface_pad_depth_=load_hand_pipeline_options(root/"dexterous"/("mano_to_"+combined_.hand_name+".json"),"surface",true).surface.cavity_plug_mm;
    if(!keypoints)thumb_=load_hand_thumb_map(args.get("--thumb",(root/"dexterous/thumb_maps"/(combined_.hand_name+"_grab_s1.json")).string()));
  }
  HoiResult solve(const LoadedClip& loaded){
    const auto&input=loaded.input;HoiResult result;
    if(decoupled_)result=loaded.dataset?decoupled_->retarget(*loaded.dataset):decoupled_->retarget(input,loaded.name);
    else{
      if(!args_.legacy&&field(cfg_,"preset").text!="fast"&&hoi_parts_setting(cfg_,field(loaded.metadata,"dataset").text,input.object.parts.size()>1).kind==V::Kind::Null)
        throw std::invalid_argument("floating-hand preset needs convex parts: pass --object-parts/--arctic-parts/--humoto-parts, or --set preset=fast");
      auto solved=loaded.dataset?retarget_hoi(*loaded.dataset,combined_,*body_,hand_,thumb_,hand_options_,neutral_.head,*avoidance_,cfg_,*evaluator_,surface_pad_depth_):
          retarget_hoi(input,combined_,*body_,hand_,thumb_,hand_options_,neutral_.head,*avoidance_,cfg_,*evaluator_,surface_pad_depth_);
      if(args_.values.contains("--trace"))umr::save_result_npz(args_.get("--trace"),{{"topology_body_q",array(solved.topology_body_q)},{"topology_delta",array(solved.topology_delta)}},false);
      result.robot=combined_.name;result.method="hand_first";result.fps=input.body.fps;result.q=solved.q;
      result.joint_names=body_->robot().joint_order();result.frames=input.source_frames;
      result.object_poses=solved.object.object_poses;result.part_poses=solved.object.part_poses;result.part_names=loaded.part_names;
      result.table_scale=solved.human_targets.scene.scale;
      if(input.object.table){result.table_poses.emplace();for(const auto&p:input.object.table->poses)result.table_poses->push_back(solved.human_targets.scene.pose(p));}
      result.timing=solved.timing;result.diagnostics=solved.diagnostics;result.meta=solved.meta;
      result.extra.emplace_back("floating_q_right",array(solved.hands[0].q));result.extra.emplace_back("floating_q_left",array(solved.hands[1].q));
      std::vector<double>delta,palms,blend;
      for(size_t t=0;t<input.source_frames.size();++t){
        for(int k=0;k<3;++k)delta.push_back(solved.object.delta[t][k]);
        for(int side=0;side<2;++side){const auto&p=solved.human_targets.object.hands[side];for(int r=0;r<4;++r)for(int c=0;c<4;++c)palms.push_back(p.target[t](r,c));blend.push_back(p.blend[t]);}
      }
      result.extra.emplace_back("object_offset",array(delta,{input.source_frames.size(),3}));
      result.extra.emplace_back("palm_target",array(palms,{input.source_frames.size(),2,4,4}));
      result.extra.emplace_back("palm_blend",array(blend,{input.source_frames.size(),2}));
    }
    result.clip=loaded.name;
    if(args_.legacy && !decoupled_)
      std::erase_if(result.meta.entries,[](const auto&e){return e.first=="dexterous_mode"||e.first=="object_parts";});
    if(!args_.legacy){
      result.frames.clear();
      std::erase_if(result.meta.entries,[](const auto&e){return e.first=="self_collision";});
    }
    return result;
  }
};
struct Row{double solve=0,frames=0;};
Row row(const V&timing){
  auto*s=timing.find("solve_s");auto*f=timing.find("frames");
  return{s&&s->kind!=V::Kind::Null?number(*s):0,f&&f->kind!=V::Kind::Null?number(*f):0};
}
std::vector<Row> run_clips(const Options&args,const Paths&paths,const std::vector<ClipEntry>&entries){
  std::vector<Row>rows;std::unique_ptr<ClipSolver>solver;
  for(const auto&e:entries){
    const auto file=paths.destination/(e.name()+".json");
    if(!args.legacy&&!args.overwrite&&fs::is_regular_file(file)){
      rows.push_back(row(field(read_json(file),"timing")));std::cout<<e.name()<<": exists"<<std::endl;continue;
    }
    auto t=Clock::now();auto input=load_clip(e,args,paths);const double load_s=seconds(t);
    t=Clock::now();if(!solver)solver=std::make_unique<ClipSolver>(args,paths);
    auto result=solver->solve(input);const double wall=seconds(t);
    if(!args.legacy){
      result.timing.set("load_s",V::floating(load_s));result.timing.set("wall_s",V::floating(wall));
      struct rusage usage{};if(getrusage(RUSAGE_SELF,&usage)!=0)throw std::runtime_error("getrusage failed");
      result.diagnostics.set("peak_rss_gb",V::floating(usage.ru_maxrss/1e6));
      V meta=V::object();
      for(const char*key:{"clip_id","dataset","sequence","source_frames","hand_template","object","intent","tags"}){
        const auto*v=input.metadata.find(key);meta.set(key,v?*v:V{});
      }
      result.meta.set("input",meta);result.meta.set("max_frames",args.max_frames?V::integer(std::to_string(*args.max_frames)):V{});
    }
    auto output=save_hoi_result(paths.destination,result);rows.push_back(row(result.timing));
    if(args.legacy)std::cout<<"native HOI method="<<result.method<<" frames="<<result.q.rows()<<" q=["<<result.q.rows()<<", "<<result.q.cols()<<"] output="<<output.string()<<std::endl;
    else std::cout<<e.name()<<": "<<result.q.rows()<<" frames, solve "<<std::fixed<<std::setprecision(2)<<rows.back().solve<<" s ("<<std::setprecision(1)<<number(field(result.timing,"fps"))<<" FPS), wall "<<wall<<" s -> "<<paths.show(output)<<std::endl;
  }
  return rows;
}
std::vector<int> parse_cores(const std::string&text){
  std::vector<int>out;size_t start=0;
  while(start<text.size()){
    auto end=text.find(',',start);auto part=text.substr(start,end==std::string::npos?end:end-start);
    auto dash=part.find('-');int a=integer(part.substr(0,dash)),b=dash==std::string::npos?a:integer(part.substr(dash+1));
    if(a<0||b<a||b>=CPU_SETSIZE)throw std::invalid_argument("invalid --cores range: "+part);
    for(int c=a;c<=b;++c)if(std::find(out.begin(),out.end(),c)==out.end())out.push_back(c);
    if(end==std::string::npos)break;start=end+1;
  }
  return out;
}
bool run_workers(const Options&args,const Paths&p,const std::vector<ClipEntry>&entries,const std::vector<int>&cores){
  std::vector<std::string>base;bool skip=false;
  for(const auto&a:args.argv){
    if(a=="--cores"||a=="--clips"){skip=true;continue;}
    if(skip&&!a.starts_with("--"))continue;skip=false;if(a!="--worker")base.push_back(a);
  }
  std::vector<std::string>env;
  for(char**e=environ;*e;++e){std::string s=*e;if(!s.starts_with("OMP_NUM_THREADS=")&&!s.starts_with("OPENBLAS_NUM_THREADS=")&&!s.starts_with("MKL_NUM_THREADS="))env.push_back(s);}
  for(const auto*key:{"OMP_NUM_THREADS=1","OPENBLAS_NUM_THREADS=1","MKL_NUM_THREADS=1"})env.emplace_back(key);
  std::vector<char*>envp;for(auto&s:env)envp.push_back(s.data());envp.push_back(nullptr);
  struct Job{int core;std::string names;};std::map<pid_t,Job>running;
  const size_t per=std::max(1,integer(args.get("--clips-per-process","1")));
  size_t next=0;bool success=true;
  // This foreground invocation owns and reaps the finite queue.
  while(next<entries.size()||!running.empty()){
    for(int core:cores){
      if(next==entries.size())break;
      if(std::any_of(running.begin(),running.end(),[&](const auto&j){return j.second.core==core;}))continue;
      std::vector<std::string>command{p.executable.string()};
      if(p.executable.filename()!="htmr-emr-hoi-retarget"){command.push_back("retarget");command.push_back("hoi");}
      command.push_back("--worker");command.insert(command.end(),base.begin(),base.end());command.insert(command.end(),{"--cores",std::to_string(core),"--clips"});
      std::string names;const auto stop=std::min(entries.size(),next+per);
      for(;next<stop;++next){command.push_back(entries[next].id());if(!names.empty())names+=", ";names+=entries[next].name();}
      std::vector<char*>av;for(auto&s:command)av.push_back(s.data());av.push_back(nullptr);
      pid_t pid;const int error=posix_spawn(&pid,p.executable.c_str(),nullptr,nullptr,av.data(),envp.data());
      if(error){std::cerr<<names<<": worker spawn failed: "<<std::strerror(error)<<std::endl;success=false;}else running.emplace(pid,Job{core,names});
    }
    if(running.empty())continue;
    int status;pid_t pid;do{pid=waitpid(-1,&status,0);}while(pid<0&&errno==EINTR);
    if(pid<0)throw std::runtime_error("waitpid failed");
    auto it=running.find(pid);if(it==running.end())continue;
    if(!WIFEXITED(status)||WEXITSTATUS(status)!=0){std::cerr<<it->second.names<<": worker failed"<<std::endl;success=false;}
    running.erase(it);
  }
  return success;
}
void summary(const std::vector<Row>&rows,const Paths&paths){
  double frames=0,solve=0;size_t done=0;
  for(const auto&r:rows)if(r.solve){++done;frames+=r.frames;solve+=r.solve;}
  if(done)std::cout<<done<<" clips, "<<std::fixed<<std::setprecision(0)<<frames<<" frames, solve "<<std::setprecision(1)<<solve<<" s: "<<frames/solve<<" FPS (solve-only, one core per clip), "<<solve/done<<" s per clip -> "<<paths.show(paths.destination)<<std::endl;
}
} // namespace
int run_hoi_retarget(int argc,char**argv){
  try{
    const auto args=parse_options(argc,argv);
    if(args.help){std::cout<<
      "emr-native retarget hoi [--clips LIST_OR_ID...] [--method hand_first|decoupled]\n"
      "  --robot unitree_g1_sharpa_wave --out-dir hoi --tag SUFFIX\n"
      "  --object-parts DIR --arctic-parts DIR --humoto-parts DIR\n"
      "  --set KEY=VALUE... --max-frames N --hand-template auto|subject|mean\n"
      "  --overwrite --cores 0-3 --clips-per-process 1\n"
      "Roots: EMR_CONFIG_DIR, EMR_ASSETS_DIR, EMR_DATA_DIR, EMR_OUTPUTS_DIR,\n"
      "       EMR_BODY_MODELS_DIR, EMR_MANO_DIR, EMR_GRAB_DIR, EMR_ARCTIC_DIR, EMR_HUMOTO_DIR\n"
      "Legacy: --grab FILE --grab-root DIR (or --arctic/--humoto SEQUENCE),\n"
      "        --models DIR --mano DIR --assets DIR --config-root DIR --output DIR\n"
      "        [--settings FILE --thumb FILE --eval-model FILE --trace FILE]\n";return 0;}
    const Paths paths(args);std::vector<ClipEntry>entries;
    if(args.legacy){for(const char*ds:{"grab","arctic","humoto"})if(args.values.contains(std::string("--")+ds))entries.push_back({ds,args.get(std::string("--")+ds),{},args.window});}
    else entries=expand(args.clips,paths.roots.config);
    auto cores=parse_cores(args.get("--cores"));std::vector<Row>rows;
    if(args.worker||cores.empty()){
      if(cores.size()==1){cpu_set_t set;CPU_ZERO(&set);CPU_SET(cores[0],&set);if(sched_setaffinity(0,sizeof(set),&set)!=0)throw std::runtime_error("sched_setaffinity: "+std::string(std::strerror(errno)));}
      if(!args.legacy)at::set_num_threads(1);
      rows=run_clips(args,paths,entries);
    }else{
      if(!run_workers(args,paths,entries,cores))return 1;
      for(const auto&e:entries){auto file=paths.destination/(e.name()+".json");if(fs::is_regular_file(file))rows.push_back(row(field(read_json(file),"timing")));}
    }
    if(!args.legacy)summary(rows,paths);return 0;
  }catch(const std::exception&e){std::cerr<<"htmr-emr-hoi-retarget: "<<e.what()<<std::endl;return 1;}
}
#ifndef HTMR_EMR_CLI_LIBRARY
int main(int argc,char**argv){return run_hoi_retarget(argc,argv);}
#endif
