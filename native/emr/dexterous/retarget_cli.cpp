#include "retarget_entry.hpp"
#include <iostream>
#include <string>
#ifdef HTMR_HAND_STANDARD
#include "bench_input.hpp"
#include "bench_diagnostics.hpp"
#include "bench_options.hpp"
#include "bench_output.hpp"
#include "bench_thumb.hpp"
#include "hand_mirror.hpp"
#include "object_parts.hpp"
#include "umr/pickle.hpp"
#include "umr/unicode.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <unistd.h>

namespace {
using namespace htmr::emr;
using namespace htmr::emr::dexterous;
namespace fs=std::filesystem;
using V=umr::Value;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t){return std::chrono::duration<double>(Clock::now()-t).count();}
const V& field(const V& v,const std::string& k){auto* x=v.find(k);if(!x)throw std::invalid_argument("missing field "+k);return *x;}
V integer(size_t n){return V::integer(std::to_string(n));}
std::string variant(const std::string& method){return method=="contact_frax"?"fast":method=="contact_surface"?"surface":method=="contact_surface_strict"?"surface_strict":"interaction_mesh";}
std::optional<std::string> expected_template(const std::string& seq,const std::string& side,const BenchOptions& a,const BenchPaths& p){
  if(a.has("--no-resume")||a.has("--no-score"))return {};
  if(a.get("--dataset")!="grab")return a.get("--dataset")+"_betas"+(side=="left"?" (mirrored)":"");
  auto c=umr::load_cache(p.root/seq);std::string name="mano_mean";
  // Check the template actually saved for this side, including the left mirror.
  for(const auto& [k,v]:c)if(k==(side=="left"?"lhand":"rhand")){
    auto d=umr::decode_pickle({v.data,v.data+v.nbytes});if(d->items.size()==1)d=d->items.front();
    if(auto temp=d->find("vtemp")){std::string s=temp->array?umr::unicode_scalar_text(*temp->array):temp->text;
      auto path=p.root/s;if(!fs::is_regular_file(path)&&s.starts_with("tools/"))path=p.root/s.substr(6);
      if(a.get("--hand-template")!="mean"&&fs::is_regular_file(path))name=s;
    }
  }
  if(a.get("--hand-template")=="subject"&&name=="mano_mean")return {};
  return name+(side=="left"?" (mirrored)":"");
}
DexterousBenchInputOptions input_options(const std::string& seq,const std::string& side,const BenchOptions& a,const BenchPaths& p,const V& entries){
  DexterousBenchInputOptions o;o.dataset=a.get("--dataset");o.root=p.root;o.mano_models=p.mano;o.repository_root=p.repository;
  o.fps=a.number("--fps",30);o.contact_pad_s=a.number("--contact-pad-s",.5);o.crop=a.get("--crop");o.hand_template=a.get("--hand-template");o.side=side;
  if(std::set<std::string>(a.sides.begin(),a.sides.end()).size()>1)o.contact_hands="both";
  if(a.has("--max-frames"))o.max_frames=a.integer("--max-frames",0);
  o.proximity_threshold=a.number("--proximity-threshold",.0045);o.onset_sync=a.get("--onset-sync-mode");o.pen_fill=a.get("--pen-fill");
  o.anchor_cache=!a.has("--no-anchor-cache");o.fast_prep=a.has("--fast-prep");o.cache_dir=p.roots.cache/"grab_anchors";
  o.object_parts=p.parts;o.object_max_planes=a.integer("--object-max-planes",32);o.anchor_source=a.get("--anchor-source");o.fix_penetration=a.has("--fix-penetration");
  if(o.dataset=="oakink2"){
    auto& v=field(entries,seq);hoi::OakInk2Primitive c;c.id=seq;c.sequence=field(v,"sequence").text;c.object=field(v,"object").text;
    c.start=std::stoll(field(v,"start").text);c.stop=std::stoll(field(v,"stop").text);c.metadata=v;o.oakink2_clip=c;
  }
  return o;
}
V row_metadata(const DexterousBenchInput& in,const std::string& seq,const std::string& side,const BenchOptions& a,const V& settings,const std::string& key,double load){
  const auto& meta=in.metadata;V row=V::object();
  row.set("clip",V::string(in.label));row.set("sequence",V::string(seq));row.set("side",V::string(side));
  for(auto k:{"subject","object","intent","hand_template"})row.set(k,field(meta,k));
  row.set("frames",integer(in.scene.human.motion.num_frames()));const auto& frames=field(meta,"source_frames").items;
  V range=V::array();range.items={frames.front(),V::integer(std::to_string(std::stoll(frames.back().text)+1))};row.set("source_frames",range);
  size_t count=0;for(const auto& f:in.grading_anchors)for(const auto& x:f)count+=x.active;
  row.set("anchor_frames",integer(count));row.set("anchor_seconds",V::floating(in.anchor_seconds));row.set("load_seconds",V::floating(load));
  row.set("settings_key",V::string(key));row.set("settings",settings);row.set("object_open_cavity",field(meta,"object_open_cavity"));
  V run=V::object();run.set("fast_prep",V::logical(a.has("--fast-prep")));run.set("queue",V::logical(a.has("--queue")));run.set("order",V::string(a.get("--order")));row.set("run",run);return row;
}
void help(){
  std::cout<<"emr-native retarget dexterous [options]\n"
    "  --dataset {grab,arctic,oakink2} --robot {sharpa_wave,unitree_dex5}\n"
    "  --clips ID... | --manifest JSON [--num-clips 100] [--rebuild-manifest]\n"
    "  --subjects SUBJECT... --min-contact-s 1 --fps 30 --crop {contact,none}\n"
    "  --contact-pad-s .5 --max-frames N --hand-template {auto,subject,mean}\n"
    "  --methods {contact_frax,contact_surface,contact_surface_strict,interaction_mesh}...\n"
    "  --frax-set KEY=VALUE... --task-config JSON --thumb-map JSON|NPZ|synthetic\n"
    "  --grab-root DIR --arctic-root DIR --oakink2-root DIR --mano-dir DIR\n"
    "  --proximity-threshold .0045 --onset-sync-mode {first,last} --no-anchor-cache\n"
    "  --pen-fill {cavity,none} --threads 1 --object-parts DIR --object-max-planes 32\n"
    "  --fix-penetration --anchor-source {mesh,keypoints} --sides right left\n"
    "  --pair-rounds N --pair-margin-mm 2 --pair-weight 100 --no-resume --no-score\n"
    "  --fast-prep --queue DIR --order {manifest,object} --tag SUFFIX --out-dir DIR\n"
    "Legacy --smplx/--task/--thumb and raw --grab/--arctic/--oakink2/--humoto calls remain available.\n";
}
int standard(int argc,char** argv){
  auto args=parse_bench_options(argc,argv);if(args.help){help();return 0;}
  if(args.has("--fast-prep"))setenv("EMR_FAST_PREP","1",1);
  at::set_num_threads(std::max(1,args.integer("--threads",1)));
  BenchPaths paths(args);fs::create_directories(paths.run);if(!paths.queue.empty())fs::create_directories(paths.queue);
  const auto task=load_bench_task(args,paths),settings=bench_settings(args,paths,task);const auto key=bench_sha1(bench_json(settings,true)).substr(0,16);
  auto spec=load_hand_robot_spec(paths.roots.config/"robots"/(args.get("--robot")+".json"),paths.roots.assets);
  const bool frax=std::any_of(args.methods.begin(),args.methods.end(),[](auto& m){return m!="interaction_mesh";});
  auto thumb=frax?load_bench_thumb_map(spec,field(task,"_thumb_path").text,paths.roots.cache):HandThumbMap{};
  const auto geometry=derive_hand_production_geometry(spec);std::optional<HandMetricsModel> metric_model;
  if(!args.has("--no-score"))metric_model=prepare_hand_metrics_model(geometry);
  V entries=V::object();auto sequences=bench_sequences(args,paths,entries);
  std::vector<std::pair<std::string,std::string>> jobs;
  for(const auto& seq:sequences)for(const auto& side:args.sides){
    if(args.get("--dataset")=="oakink2"){const auto& sides=field(field(entries,seq),"sides");if(std::none_of(sides.items.begin(),sides.items.end(),[&](auto& x){return x.text==side;}))continue;}
    jobs.emplace_back(seq,side);
  }
  auto job_object=[&](const std::string& seq){if(auto* e=entries.find(seq)){if(auto* o=e->find("object"))return o->text;if(auto* o=e->find("object_id"))return o->text;}auto s=fs::path(seq).filename().string();return s.substr(0,s.find('_'));};
  if(args.get("--order")=="object"){
    std::stable_sort(jobs.begin(),jobs.end(),[&](auto& x,auto& y){return job_object(x.first)<job_object(y.first);});std::set<std::string> objects;for(auto& j:jobs)objects.insert(job_object(j.first));
    std::cout<<"--order object: "<<jobs.size()<<" hand clips of "<<objects.size()<<" objects"<<std::endl;
    if(objects.size()==jobs.size()&&jobs.size()>1)std::cout<<"  warning: no two clips share an object name; give the manifest entries an 'object' field"<<std::endl;
  }
  if(args.integer("--pair-rounds",0)>0){std::vector<std::pair<std::string,std::string>> ordered;std::set<std::string> seen;
    for(const auto& [seq,side]:jobs)if(seen.insert(seq).second){for(const auto& s:{"right","left"})for(const auto& j:jobs)if(j.first==seq&&j.second==s)ordered.push_back(j);}jobs=std::move(ordered);}
  std::set<std::pair<std::string,std::string>> jobset(jobs.begin(),jobs.end());std::set<std::string> owned_left;
  struct Pending {DexterousBenchInput input;std::vector<HandBenchMethod> methods;double load=0;};std::map<std::string,Pending> pending;
  std::vector<V> rows;HandBenchMetrics metrics;
  // An idle queue worker still writes the reference's empty per-method summary.
  for(const auto& method:args.methods)metrics.emplace(method,std::vector<HandClipMetrics>{});
  const auto start=Clock::now();
  for(size_t i=0;i<jobs.size();++i){const auto& [seq,side]=jobs[i];const auto label=(args.get("--dataset")=="oakink2"?seq:bench_label(seq))+(side=="left"?"_left":"");
    const bool paired=args.integer("--pair-rounds",0)>0&&jobset.contains({seq,"right"})&&jobset.contains({seq,"left"});
    if(!paths.queue.empty()){
      if(paired&&side=="left"){if(!owned_left.contains(seq))continue;}
      else{if(!claim_bench_clip(paths.queue,label))continue;if(paired){claim_bench_clip(paths.queue,label+"_left");owned_left.insert(seq);}}
    }
    const auto tc=Clock::now();V row;std::map<std::string,HandClipMetrics> clip_metrics;std::string status;
    auto expected=expected_template(seq,side,args,paths);
    auto hit=expected&&!pending.contains(seq)?load_hand_bench_clip(paths.run/(label+".npz"),paths.run/(label+".json"),key,args.methods,expected):std::optional<HandBenchResume>{};
    if(hit&&paired&&side=="right"){
      auto left=expected_template(seq,"left",args,paths);
      if(!left||!load_hand_bench_clip(paths.run/(label+"_left.npz"),paths.run/(label+"_left.json"),key,args.methods,left))hit.reset();
    }
    if(hit){row=hit->row;clip_metrics=std::move(hit->metrics);status="resumed";}
    else{
      DexterousBenchInput input;std::vector<HandBenchMethod> methods;double load=0;
      if(side=="left"&&pending.contains(seq)){auto p=std::move(pending.at(seq));pending.erase(seq);input=std::move(p.input);methods=std::move(p.methods);load=p.load;}
      else{
        input=prepare_dexterous_bench_input(seq,input_options(seq,side,args,paths,entries));load=elapsed(tc);
        std::optional<DexterousBenchInput> left;if(paired&&side=="right"){left=prepare_dexterous_bench_input(seq,input_options(seq,"left",args,paths,entries));pending[seq].load=left->load_seconds;}
        const bool has_surface=std::find(args.methods.begin(),args.methods.end(),"contact_surface")!=args.methods.end();
        for(const auto& name:args.methods){const auto v=variant(name);auto options=hand_pipeline_options(task,v,!paths.parts.empty());
          options.preparation.initializer_profile=HandInitializerProfile::ProductionFloat32;options.object_collision=!paths.parts.empty();options.object_max_planes=args.integer("--object-max-planes",32);
          options.articulated_object=input.scene.contact.bodies.size()>1;options.contact.episode_metadata=true;
          const auto tm=Clock::now();HandBenchMethod method;method.name=name;
          if(left&&v!="interaction_mesh"&&(!has_surface||v=="surface")){
            HandPairOptions pair;pair.rounds=args.integer("--pair-rounds",0);pair.margin_mm=args.number("--pair-margin-mm",2);pair.weight=args.number("--pair-weight",100);
            auto result=run_hand_pair(spec,input.scene,left->scene,thumb,options,pair);
            method.result=std::move(result.right);method.seconds=elapsed(tm)/2;HandBenchMethod lm;lm.name=name;lm.result=std::move(result.left_mirrored);lm.seconds=elapsed(tm)/2;
            V diagnostics=V::object();diagnostics.set("pair_solve",result.report);method.info.set("diagnostics",diagnostics);lm.info.set("diagnostics",diagnostics);
            pending[seq].methods.push_back(std::move(lm));
          }else{
            method.result=v=="interaction_mesh"?run_hand_keypoints(spec,input.scene.human,input.scene.contact,options.interaction,options.contact,options.object_max_planes):run_hand_pipeline(spec,input.scene.human,input.scene.contact,thumb,options,input.scene.objects);
            method.seconds=elapsed(tm);
            if(left){HandBenchMethod lm;lm.name=name;auto tl=Clock::now();lm.result=v=="interaction_mesh"?run_hand_keypoints(spec,left->scene.human,left->scene.contact,options.interaction,options.contact,options.object_max_planes):run_hand_pipeline(spec,left->scene.human,left->scene.contact,thumb,options,left->scene.objects);lm.seconds=elapsed(tl);pending[seq].methods.push_back(std::move(lm));}
          }
          methods.push_back(std::move(method));
        }
        if(left)pending[seq].input=std::move(*left);
      }
      double score_seconds=0;for(auto& m:methods){auto ts=Clock::now();
        if(metric_model){HandMetricsOptions o;o.name=input.name;o.ray_retry_seed=input.scene.contact.ray_retry_seed;
          m.metrics=evaluate_hand_clip(*metric_model,m.result.q,input.grading_anchors,input.scene.contact.bodies,input.metric_solids,o);
          auto raw=evaluate_hand_clip(*metric_model,m.result.q_raw,input.grading_anchors,{}, {},o);
          V d=m.info.find("diagnostics")?*m.info.find("diagnostics"):V::object();
          if(m.name!="interaction_mesh")d.set("contact_rate_raw",field(raw.summary(),"contact_rate"));m.info.set("diagnostics",d);
          clip_metrics.emplace(m.name,*m.metrics);
          score_seconds+=elapsed(ts);
        }
        ts=Clock::now();
        auto o=hand_pipeline_options(task,variant(m.name),!paths.parts.empty());o.preparation.initializer_profile=HandInitializerProfile::ProductionFloat32;
        o.object_collision=!paths.parts.empty();o.object_max_planes=args.integer("--object-max-planes",32);o.articulated_object=input.scene.contact.bodies.size()>1;
        auto info=hand_bench_diagnostics(spec,input.scene.human,input.scene.contact,thumb,o,m.result,input.scene.objects,input.body_names);
        auto old=m.info;for(const auto& [k,v]:old.entries){
          if(k=="diagnostics"&&info.find(k)){auto merged=*info.find(k);for(const auto& [dk,dv]:v.entries)merged.set(dk,dv);info.set(k,merged);}else info.set(k,v);
        }
        m.info=std::move(info);
        if(side=="left")m.left_robot=hand_left_from_mirrored(m.result.q,spec.name,geometry.solver.joint_names);
        m.seconds+=elapsed(ts);
      }
      auto metadata=row_metadata(input,seq,side,args,settings,key,load);
      if(metric_model){auto ts=Clock::now();metadata.set("human_eq18",hand_bench_human_eq18(input.grading_human.surface.vertices,input.scene.contact.bodies,input.metric_solids,methods.front().metrics->frame_has_anchor,input.scene.contact.ray_retry_seed));score_seconds+=elapsed(ts);}
      if(args.has("--fix-penetration")){auto report=input.penetration_fix_report;size_t count=0;if(input.scene.contact.anchors)for(const auto& frame:*input.scene.contact.anchors)for(const auto& a:frame)count+=a.active;report.set("solver_anchor_frames",integer(count));metadata.set("penetration_fix",report);}
      metadata.set("clip_seconds",V::floating(elapsed(tc)));metadata.set("score_seconds",V::floating(score_seconds));
      row=save_hand_bench_clip(paths.run/(label+".npz"),paths.run/(label+".json"),methods,input.grading_anchors,input.scene.human.motion.fps,input.metadata,input.grading_anchor_metadata,metadata);
      std::ostringstream s;s<<std::fixed<<std::setprecision(1)<<elapsed(tc)<<"s";status=s.str();
    }
    rows.push_back(row);std::cout<<"["<<std::fixed<<std::setprecision(1)<<std::setw(7)<<elapsed(start)<<"s] "<<i+1<<"/"<<jobs.size()<<" "<<label<<" ("<<field(row,"frames").text<<" f): ";
    if(!args.has("--no-score")){for(const auto& m:args.methods){metrics[m].push_back(clip_metrics.at(m));auto rate=field(clip_metrics.at(m).summary(),"contact_rate");std::cout<<m<<" CR "<<100*(rate.kind==V::Kind::Null?0:rate.real)<<"  ";}std::cout<<"("<<status<<")\n";}
    else std::cout<<status<<'\n';std::cout.flush();
  }
  if(args.has("--no-score")){size_t frames=0;for(const auto& r:rows)frames+=std::stoull(field(r,"frames").text);std::cout<<rows.size()<<" clips, "<<frames<<" frames, wall "<<elapsed(start)<<"s\n";return 0;}
  HandBenchSummaryOptions summary;summary.dataset=args.get("--dataset");summary.robot=args.get("--robot");summary.methods=args.methods;summary.settings=settings;summary.sides=args.sides;summary.pair_rounds=args.integer("--pair-rounds",0);
  if(args.clips.empty())summary.manifest=paths.show(paths.manifest);
  std::vector<std::string> paired_methods;bool surface=std::find(args.methods.begin(),args.methods.end(),"contact_surface")!=args.methods.end();
  for(const auto& m:args.methods)if(summary.pair_rounds&&m!="interaction_mesh"&&(!surface||m=="contact_surface"))paired_methods.push_back(m);summary.paired_methods=paired_methods;
  HandBenchGaps gaps;if(std::set<std::string>(args.sides.begin(),args.sides.end()).size()>1){DexterousHandModel model(geometry.solver,spec.urdf.string());gaps=load_hand_bench_gaps(model,paths.run,rows,args.methods);}
  auto report=make_hand_bench_summary(rows,metrics,summary,gaps);std::string stem=args.get("--dataset")+"_results"+args.get("--tag")+(paths.queue.empty()?"":"_w"+std::to_string(getpid()));
  save_hand_bench_summary(paths.out/(stem+".json"),paths.out/(stem+".md"),report);std::cout<<report.markdown<<"wrote "<<stem<<".md / .json to "<<paths.show(paths.out)<<'\n';return 0;
}
} // namespace
#endif
int run_dexterous_retarget(int argc,char** argv){
  for(int i=1;i<argc;++i){const std::string k=argv[i];
    if(k=="--smplx"||k=="--task"||k=="--thumb"||k=="--grab"||k=="--arctic"||k=="--oakink2"||k=="--humoto")return run_legacy_hand_retarget(argc,argv);
  }
  try{
#ifdef HTMR_HAND_STANDARD
    return standard(argc,argv);
#else
    return run_legacy_hand_retarget(argc,argv);
#endif
  }catch(const std::exception& e){std::cerr<<"emr-native dexterous: "<<e.what()<<'\n';return 2;}
}
