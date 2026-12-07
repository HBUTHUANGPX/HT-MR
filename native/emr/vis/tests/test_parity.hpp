#pragma once
#include "test_support.hpp"
namespace htmr::emr::vis_test {
inline void same_record(const J& original,const J& raw,const J& env,const J& c,const std::filesystem::path& ref,const std::filesystem::path& b,bool batch_b){
 check(original.at("returncode")==0&&raw.at("returncode")==0,"reference command failed");
 if(batch_b)check(original.at("status")=="pass"&&raw.at("status")=="pass","reference status");
 for(auto key:{"argv","cwd","environment","script_sha256","fixture_hashes"})check(original.at(key)==raw.at(key),std::string("reference raw/canonical ")+key);
 check(original.at("argv")==c.at("argv")&&original.at("environment")==env&&original.at("cwd").get<std::string>()==ref.string(),"same arguments/cwd/environment");
 check(original.at("script_sha256").get<std::string>()==sha(ref/c.at("script").get<std::string>()),"original script changed");
 auto expected=batch_b?J{{"inputs",hashes(b/"inputs")},{"fixtures",hashes(b/"fixtures")}}:hashes(b/"fixtures");
 check(original.at("fixture_hashes")==expected,"fixture hashes");if(!batch_b)check(original.at("input_hashes")==hashes(b/"inputs"),"input hashes");
}
inline std::vector<std::string> command(const std::string& binary,const J& c){auto a=strings(c.at("native_prefix"));a.insert(a.begin(),binary);auto tail=strings(c.at("argv"));a.insert(a.end(),tail.begin(),tail.end());return a;}
inline J invocation(const std::string& binary,const J& c,const J& env,const std::filesystem::path& ref,const std::filesystem::path& out,bool raw,int timeout){
 std::filesystem::create_directories(out);auto e=env;if(raw)e["HTMR_VIS_RAW_CAPTURE"]=out.string();auto a=command(binary,c);auto hash=sha(binary);auto start=std::chrono::steady_clock::now();auto r=run(a,e,ref,timeout);write(out/"run.log",r.out+r.err);
 J rec={{"command",a},{"argv",c.at("argv")},{"cwd",ref.string()},{"environment",env},{"returncode",r.code},{"status",r.code==0?"pass":"fail"},{"raw",raw},{"executable_sha256",hash},{"script_sha256",sha(ref/c.at("script").get<std::string>())},{"wall_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()}};write_json(out/"command.json",rec);check(r.code==0,"CLI failed: "+(out/"run.log").string());return rec;
}
inline J video_meta(const std::filesystem::path& p,const RGB& a){auto s=probe(p);return {{"shape",a.shape},{"fps",fps(s)},{"codec",s.at("codec_name")},{"pix_fmt",s.at("pix_fmt")},{"sha256",sha(p)}};}
inline std::vector<std::string> inventory(const std::filesystem::path& p){std::vector<std::string> a;for(auto& e:std::filesystem::recursive_directory_iterator(p))if(e.is_regular_file())a.push_back(std::filesystem::relative(e.path(),p).generic_string());std::sort(a.begin(),a.end());return a;}
inline void validate_case_names(const J& cases,bool batch_b){std::set<std::string> expected=batch_b?std::set<std::string>{"dex-all3","dex-active-concat","bimanual-all3-concat","hoi-base","hoi-eval-colors","hoi-sheet-only"}:std::set<std::string>{"loco-default","loco-human-collision","hoi-default","hoi-collision-still"};std::set<std::string> actual;for(auto& item:cases.items())actual.insert(item.key());check(actual==expected,"full case coverage required");}
inline int parity(int argc,char** argv,bool batch_b){
 std::vector<std::string> args(argv+1,argv+argc);check(!args.empty()&&args[0]=="verify-native","usage: verify-native --base DIR --binary BIN --capture-binary BIN [--total-timeout N]");
 std::filesystem::path b=option(args,"--base"),ref=option(args,"--reference","/home/ubuntu/HPX_LOCO_2/htmr-reference-emr");auto binary=option(args,"--binary"),capture=option(args,"--capture-binary");check(!b.empty()&&!binary.empty()&&!capture.empty(),"both binaries and base required");check(option(args,"--case").empty(),"all cases required");int timeout=std::stoi(option(args,"--timeout","300")),total=std::stoi(option(args,"--total-timeout",batch_b?"600":"300"));check(timeout>0&&total>0,"positive timeout");deadline=std::chrono::steady_clock::now()+std::chrono::seconds(total);
 Lock lock(b/(batch_b?".parity.lock":".batch3a-vis-parity.lock"));frozen(b,batch_b);auto env=json(b/"environment.json"),cases=json(b/"cases.json");validate_case_names(cases,batch_b);if(batch_b){check(json(b/"fixture-hashes.json")==J{{"inputs",hashes(b/"inputs")},{"fixtures",hashes(b/"fixtures")}},"fixture inventory changed");auto contact=json(b/"fixture-provenance.json").at("stored_contacts").at("fixtures/active/s1_active.npz");check(contact.at("active_anchor_frame_entries").get<int>()>0&&contact.at("sha256").get<std::string>()==sha(b/"fixtures/active/s1_active.npz"),"active contact fixture coverage");}J report={{"schema",2},{"status","pass"},{"policy","Frozen independent original reference; exact metadata, inventory, JSON/TXT; decoded per-frame MAE <=0.25, raw/PNG <=0.025; 3A title strips exact."},{"cases",J::object()}};
 std::filesystem::create_directories(b/"work");
 for(auto& item:cases.items()){
  const auto& name=item.key();const auto& c=item.value();auto p=b/"python"/name,pr=b/"python-raw"/name,n=b/"native"/name,nr=b/"native-raw"/name;
  same_record(json(p/"command.json"),json(pr/"command.json"),env,c,ref,b,batch_b);
  std::filesystem::remove_all(n);std::filesystem::remove_all(nr);J result=J::object();auto argv_case=strings(c.at("argv"));
  if(!batch_b){
   std::filesystem::path product=option(argv_case,"--out");check(product.parent_path()==b/"work","output outside work");std::filesystem::remove(product);auto still=product;still.replace_extension(".png");std::filesystem::remove(still);
   invocation(binary,c,env,ref,n,false,timeout);std::filesystem::copy_file(product,n/"video.mp4");auto decoded=decode(n/"video.mp4");auto pm=json(p/"video.json"),nm=video_meta(n/"video.mp4",decoded);
   check(decoded.shape[0]==6&&nm["shape"]==pm["shape"]&&nm["fps"]==pm["fps"],"3A frame count/shape/fps");result["decoded_rgb"]=pixels(npy(p/"decoded.npy"),decoded,.25);write_json(n/"video.json",nm);
   if(std::filesystem::exists(p/"still.png")){std::filesystem::copy_file(still,n/"still.png");result["still_rgb"]=pixels(decode(p/"still.png",true),decode(n/"still.png",true));}
   std::filesystem::remove(still);invocation(capture,c,env,ref,nr,true,timeout);auto observed=stack(captures(nr,6,true),0,6);auto expected=npy(pr/"frames.npy");result["raw_rgb"]=pixels(expected,observed,.025,name.starts_with("hoi-")?28:32);result["python_encoding_delta"]=pixels(expected,npy(p/"decoded.npy"));result["native_encoding_delta"]=pixels(observed,decoded);
  } else {
   std::filesystem::path product=c.at("output").get<std::string>();check(product.parent_path()==b/"work","output outside work");auto expected=strings(c.at("artifacts"));std::sort(expected.begin(),expected.end());
   for(bool raw:{false,true}){
    auto out=raw?nr:n;std::filesystem::remove_all(product);invocation(raw?capture:binary,c,env,ref,out,raw,timeout);check(inventory(product)==expected,"exact artifact inventory "+name);std::filesystem::copy(product,out/"artifacts",std::filesystem::copy_options::recursive);J metadata=J::object();
    for(auto& f:expected){auto actual=out/"artifacts"/f;
     if(std::filesystem::path(f).extension()==".mp4"){
      auto a=decode(actual);auto meta=video_meta(actual,a);size_t frames=c.at("frames");if(f=="combined.mp4")frames*=c.at("videos").size();check(a.shape[0]==frames&&meta["fps"]==c["fps"],"3B count/fps");auto pm=json(p/"videos.json").at(f);for(auto key:{"shape","fps","codec","pix_fmt"})check(meta[key]==pm[key],f+" metadata "+key);metadata[f]=meta;result[raw?"raw_run_artifacts":"artifacts"][f]=pixels(npy(p/(std::filesystem::path(f).stem().string()+".decoded.npy")),a,.25);
     }else if(std::filesystem::path(f).extension()==".png")result[raw?"raw_run_artifacts":"artifacts"][f]=pixels(decode(p/"artifacts"/f,true),decode(actual,true),.025);
     else if(std::filesystem::path(f).extension()==".json")check(json(actual)==json(p/"artifacts"/f),f+" JSON mismatch");else check(bytes(actual)==bytes(p/"artifacts"/f),f+" bytes mismatch");
    }
    write_json(out/"videos.json",metadata);
    if(std::filesystem::exists(product/"s1_active_f0099.png"))check(decode(product/"s1_active_f0003.png",true).data==decode(product/"s1_active_f0099.png",true).data,"still clamping");
    if(raw){size_t frames=c.at("frames");auto observed=captures(out,c.at("raw_frames"),false);size_t i=0;for(auto& v:c.at("videos")){auto stem=std::filesystem::path(v.get<std::string>()).stem().string();auto expected_raw=npy(pr/(stem+".npy"));check(expected_raw.shape[0]==frames,"reference raw count");result["raw_rgb"][stem]=pixels(expected_raw,stack(observed,i*frames,frames),.025);++i;}}
   }
  }
  report["cases"][name]=result;std::cout<<name<<" passed\n";
 }
 if(batch_b){
  auto calls=json(b/"python-raw/hoi-eval-colors/s1_active.observer.json").at("scene_color_calls");check(calls.value("gate",0)>0&&calls.value("hover",0)>0,"original gate/hover calls absent");
  for(auto side:{"python","native"})for(int t=0;t<4;++t){std::string f="s1_active_f000"+std::to_string(t)+".png";auto a=decode(b/side/"hoi-base/artifacts"/f,true),z=decode(b/side/"hoi-eval-colors/artifacts"/f,true);auto diff=pixels(a,z);check(t==0?diff["max_abs_error"]==0:diff["max_abs_error"].get<int>()>0,"controlled annotation effect");report["eval_annotation_image_effect"][side][std::to_string(t)]=diff;}
 }
 frozen(b,batch_b);write_json(b/"comparison.json",report);if(batch_b)write_json(b/"regression-evidence.json",report);return 0;
}
// Finite jobs2/skip-existing regression with a fresh, same-invocation jobs1 baseline.
inline int behavior(int argc,char** argv){
 std::vector<std::string> args(argv+1,argv+argc);
 std::filesystem::path b=option(args,"--base"),ref=option(args,"--reference","/home/ubuntu/HPX_LOCO_2/htmr-reference-emr");
 auto binary=option(args,"--binary");
 check(!b.empty()&&!binary.empty(),"behavior requires base/binary");
 Lock lock(b/".parity.lock");
 // A failed new run must not leave a previous successful report behind.
 std::filesystem::remove(b/"behavior-validation-native.json");
 frozen(b,true);
 auto env=json(b/"environment.json"),cases=json(b/"cases.json");
 J report;
 Temp baseline_root;
 for(auto name:{"dex-active-concat","bimanual-all3-concat"}){
  auto c=cases.at(name);
  auto a=strings(c.at("argv"));
  auto expected=strings(c.at("artifacts"));
  std::sort(expected.begin(),expected.end());
  auto out=b/"behavior-logs/native"/name;
  std::filesystem::remove_all(out);

  // Always render jobs1 now; CTest DEPENDS does not establish a successful
  // parity run, and canonical native artifacts may belong to another binary.
  auto baseline=baseline_root.path/name;
  auto baseline_case=c;
  auto baseline_args=a;
  replace(baseline_args,"--out-dir",baseline.string());
  replace(baseline_args,"--jobs","1");
  baseline_case["argv"]=baseline_args;
  report[name]["jobs1"]=invocation(binary,baseline_case,env,ref,out/"jobs1",false,300);
  check(inventory(baseline)==expected,"jobs1 inventory");

  auto product=b/"behavior-work/native"/name;
  replace(a,"--out-dir",product.string());
  replace(a,"--jobs","2");
  c["argv"]=a;
  std::filesystem::remove_all(product);
  report[name]["jobs2"]=invocation(binary,c,env,ref,out/"jobs2",false,300);
  check(report[name]["jobs1"]["executable_sha256"]==report[name]["jobs2"]["executable_sha256"],"binary changed between jobs1 and jobs2");
  check(inventory(product)==expected,"jobs2 inventory");
  auto videos=strings(c.at("videos"));
  videos.push_back("combined.mp4");
  for(auto& v:videos){
   auto canonical=decode(baseline/v);
   auto measured=pixels(canonical,decode(product/v),0);
   report[name]["jobs1_vs_jobs2_decoded"][v]=measured;
  }
  if(std::string(name)=="dex-active-concat"){
   J before,after;
   for(auto& v:c.at("videos")){
    auto p=product/v.get<std::string>();
    before[v.get<std::string>()]={{"mtime",std::filesystem::last_write_time(p).time_since_epoch().count()},{"sha256",sha(p)}};
   }
   report[name]["skip_existing_run"]=invocation(binary,c,env,ref,out/"skip-existing",false,300);
   check(report[name]["jobs2"]["executable_sha256"]==report[name]["skip_existing_run"]["executable_sha256"],"binary changed before skip-existing");
   for(auto& v:c.at("videos")){
    auto p=product/v.get<std::string>();
    after[v.get<std::string>()]={{"mtime",std::filesystem::last_write_time(p).time_since_epoch().count()},{"sha256",sha(p)}};
   }
   check(before==after,"existing clips rewritten");
   check(bytes(out/"skip-existing/run.log").find("0 to render")!=std::string::npos,"skip queue not empty");
   report[name]["skip_existing"]=true;
  }
 }
 frozen(b,true);
 write_json(b/"behavior-validation-native.json",report);
 return 0;
}
}
