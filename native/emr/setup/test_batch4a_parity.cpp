// Frozen, independently executed original Python evidence is input data only.
// This driver never starts Python and never uses a native result as an oracle.
#include "test_support.hpp"
#include <umr/value.hpp>
namespace fs = std::filesystem;
using namespace htmr::emr::setup_test;
const fs::path base="/home/ubuntu/HPX_LOCO_2";
const fs::path default_work=base/"htmr-full-closure/batch4a-setup-parity";
Json payload(const fs::path& p) {
 auto v=umr::parse_yaml(read(p));
 // Value::json serializes nonfinite floats as null: reject them before conversion.
 auto finite=[](const auto& self,const umr::Value& x)->void {
  require(x.kind!=umr::Value::Kind::Float||std::isfinite(x.real),"nonfinite YAML value");
  for(auto& i:x.items)self(self,i);for(auto& i:x.entries)self(self,i.second);
 };finite(finite,v);return Json::parse(v.json());
}
void source_check(const Json& m) {
 require(inventory(m.at("source_configs").get<std::string>(),true)==m.at("source_hashes"),"Reference config sources changed since prepare");
 require(m.at("cases").size()==4,"expected all four setup cases");
 for(std::string c:{"spheres","floor","capsules","build"}) {
  const auto& s=m.at("cases").at(c);
  require(digest(fs::path(m.at("reference").get<std::string>())/"scripts/setup"/(s.at("script").get<std::string>()+".py"))==s.at("script_sha256").get<std::string>(),"Reference script changed: "+c);
 }
}
std::vector<std::string> reference_command(const Json& m,const Json& spec,const std::string& c) {
 std::vector<std::string> suffix={"_oracle",(fs::path(m.at("reference").get<std::string>())/"scripts/setup"/(spec.at("script").get<std::string>()+".py")).string()};
 auto flags=spec.at("flags").get<std::vector<std::string>>();suffix.insert(suffix.end(),flags.begin(),flags.end());
 if(c!="build")suffix.insert(suffix.end(),{"--out","configs/robots/collision/"+spec.at("output").get<std::string>()});return suffix;
}
void oracle_check(const fs::path& work,const Json& m) {
 source_check(m);
 for(auto i=m.at("cases").begin();i!=m.at("cases").end();++i){auto c=i.key();auto root=work/"python"/c;auto r=load(root/"run.json");
  require(r.at("status")=="completed"&&r.at("returncode")==0,"Python oracle incomplete: "+c);
  auto cmd=r.at("command").get<std::vector<std::string>>();auto suffix=reference_command(m,i.value(),c);
  require(cmd.size()==suffix.size()+2&&cmd[0]==m.at("python").get<std::string>()&&fs::path(cmd[0]).filename().string().find("python")!=std::string::npos&&std::equal(suffix.begin(),suffix.end(),cmd.begin()+2),"not an original Python oracle command: "+c);
  require(inventory(root/"configs",true)==r.at("config_hashes_after"),"Python config evidence changed: "+c);
  require(load(root/"baseline.json")==m.at("source_hashes"),"Python baseline differs: "+c);
  require(fs::is_regular_file(root/"configs/robots/collision"/i.value().at("output").get<std::string>()),"Python output missing: "+c);
 }
}
bool ancestor(const fs::path& a,const fs::path& b){auto i=a.begin(),j=b.begin();for(;i!=a.end()&&j!=b.end()&&*i==*j;++i,++j){}return i==a.end();}
void snapshot(const fs::path& source_work,const fs::path& work,const Args& args) {
 auto src=fs::weakly_canonical(source_work),dst=fs::weakly_canonical(work);
 require(!ancestor(src,dst)&&!ancestor(dst,src),"Snapshot workspaces must be independent");
 require(!fs::exists(dst)||fs::is_empty(dst),"Destination must be empty; evidence is never reset");
 auto m=load(src/"manifest.json");oracle_check(src,m);
 for(auto i=m["cases"].begin();i!=m["cases"].end();++i){auto old=src/"python"/i.key(),root=dst/"python"/i.key();copy_tree(old/"configs",root/"configs");
  for(auto name:{"baseline.json","run.json","run.log","command.txt"})fs::copy_file(old/name,root/name);
  save(root/"inherited-evidence.json",{{"source_workspace",src.string()},{"source_case",old.string()},{"run_json_sha256",digest(old/"run.json")},{"note","Reused completed original Python evidence; no Python execution."}});
  auto native=dst/"native"/i.key();copy_tree(m.at("source_configs").get<std::string>(),native/"configs");save(native/"baseline.json",inventory(native/"configs",true));
 }
 m["snapshot"]={{"source_workspace",src.string()},{"source_manifest_sha256",digest(src/"manifest.json")},{"python_evidence","inherited"},{"native_evidence","not_run"}};
 if(!args.get("--native").empty())m["native"]=fs::absolute(args.get("--native")).string();
 save(dst/"manifest.json",m);save(dst/"environment.json",m.at("environment"));
}
int run(const fs::path& work,const Args& args) {
 require(args.get("--backend","native")=="native","Python execution retired: use prepare/snapshot with completed original evidence");
 double timeout=std::stod(args.get("--timeout","240"));require(std::isfinite(timeout)&&timeout>0,"timeout must be finite and positive");
 auto m=load(work/"manifest.json");oracle_check(work,m);auto cases=args.cases;if(cases.empty())cases={"spheres","floor","capsules","build"};bool passed=true;
 for(auto& c:cases){auto spec=m.at("cases").at(c);auto root=fs::absolute(work/"native"/c);auto result=root/"run.json";
  if(fs::exists(result)){auto old=load(result);require(args.flags.count("--retry-failed")&&old.at("status")!="completed"&&inventory(root/"configs",true)==load(root/"baseline.json"),"Refusing to overwrite evidence or mutated configs");
   auto archive=root/("failed-attempt-"+std::to_string(std::chrono::system_clock::now().time_since_epoch().count()));fs::create_directories(archive);for(auto n:{"run.json","run.log","command.txt"})if(fs::exists(root/n))fs::rename(root/n,archive/n);
  }
  Env env=m.at("environment").get<Env>();for(auto& e:environment(root))env[e.first]=e.second;env["EMR_CONFIG_DIR"]=(root/"configs").string();
  auto command_name=spec.at("script").get<std::string>();std::replace(command_name.begin(),command_name.end(),'_','-');
  std::vector<std::string> cmd={fs::absolute(args.get("--native",m.at("native").get<std::string>())).string(),"setup",command_name};auto flags=spec.at("flags").get<std::vector<std::string>>();cmd.insert(cmd.end(),flags.begin(),flags.end());if(c!="build")cmd.insert(cmd.end(),{"--out","configs/robots/collision/"+spec.at("output").get<std::string>()});
  // JSON argv is unambiguous and avoids shell interpretation.
  put(root/"command.txt",Json(cmd).dump()+"\n");
  Json record={{"driver_sha256",digest("/proc/self/exe")},{"executable_sha256",fs::is_regular_file(cmd[0])?Json(digest(cmd[0])):Json()},{"command",cmd},{"cwd",root.string()},{"environment",env},{"timeout_seconds",timeout},{"status","running"}};
  save(result,record);auto start=std::chrono::steady_clock::now();auto p=process(cmd,root,env,timeout);put(root/"run.log",p.out+p.err);record["returncode"]=p.timeout?Json():Json(p.code);record["status"]=p.timeout?"timeout":p.code==0?"completed":"failed";record["elapsed_seconds"]=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
  auto artifact=root/"configs/robots/collision"/spec.at("output").get<std::string>();
  if(record["status"]=="completed") {try{require(fs::is_regular_file(artifact),"CLI returned zero without output");auto data=payload(artifact);record["output_sha256"]=digest(artifact);record["output_keys"]=Json::array();for(auto i=data.begin();i!=data.end();++i)record["output_keys"].push_back(i.key());auto meta=data.value("meta",Json::object());record["summary"]=Json::object();for(auto k:{"num_spheres","num_hand_spheres","num_points","num_capsules","self_collision"})if(meta.contains(k))record["summary"][k]=meta[k];record["summary"]["link_reports"]=meta.value("links",meta.value("hand_links",Json::object()));}catch(const std::exception&e){record["status"]="failed";record["error"]=e.what();}}
  record["config_hashes_after"]=inventory(root/"configs",true);record["changed_config_paths"]=changed(load(root/"baseline.json"),record["config_hashes_after"]);save(result,record);passed=passed&&record["status"]=="completed";
 }
 return passed?0:1;
}
Json comparison_result(){return {{"runs",Json::object()},{"mismatches",Json::array()},{"pair_lists",Json::array()},{"numeric_errors",Json::object()},{"status","untested"}};}
void compare_value(const Json& a,const Json& b,const std::string& path,Json& r,double atol) {
 auto mismatch=[&](const std::string& kind){r["mismatches"].push_back({{"path",path},{"kind",kind},{"python",a},{"native",b}});};
 if(a.is_object()&&b.is_object()) {
  Json ka=Json::array(),kb=Json::array();for(auto i=a.begin();i!=a.end();++i)ka.push_back(i.key());for(auto i=b.begin();i!=b.end();++i)kb.push_back(i.key());r["structured_keys"].push_back({{"path",path},{"python",ka},{"native",kb},{"same_keys",ka==kb}});if(ka!=kb)mismatch("keys");for(auto i=a.begin();i!=a.end();++i)if(b.contains(i.key()))compare_value(i.value(),b.at(i.key()),path+"/"+i.key(),r,atol);
 }else if(a.is_array()&&b.is_array()) {
  auto leaf=path.substr(path.find_last_of('/')+1);bool pairs=(leaf.find("pair")!=std::string::npos||path.find("dropped_overlap")!=std::string::npos)&&std::all_of(a.begin(),a.end(),[](auto& x){return x.is_array();})&&std::all_of(b.begin(),b.end(),[](auto& x){return x.is_array();});
  if(pairs){Json only_a=Json::array(),only_b=Json::array();for(auto& x:a)if(std::find(b.begin(),b.end(),x)==b.end())only_a.push_back(x);for(auto& x:b)if(std::find(a.begin(),a.end(),x)==a.end())only_b.push_back(x);r["pair_lists"].push_back({{"path",path},{"python_count",a.size()},{"native_count",b.size()},{"exact",a==b},{"python_only",only_a},{"native_only",only_b}});if(a!=b)mismatch("ordered_pairs");}
  if(a.size()!=b.size())mismatch("length");for(size_t i=0;i<std::min(a.size(),b.size());++i)compare_value(a[i],b[i],path+"/"+std::to_string(i),r,atol);
 }else if(a.is_number()&&b.is_number()) {
  auto error=std::abs(a.get<double>()-b.get<double>());std::string group=path.find("/coverage/")!=std::string::npos?"coverage":path.find("inflation")!=std::string::npos?"inflation":"other";
  auto& s=r["numeric_errors"][group];if(s.is_null())s={{"compared",0},{"max_absolute_error",0.0},{"worst_path",nullptr}};s["compared"]=s["compared"].get<int>()+1;if(error>s["max_absolute_error"].get<double>()){s["max_absolute_error"]=error;s["worst_path"]=path;}
  if(!std::isfinite(error)||(a.is_number_integer()&&b.is_number_integer()?a!=b:error>atol))mismatch("numeric");
 }else if(a.type()!=b.type()||a!=b)mismatch("value");
}
void comparator_checks() {
 auto check=[](const Json& a,const Json& b,const std::string& path,bool pass,double tol=1e-6) {
  auto r=comparison_result();compare_value(a,b,path,r,tol);
  require(r["mismatches"].empty()==pass,"comparator control failed: "+path);
 };
 check(1,2,"/integer",false,10);
 check(1.0,1.0000005,"/coverage/value",true);
 check(1.0,1.000002,"/inflation",false);
 check(true,1,"/boolean",false);
 check(nullptr,"null","/type",false);
 check(Json{{"a",1}},Json{{"b",1}},"/keys",false);
 check(Json::array({1}),Json::array({1,2}),"/length",false);
 check(Json::array({Json::array({"a","b"}),Json::array({"b","c"})}),
       Json::array({Json::array({"b","c"}),Json::array({"a","b"})}),"/pairs",false);
 check(Json{{"a",Json::array({1,true,nullptr})}},Json{{"a",Json::array({1,true,nullptr})}},"/nested",true);
}
int compare(const fs::path& work,double atol) {
 require(std::isfinite(atol)&&atol>=0,"atol must be finite and nonnegative");auto m=load(work/"manifest.json");oracle_check(work,m);
 Json report={{"absolute_tolerance",atol},{"scope",m.at("scope")},{"cases",Json::object()},{"passed",true}};
 for(auto it=m.at("cases").begin();it!=m.at("cases").end();++it){auto c=it.key();const auto& spec=it.value();auto r=comparison_result();auto robot=c=="build"?"unitree_g1_sharpa_wave":"unitree_g1";std::string output="robots/collision/"+spec.at("output").get<std::string>();std::set<std::string> expected={output};bool writes=c=="spheres"||c=="build";if(writes)expected.insert("robots/"+std::string(robot)+".json");
  for(std::string backend:{"python","native"}){auto root=work/backend/c;try{
   auto record=load(root/"run.json");r["runs"][backend]=record.value("status","not_run");require(record.at("status")=="completed","run not completed");auto hashes=inventory(root/"configs",true);auto changes=changed(load(root/"baseline.json"),hashes);bool allowed=std::all_of(changes.begin(),changes.end(),[&](auto& p){return expected.count(p);});
   Json controls={{"changed_paths",changes},{"only_expected_writes",allowed},{"recorded_hashes_match_actual",record.at("config_hashes_after")==hashes}};
   if(writes){auto cfg=load(root/"configs/robots"/(std::string(robot)+".json"));std::string selected=c=="spheres"?"batch4a":"fitted";auto entry=cfg.value("collision_spheres",Json::object()).value(selected,Json::object());controls["default_set_written"]=cfg.value("default_spheres",Json())==Json(selected);controls["sphere_source_written"]=entry.value("source",Json())==Json("config:"+output);controls["pair_list_written"]=entry.value("self_collision",Json::object()).value("pairs",Json()).is_array();}
   r["backend_controls"][backend]=controls;for(auto k=controls.begin();k!=controls.end();++k)if(k.key()!="changed_paths"&&!k.value().get<bool>())r["mismatches"].push_back({{"kind","backend_control_failed"},{"backend",backend},{"control",k.key()}});
   require(Json(changes)==record.at("changed_config_paths"),"recorded changed paths differ from actual");r["config_changes"][backend]=record.at("changed_config_paths");auto artifact=root/"configs"/output;auto data=payload(artifact);auto meta=data.value("meta",Json::object());Json counts=Json::object(),keys=Json::array();for(auto k:{"num_spheres","num_hand_spheres","num_points","num_capsules"})if(meta.contains(k))counts[k]=meta[k];for(auto k=data.begin();k!=data.end();++k)keys.push_back(k.key());r["artifacts"][backend]={{"path",artifact.string()},{"sha256",digest(artifact)},{"keys",keys},{"counts",counts},{"link_reports",meta.value("links",meta.value("hand_links",Json::object()))}};
  }catch(const std::exception&e){r["mismatches"].push_back({{"kind","invalid_or_missing_evidence"},{"backend",backend},{"error",e.what()}});}}
  if(r["mismatches"].empty()){r["status"]="tested";compare_value(payload(work/"python"/c/"configs"/output),payload(work/"native"/c/"configs"/output),"/output",r,atol);auto rel=fs::path("configs/robots")/(std::string(robot)+".json");compare_value(load(work/"python"/c/rel),load(work/"native"/c/rel),"/config",r,atol);if(r["config_changes"]["python"]!=r["config_changes"]["native"])r["mismatches"].push_back({{"kind","changed_config_paths"}});}
  r["passed"]=r["mismatches"].empty();if(!r["passed"].get<bool>())report["passed"]=false;report["cases"][c]=r;
 }
 report["source_configs_unchanged"]=inventory(m.at("source_configs").get<std::string>(),true)==m.at("source_hashes");if(!report["source_configs_unchanged"].get<bool>())report["passed"]=false;save(work/"comparison.json",report);std::cout<<"Report: "<<work/"comparison.json"<<" passed="<<report["passed"]<<'\n';return report["passed"].get<bool>()?0:1;
}
int main(int argc,char**argv){try{require(argc>=2,"actions: prepare, snapshot, run, compare, check, self-check");std::string action=argv[1];Args args(argc,argv,2);auto work=fs::absolute(args.get("--work",default_work.string()));
 comparator_checks();if(action=="self-check")return 0;
 if(action=="prepare"||action=="snapshot"){snapshot(args.get("--from-work",default_work.string()),work,args);return 0;}
 if(action=="run")return run(work,args);
 if(action=="compare")return compare(work,std::stod(args.get("--atol","1e-6")));
 if(action=="check"){Workspace temp;auto fresh=temp.path/"evidence";snapshot(args.get("--from-work",default_work.string()),fresh,args);int rc=run(fresh,args);int compared=compare(fresh,std::stod(args.get("--atol","1e-6")));if(!args.get("--report").empty())save(fs::absolute(args.get("--report")),load(fresh/"comparison.json"));return rc||compared;}
 throw std::runtime_error("unknown action; original reference generation is external, never executed by CTest");
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
