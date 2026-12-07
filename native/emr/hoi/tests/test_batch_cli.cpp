#include "cli_test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::cli_test;
int main(int argc,char** argv){try{
 require(argc==2,"usage: test_batch_cli EXE");auto exe=fs::absolute(argv[1]);std::vector<std::string> prefix{exe.string()};if(exe.filename()=="emr-native")prefix.insert(prefix.end(),{"retarget","hoi"});Temp tmp("htmr-hoi-batch-");auto root=tmp.path;auto configs=root/"configs/emr/datasets";fs::create_directories(configs);
 write_json(configs/"hoi_small17.json",{{"clips",Json::array({{{"dataset","grab"},{"sequence","s1/first"},{"window",{4,12}},{"tags",{"first"}}},{{"dataset","arctic"},{"sequence","s01/box_use_01"}},{{"dataset","humoto"},{"sequence","seq/cup"}}})}});
 auto old=root/"old list.json";write_json(old,{{"sequences",{"s1/first","s2/last"}}});
 std::map<std::string,std::string> env{{"HTMR_EMR_ROOT",root.string()},{"EMR_CONFIG_DIR","configs/emr"},{"EMR_OUTPUTS_DIR","outputs"},{"EMR_DATA_DIR","absent"}};
 for(auto k:{"EMR_GRAB_DIR","EMR_ARCTIC_DIR","EMR_HUMOTO_DIR","EMR_MANO_DIR","EMR_BODY_MODELS_DIR"})env[k]=(root/"absent").string();
 auto seed=[&](const fs::path& folder){fs::create_directories(folder);for(auto name:{"s1_first","arctic_s01_box_use_01","humoto_seq_cup","s2_last"})write_json(folder/(std::string(name)+".json"),{{"timing",{{"solve_s",2.0},{"frames",10.0}}}});};
 auto invoke=[&](const std::vector<std::string>& args,int code=0){auto cmd=prefix;cmd.insert(cmd.end(),args.begin(),args.end());auto r=run(cmd,root,env,60);require(r.code==code,"exit mismatch: "+Json(args).dump()+"\n"+r.out+r.err);return r.out;};
 seed(root/"outputs/hoi/hand_first");auto output=invoke({});require(count(output,": exists")==3&&has(output,"3 clips, 30 frames, solve 6.0 s: 5.0 FPS"),"default skip totals");
 auto out=root/"outputs/custom/decoupled_tag";seed(out);std::vector<std::string> common{"--clips","hoi_small17",old.string(),"grab:s1/first@0-4","--method=decoupled","--out-dir","custom","--tag","_tag","--set","couple=False","--hand-template","mean"};
 std::map<fs::path,std::string> before;for(auto p:files(out,".json"))before[p]=read(p);output=invoke(common);require(count(output,": exists")==4&&has(output,"4 clips, 40 frames, solve 8.0 s: 5.0 FPS"),"deduplicated skip totals");for(auto& [p,b]:before)require(read(p)==b,"resume changed "+p.string());auto args=common;args.push_back("--overwrite");invoke(args,1);
 cpu_set_t affinity;CPU_ZERO(&affinity);require(sched_getaffinity(0,sizeof affinity,&affinity)==0,"CPU affinity unavailable");std::vector<int> cores;for(int i=0;i<CPU_SETSIZE&&cores.size()<2;++i)if(CPU_ISSET(i,&affinity))cores.push_back(i);require(!cores.empty(),"empty affinity");auto spec=std::to_string(cores.front());if(cores.size()>1)spec+=(cores.back()-cores.front()==1?"-":",")+std::to_string(cores.back());else spec+="-"+spec;
 args=common;args.insert(args.end(),{"--cores",spec,"--clips-per-process","2"});output=invoke(args);auto end=output.find_last_not_of("\r\n");auto start=output.rfind('\n',end);auto last=output.substr(start==std::string::npos?0:start+1);require(count(output,": exists")==4&&has(last,"4 clips, 40 frames, solve 8.0 s"),"worker aggregate totals");
 args=common;args.insert(args.end(),{"--worker","--cores",std::to_string(cores[0])});require(count(invoke(args),": exists")==4,"direct worker skips");
 output=invoke({"--clips","grab:s0/missing","s1_first","s2_last","--cores",std::to_string(cores[0]),"--clips-per-process","2","--out-dir","custom","--method","decoupled","--tag","_tag"},1);require(!has(output,"s1_first: exists")&&has(output,"s2_last: exists"),"failed batch isolation and reaping");
 auto absolute=root/"absolute results";seed(absolute/"decoupled");require(has(invoke({"--clips=s1_first","--method","decoupled","--out-dir",absolute.string()}),"s1_first: exists"),"absolute output path");
 for(auto bad:std::vector<std::vector<std::string>>{{"--clips"},{"--max-frames","0"},{"--hand-template","bad"},{"--method","bad"},{"--cores","-1"},{"--unknown"},{"--window-start","1"},{"--clips","bad:clip"},{"--clips-per-process","bad"}})invoke(bad,1);
 std::cout<<"HOI CLI defaults, lists, deduplication, skip totals, overwrite, workers and failures passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
