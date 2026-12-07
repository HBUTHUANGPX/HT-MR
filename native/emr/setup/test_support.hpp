#pragma once
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <cerrno>
#include <sys/wait.h>
#include <unistd.h>
namespace htmr::emr::setup_test {
using Json = nlohmann::json;
using Env = std::map<std::string,std::string>;
inline void require(bool ok, const std::string& message) { if (!ok) throw std::runtime_error(message); }
inline std::string read(const std::filesystem::path& p) { std::ifstream f(p, std::ios::binary); require(bool(f), "read: " + p.string()); return {std::istreambuf_iterator<char>(f), {}}; }
inline void put(const std::filesystem::path& p, const std::string& s) { std::filesystem::create_directories(p.parent_path()); std::ofstream f(p, std::ios::binary); f << s; require(bool(f), "write: " + p.string()); }
inline Json load(const std::filesystem::path& p) { return Json::parse(read(p)); }
inline void save(const std::filesystem::path& p, const Json& j) { put(p, j.dump(2) + "\n"); }
inline std::string digest(const std::filesystem::path& p) {
 auto data=read(p); unsigned char hash[EVP_MAX_MD_SIZE]; unsigned int size=0;
 require(EVP_Digest(data.data(), data.size(), hash, &size, EVP_sha256(), nullptr)==1,"SHA256 failed");
 std::ostringstream s; for(unsigned int i=0;i<size;++i) s<<std::hex<<std::setw(2)<<std::setfill('0')<<int(hash[i]); return s.str();
}
inline Json inventory(const std::filesystem::path& root, bool hashes=false) {
 Json j=Json::object(); if(!std::filesystem::exists(root)) return j;
 for(const auto& e:std::filesystem::recursive_directory_iterator(root)) {
  auto key=e.path().lexically_relative(root).generic_string();
  if(hashes) { if(e.is_regular_file()) j[key]=digest(e.path()); }
  else if(e.is_symlink()) j[key]=Json::array({"symlink",std::filesystem::read_symlink(e.path()).string()});
  else if(e.is_regular_file()) j[key]=Json::array({"file",digest(e.path())});
  else if(e.is_directory()) j[key]=Json::array({"directory"});
 } return j;
}
inline std::vector<std::string> changed(const Json& a,const Json& b) {
 std::set<std::string> keys; for(auto i=a.begin();i!=a.end();++i)keys.insert(i.key()); for(auto i=b.begin();i!=b.end();++i)keys.insert(i.key());
 std::vector<std::string> out; for(auto& k:keys) if(!a.contains(k)||!b.contains(k)||a[k]!=b[k])out.push_back(k); return out;
}
struct Workspace {
 std::filesystem::path path;
 Workspace() { auto s=(std::filesystem::temp_directory_path()/"emr-setup-test-XXXXXX").string(); std::vector<char>b(s.begin(),s.end());b.push_back(0);auto p=mkdtemp(b.data());require(p,"mkdtemp");path=p; }
 ~Workspace(){std::error_code ec;std::filesystem::remove_all(path,ec);}
};
inline Env environment(const std::filesystem::path& root) {
 return {{"EMR_CONFIG_DIR",(root/"absent-configs").string()},{"EMR_CACHE_DIR",(root/"cache").string()},{"EMR_OUTPUTS_DIR",(root/"outputs").string()},{"EMR_DATA_DIR",(root/"data").string()},{"OMP_NUM_THREADS","1"},{"OPENBLAS_NUM_THREADS","1"},{"MKL_NUM_THREADS","1"}};
}
struct Process { int code; bool timeout; std::string out,err; };
// Capture outside the tested tree, bound the whole process group, reap before returning.
inline Process process(const std::vector<std::string>& command,const std::filesystem::path& cwd,const Env& env,double seconds=20) {
 require(!command.empty()&&std::isfinite(seconds)&&seconds>0,"invalid process/timeout");
 FILE* out=tmpfile();FILE* err=tmpfile();require(out&&err,"tmpfile");
 std::vector<char*> argv;for(auto& s:command)argv.push_back(const_cast<char*>(s.c_str()));argv.push_back(nullptr);
 auto pid=fork();require(pid>=0,"fork");
 if(pid==0){setpgid(0,0);if(chdir(cwd.c_str())!=0)_exit(126);for(auto& e:env)setenv(e.first.c_str(),e.second.c_str(),1);dup2(fileno(out),1);dup2(fileno(err),2);execv(argv[0],argv.data());_exit(127);}
 setpgid(pid,pid);int status=0;bool timeout=false;auto start=std::chrono::steady_clock::now();
 for(;;){auto r=waitpid(pid,&status,WNOHANG);if(r==pid)break;if(r<0&&errno!=EINTR)throw std::runtime_error("waitpid");if(std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()>seconds){timeout=true;kill(-pid,SIGKILL);while(waitpid(pid,&status,0)<0&&errno==EINTR){}break;}std::this_thread::sleep_for(std::chrono::milliseconds(10));}
 auto capture=[](FILE* f){rewind(f);std::string s;char b[8192];size_t n;while((n=fread(b,1,sizeof b,f)))s.append(b,n);fclose(f);return s;};
 return {WIFEXITED(status)?WEXITSTATUS(status):128+(WIFSIGNALED(status)?WTERMSIG(status):0),timeout,capture(out),capture(err)};
}
inline void invoke(const std::vector<std::string>& command,const std::filesystem::path& cwd,const Env& env,int expected=0,const std::string& diagnostic="") {
 auto p=process(command,cwd,env);require(!p.timeout,"command timed out");require(p.code==expected,"expected exit "+std::to_string(expected)+", got "+std::to_string(p.code)+"\n"+p.out+"\n"+p.err);require(diagnostic.empty()||p.err.find(diagnostic)!=std::string::npos,"missing diagnostic: "+diagnostic+"\n"+p.err);
}
inline void copy_tree(const std::filesystem::path& source,const std::filesystem::path& target){std::filesystem::create_directories(target.parent_path());std::filesystem::copy(source,target,std::filesystem::copy_options::recursive);}
struct Args {
 std::map<std::string,std::string> values;std::set<std::string> flags;std::vector<std::string> cases;
 Args(int argc,char**argv,int begin=1){for(int i=begin;i<argc;++i){std::string k=argv[i];if(k=="--parser-only"||k=="--retry-failed")flags.insert(k);else if(k=="--cases"){while(i+1<argc&&std::string(argv[i+1]).rfind("--",0)!=0)cases.push_back(argv[++i]);require(!cases.empty(),"--cases requires values");}else{require(k.rfind("--",0)==0&&i+1<argc,"missing option value: "+k);values[k]=argv[++i];}}}
 std::string get(const std::string& k,const std::string& fallback="")const{auto i=values.find(k);return i==values.end()?fallback:i->second;}
};
}
