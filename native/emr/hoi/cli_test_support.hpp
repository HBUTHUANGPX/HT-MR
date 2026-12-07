#pragma once
// Test-only subprocess and JSON support. Checks remain active in release builds.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cctype>
#include <cstdlib>
#include <functional>
#include <limits>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
namespace htmr::emr::cli_test {
using Json = nlohmann::json;
inline void require(bool ok, const std::string& message) { if (!ok) throw std::runtime_error(message); }
inline std::string read(const std::filesystem::path& p) { std::ifstream f(p, std::ios::binary); require(bool(f), "cannot read " + p.string()); return {std::istreambuf_iterator<char>(f), {}}; }
inline void write(const std::filesystem::path& p, const std::string& s) { std::ofstream f(p, std::ios::binary); require(bool(f), "cannot write " + p.string()); f << s; require(bool(f), "write failed " + p.string()); }
// Python's json decoder accepts these IEEE literals; preserve them as numbers,
// including NaN==NaN tolerance policy in the dexterous comparator.
inline Json parse_json(const std::string& text) {
 std::string marker="__htmr_nonfinite__";while(text.find(marker)!=std::string::npos)marker+='_';
 std::string normalized;bool quoted=false,escaped=false;
 for(size_t i=0;i<text.size();) {char c=text[i];if(quoted){normalized+=c;++i;if(escaped)escaped=false;else if(c=='\\')escaped=true;else if(c=='"')quoted=false;continue;}if(c=='"'){quoted=true;normalized+=c;++i;continue;}
 bool replaced=false;for(const std::string token:{"-Infinity","Infinity","NaN"})if(text.compare(i,token.size(),token)==0){normalized+='"'+marker+token+'"';i+=token.size();replaced=true;break;}if(!replaced){normalized+=c;++i;}}
 auto result=Json::parse(normalized);std::function<void(Json&)> restore=[&](Json& j){if(j.is_array()||j.is_object()){for(auto& v:j)restore(v);}else if(j.is_string()){auto value=j.get<std::string>();if(value==marker+"NaN")j=std::numeric_limits<double>::quiet_NaN();else if(value==marker+"Infinity")j=std::numeric_limits<double>::infinity();else if(value==marker+"-Infinity")j=-std::numeric_limits<double>::infinity();}};restore(result);return result;
}
inline Json json(const std::filesystem::path& p) { return parse_json(read(p)); }
inline void write_json(const std::filesystem::path& p, const Json& j) { write(p, j.dump(2) + "\n"); }
struct Temp {
 std::filesystem::path path;
 explicit Temp(const std::string& prefix) { std::string s=(std::filesystem::temp_directory_path()/(prefix+"XXXXXX")).string(); std::vector<char> b(s.begin(),s.end()); b.push_back(0); auto p=mkdtemp(b.data()); require(p,"mkdtemp failed"); path=p; }
 ~Temp() { std::error_code e; std::filesystem::remove_all(path,e); }
};
struct Process { int code; std::string out, err; };
inline Process run(const std::vector<std::string>& args, const std::filesystem::path& cwd={}, const std::map<std::string,std::string>& env={}, int timeout=600) {
 require(!args.empty(),"empty command"); Temp tmp("htmr-cli-process-"); auto op=tmp.path/"stdout", ep=tmp.path/"stderr";
 int of=open(op.c_str(),O_WRONLY|O_CREAT|O_TRUNC,0600), ef=open(ep.c_str(),O_WRONLY|O_CREAT|O_TRUNC,0600);
 require(of>=0 && ef>=0,"capture files failed");
 std::vector<char*> av; for(const auto& a:args) av.push_back(const_cast<char*>(a.c_str())); av.push_back(nullptr);
 pid_t pid=fork(); require(pid>=0,"fork failed");
 if(pid==0) { setpgid(0,0); if(!cwd.empty() && chdir(cwd.c_str())) _exit(126); for(const auto& [k,v]:env) if(setenv(k.c_str(),v.c_str(),1)) _exit(126); if(dup2(of,STDOUT_FILENO)<0 || dup2(ef,STDERR_FILENO)<0) _exit(126); close(of);close(ef);execv(av[0],av.data());_exit(127); }
 close(of);close(ef); setpgid(pid,pid); int status=0; auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(timeout);
 for(;;) { auto r=waitpid(pid,&status,WNOHANG); if(r==pid)break; if(r<0 && errno!=EINTR)throw std::runtime_error("waitpid failed"); if(std::chrono::steady_clock::now()>deadline) {kill(-pid,SIGKILL);waitpid(pid,&status,0);throw std::runtime_error("CLI timed out: "+args.front()+"\n"+read(op)+read(ep));} std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
 return {WIFEXITED(status)?WEXITSTATUS(status):128+WTERMSIG(status),read(op),read(ep)};
}
inline size_t count(const std::string& s,const std::string& needle) { size_t n=0,p=0;while((p=s.find(needle,p))!=std::string::npos){++n;p+=needle.size();}return n; }
inline bool has(const std::string& s,const std::string& needle){return s.find(needle)!=std::string::npos;}
inline std::set<std::string> keys(const Json& j){require(j.is_object(),"expected JSON object");std::set<std::string> r;for(auto it=j.begin();it!=j.end();++it)r.insert(it.key());return r;}
inline std::vector<std::filesystem::path> files(const std::filesystem::path& dir,const std::string& extension) {std::vector<std::filesystem::path> r;for(const auto& e:std::filesystem::directory_iterator(dir))if(e.is_regular_file()&&e.path().extension()==extension)r.push_back(e.path());std::sort(r.begin(),r.end());return r;}
}
