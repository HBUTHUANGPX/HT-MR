#pragma once
// Test-only subprocess, immutable-reference, and RGB helpers. Never invokes Python.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/wait.h>
#include <unistd.h>
namespace htmr::emr::vis_test {
using J = nlohmann::json;
inline void check(bool b, const std::string& s) { if (!b) throw std::runtime_error(s); }
inline std::string bytes(const std::filesystem::path& p) { std::ifstream f(p,std::ios::binary); check(bool(f),"read "+p.string()); return {std::istreambuf_iterator<char>(f),{}}; }
inline J json(const std::filesystem::path& p) { return J::parse(bytes(p)); }
inline void write(const std::filesystem::path& p,const std::string& s) { std::filesystem::create_directories(p.parent_path()); std::ofstream f(p,std::ios::binary); f.write(s.data(),s.size()); check(bool(f),"write "+p.string()); }
inline void write_json(const std::filesystem::path& p,const J& j) { write(p,j.dump(2)+"\n"); }
struct Temp { std::filesystem::path path; Temp() { std::string s=(std::filesystem::temp_directory_path()/"htmr-vis-XXXXXX").string(); std::vector<char> b(s.begin(),s.end()); b.push_back(0); auto p=mkdtemp(b.data()); check(p,"mkdtemp"); path=p; } ~Temp(){std::error_code e;std::filesystem::remove_all(path,e);} };
struct Result { int code; std::string out,err; };
inline auto deadline=std::chrono::steady_clock::time_point::max();
inline Result run(const std::vector<std::string>& args,const J& env=J::object(),const std::filesystem::path& cwd={},int seconds=60) {
 check(!args.empty(),"empty command"); Temp tmp;
 int out=open((tmp.path/"out").c_str(),O_CREAT|O_TRUNC|O_WRONLY,0600),err=open((tmp.path/"err").c_str(),O_CREAT|O_TRUNC|O_WRONLY,0600);
 check(out>=0&&err>=0,"capture files");
 pid_t pid=fork(); check(pid>=0,"fork");
 if(pid==0){setpgid(0,0);dup2(out,1);dup2(err,2);close(out);close(err);unsetenv("HTMR_VIS_RAW_CAPTURE");for(auto it=env.begin();it!=env.end();++it)setenv(it.key().c_str(),it.value().get<std::string>().c_str(),1);if(!cwd.empty()&&chdir(cwd.c_str()))_exit(126);std::vector<char*> av;for(auto& a:args)av.push_back(const_cast<char*>(a.c_str()));av.push_back(nullptr);execvp(av[0],av.data());_exit(127);}
 close(out);close(err);setpgid(pid,pid); int status=0; auto end=std::min(deadline,std::chrono::steady_clock::now()+std::chrono::seconds(seconds));
 for(;;){auto r=waitpid(pid,&status,WNOHANG);if(r==pid)break;if(r<0&&errno!=EINTR)throw std::runtime_error("waitpid");if(std::chrono::steady_clock::now()>=end){kill(-pid,SIGKILL);while(waitpid(pid,&status,0)<0&&errno==EINTR){}throw std::runtime_error("timeout: "+args[0]);}std::this_thread::sleep_for(std::chrono::milliseconds(10));}
 return {WIFEXITED(status)?WEXITSTATUS(status):128+WTERMSIG(status),bytes(tmp.path/"out"),bytes(tmp.path/"err")};
}
inline Result success(const std::vector<std::string>& a,const J& e=J::object(),const std::filesystem::path& c={},int t=60){auto r=run(a,e,c,t);check(r.code==0,"command failed: "+a[0]+"\n"+r.out+"\n"+r.err);return r;}
inline std::string sha(const std::filesystem::path& p){auto s=success({"sha256sum","--",p.string()}).out;check(s.size()>=64,"sha256sum output");return s.substr(0,64);}
inline J hashes(const std::filesystem::path& root,bool ignore_pyc=false){check(std::filesystem::is_directory(root),"missing directory "+root.string());J j=J::object();for(auto& e:std::filesystem::recursive_directory_iterator(root)){auto p=e.path();auto rel=std::filesystem::relative(p,root).generic_string();if(e.is_regular_file()&&rel.find("__pycache__/")==std::string::npos&&(!ignore_pyc||p.extension()!=".pyc"))j[rel]=sha(p);}return j;}
struct Lock{int fd;explicit Lock(const std::filesystem::path& p){fd=open(p.c_str(),O_CREAT|O_RDWR,0600);check(fd>=0,"lock open");if(flock(fd,LOCK_EX|LOCK_NB)){close(fd);throw std::runtime_error("reference workspace busy");}}~Lock(){flock(fd,LOCK_UN);close(fd);}};
inline void frozen(const std::filesystem::path& b,bool batch_b){J actual=J::object();for(auto s:{"inputs","fixtures","python","python-raw"})for(auto it=hashes(b/s,!batch_b);auto& item:it.items())actual[std::string(s)+"/"+item.key()]=item.value();for(auto s:{"environment.json","cases.json","capture_raw.py"})actual[s]=sha(b/s);if(batch_b)for(auto s:{"fixture-provenance.json","fixture-hashes.json"})actual[s]=sha(b/s);check(json(b/"frozen-python-manifest.json").at("files")==actual,"frozen reference inventory changed");}
struct RGB {std::vector<size_t> shape;std::string data;};
inline size_t count(const std::vector<size_t>& s){size_t n=1;for(auto v:s){check(v&&n<=SIZE_MAX/v,"invalid array shape");n*=v;}return n;}
inline RGB npy(const std::filesystem::path& p){auto s=bytes(p);check(s.size()>10&&s.substr(0,6)==std::string("\x93NUMPY",6),"NPY magic");size_t h=static_cast<unsigned char>(s[8])+(static_cast<unsigned char>(s[9])<<8),offset=10;if(s[6]>=2){check(s.size()>=12,"NPY header");h|=size_t(static_cast<unsigned char>(s[10]))<<16;h|=size_t(static_cast<unsigned char>(s[11]))<<24;offset=12;}check(offset+h<=s.size(),"NPY truncated");auto header=s.substr(offset,h);check(header.find("'|u1'")!=std::string::npos&&header.find("False")!=std::string::npos,"NPY requires C-order uint8");std::smatch m;check(std::regex_search(header,m,std::regex("'shape': *\\(([^)]*)\\)")),"NPY shape");RGB a;std::string dims=m[1];std::regex re("[0-9]+");for(auto i=std::sregex_iterator(dims.begin(),dims.end(),re);i!=std::sregex_iterator();++i)a.shape.push_back(std::stoull(i->str()));a.data=s.substr(offset+h);check((a.shape.size()==3||a.shape.size()==4)&&a.shape.back()==3&&count(a.shape)==a.data.size(),"NPY RGB shape/payload");return a;}
inline std::string ffmpeg(){const char* p=getenv("IMAGEIO_FFMPEG_EXE");return p?p:"ffmpeg";}
inline J probe(const std::filesystem::path& p){auto r=success({"ffprobe","-v","error","-count_frames","-select_streams","v:0","-show_streams","-of","json",p.string()});return J::parse(r.out).at("streams").at(0);}
inline RGB decode(const std::filesystem::path& p,bool single=false){auto info=probe(p);size_t w=info.at("width"),h=info.at("height");auto r=success({ffmpeg(),"-v","error","-i",p.string(),"-vsync","0","-threads","1","-f","rawvideo","-pix_fmt","rgb24","-"});size_t stride=w*h*3;check(stride&&r.out.size()%stride==0,"decoded RGB size");size_t n=r.out.size()/stride;check(n>0,"empty decode");if(info.contains("nb_read_frames"))check(n==std::stoull(info.at("nb_read_frames").get<std::string>()),"decoded frame count");check(!single||n==1,"single image count");return {single?std::vector<size_t>{h,w,3}:std::vector<size_t>{n,h,w,3},std::move(r.out)};}
inline double fps(const J& j){auto s=j.at("avg_frame_rate").get<std::string>();auto k=s.find('/');return std::stod(s)/(k==std::string::npos?1:std::stod(s.substr(k+1)));}
inline RGB ppm(const std::filesystem::path& p){std::ifstream f(p,std::ios::binary);std::string magic;size_t w,h;int max;f>>magic>>w>>h>>max;check(bool(f)&&magic=="P6"&&max==255&&w&&h,"RGB PPM header");f.get();std::string data{std::istreambuf_iterator<char>(f),{}};check(data.size()==w*h*3,"PPM payload");return {{h,w,3},std::move(data)};}
inline std::vector<RGB> captures(const std::filesystem::path& p,size_t min,bool exact){std::map<size_t,std::filesystem::path> paths;for(auto& e:std::filesystem::directory_iterator(p)){auto n=e.path().filename().string();if(n.starts_with("frame-")&&e.path().extension()==".ppm"){std::smatch m;check(std::regex_match(n,m,std::regex("frame-([0-9]+)\\.ppm")),"capture filename");check(paths.emplace(std::stoull(m[1]),e.path()).second,"duplicate capture index");}}check(exact?paths.size()==min:paths.size()>=min,"capture count");std::vector<RGB> a;for(auto& [i,f]:paths){check(i==a.size(),"noncontiguous captures");a.push_back(ppm(f));}return a;}
inline RGB stack(const std::vector<RGB>& a,size_t first,size_t n){check(n&&first+n<=a.size(),"stack range");RGB r;r.shape={n};r.shape.insert(r.shape.end(),a[first].shape.begin(),a[first].shape.end());for(size_t i=first;i<first+n;++i){check(a[i].shape==a[first].shape,"capture shape");r.data+=a[i].data;}return r;}
inline J pixels(const RGB& a,const RGB& b,double budget=-1,size_t title=0){check(a.shape==b.shape&&a.data.size()==b.data.size()&&!a.data.empty(),"RGB shape/dtype mismatch");size_t frames=a.shape.size()==4?a.shape[0]:1,stride=a.data.size()/frames;double total=0;size_t equal=0;int worst=0;J per=J::array();for(size_t f=0;f<frames;++f){double sum=0;for(size_t i=0;i<stride;++i){int d=std::abs(int(static_cast<unsigned char>(a.data[f*stride+i]))-int(static_cast<unsigned char>(b.data[f*stride+i])));sum+=d;equal+=d==0;worst=std::max(worst,d);if(title&&i<title*a.shape[a.shape.size()-2]*3)check(d==0,"title RGB mismatch");}double mae=sum/stride;per.push_back(mae);check(budget<0||mae<=budget,"per-frame MAE "+std::to_string(mae)+" exceeds "+std::to_string(budget));total+=sum;}return {{"shape",a.shape},{"scalar_count",a.data.size()},{"mae",total/a.data.size()},{"max_abs_error",worst},{"exact_scalar_ratio",double(equal)/a.data.size()},{"per_frame_mae",per}};}
inline std::vector<std::string> strings(const J& j){return j.get<std::vector<std::string>>();}
inline std::string option(const std::vector<std::string>& a,const std::string& k,const std::string& def=""){auto i=std::find(a.begin(),a.end(),k);if(i==a.end())return def;check(i+1!=a.end(),"missing "+k);return *(i+1);}
inline void replace(std::vector<std::string>& a,const std::string& k,const std::string& value){auto i=std::find(a.begin(),a.end(),k);check(i!=a.end()&&i+1!=a.end(),"missing "+k);*(i+1)=value;}
inline int failure(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
