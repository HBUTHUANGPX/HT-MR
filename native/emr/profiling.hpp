#pragma once
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
namespace htmr::emr::profiling {
struct Entry { double seconds=0; unsigned long long calls=0; };
struct State {
 const char* path=std::getenv("HTMR_EMR_PROFILE");
 std::mutex mutex;
 std::map<std::string,Entry> entries;
 ~State(){if(!path||!*path)return;std::ofstream out(path);out.precision(17);out<<"{\n";bool first=true;for(const auto&[key,v]:entries){if(!first)out<<",\n";first=false;out<<'"'<<key<<"\": {\"seconds\": "<<v.seconds<<", \"calls\": "<<v.calls<<'}';}out<<"\n}\n";}
};
inline State& state(){static State s;return s;}
struct Scope {
 using Clock=std::chrono::steady_clock;
 const char* name;bool enabled;Clock::time_point start;
 explicit Scope(const char*n):name(n),enabled(state().path&&*state().path){if(enabled)start=Clock::now();}
 ~Scope(){if(enabled){double elapsed=std::chrono::duration<double>(Clock::now()-start).count();auto&s=state();std::lock_guard<std::mutex>lock(s.mutex);auto&e=s.entries[name];e.seconds+=elapsed;++e.calls;}}
};
}
#define HTMR_PROFILE_JOIN_(a,b) a##b
#define HTMR_PROFILE_JOIN(a,b) HTMR_PROFILE_JOIN_(a,b)
#define HTMR_PROFILE_SCOPE(name) ::htmr::emr::profiling::Scope HTMR_PROFILE_JOIN(htmr_profile_,__LINE__)(name)
