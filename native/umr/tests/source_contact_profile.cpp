#include "umr/source_contacts.hpp"
#include "umr/array.hpp"
#include <cstring>
#include <iostream>
#include <stdexcept>
template<class T>std::vector<T> read(const umr::Array&a){std::vector<T>v(a.nbytes/sizeof(T));std::memcpy(v.data(),a.data,a.nbytes);return v;}
template<class T>void exact(const std::vector<T>&a,const std::vector<T>&b,const char*name){if(a.size()!=b.size()||(!a.empty()&&std::memcmp(a.data(),b.data(),a.size()*sizeof(T))))throw std::runtime_error(name);}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;
#if defined(__x86_64__) && defined(__GNUC__) && !defined(__clang__)
 if(!(__builtin_cpu_supports("avx512f")&&__builtin_cpu_supports("avx512dq")&&__builtin_cpu_supports("avx512vl")&&__builtin_cpu_supports("avx512bw")&&__builtin_cpu_supports("avx512cd"))){std::cout<<"NumPy126 AVX512_SKX original fixture requires that CPU context\n";return 77;}
#else
 return 77;
#endif
 std::map<std::string,umr::Array>a;for(auto&[k,v]:umr::load_cache(argv[1]))a.emplace(k,v);
 auto points=read<umr::Float3>(a.at("points"));auto parts=read<int>(a.at("parts")),selected=read<int>(a.at("selected"));auto pairs=umr::non_adjacent_source_pairs(parts,selected);
 auto check=[&](const auto&result){auto m=umr::merge_source_contacts({result.first,result.second});exact(m.pairs,read<std::array<int,2>>(a.at("pairs")),"original pair IDs");exact(m.distances,read<float>(a.at("distances")),"original distances");exact(m.weights,read<float>(a.at("weights")),"original weights");};
 check(umr::source_self_contacts(points,parts,pairs,{}));umr::PreparedSourceContacts prepared(parts,pairs);check(prepared.evaluate(points,{}));
 std::cout<<"G1 frame1234 original float32 source-contact eager/prepared pair IDs, distances, weights bit exact\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
