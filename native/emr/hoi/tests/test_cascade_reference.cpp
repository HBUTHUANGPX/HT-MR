#include "umr/array.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("original and native NPZ required");
 auto original=umr::load_cache(argv[1]),native=umr::load_cache(argv[2]);size_t total=0,bad=0;
 for(const auto&[key,raw]:original){auto it=std::find_if(native.begin(),native.end(),[&](const auto&x){return x.first==key;});if(it==native.end())throw std::runtime_error("missing output "+key);auto a=umr::contiguous_array(raw),b=umr::contiguous_array(it->second);if(a.shape!=b.shape||a.dtype!=b.dtype||a.nbytes!=b.nbytes||a.itemsize!=8||a.dtype!="<f8")throw std::runtime_error("shape/dtype mismatch "+key);
 size_t n=a.nbytes/8,diff=0;double maximum=0;for(size_t i=0;i<n;++i){uint64_t x,y;std::memcpy(&x,a.data+8*i,8);std::memcpy(&y,b.data+8*i,8);diff+=x!=y;double u=std::bit_cast<double>(x),v=std::bit_cast<double>(y);if(!std::isfinite(u)||!std::isfinite(v))throw std::runtime_error("nonfinite "+key);maximum=std::max(maximum,std::abs(u-v));}total+=n;bad+=diff;std::cout<<key<<" values="<<n<<" mismatches="<<diff<<" max_abs="<<maximum<<'\n';
 }
 std::cout<<"total="<<total<<" mismatches="<<bad<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
