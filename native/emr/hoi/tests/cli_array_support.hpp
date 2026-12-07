#pragma once
#include "cli_test_support.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include "umr/python_string.hpp"
#include <bit>
#include <limits>
namespace htmr::emr::cli_test {
using Arrays=std::map<std::string,umr::Array>;
inline Arrays arrays(const std::filesystem::path& path) { Arrays r;for(auto& [k,a]:umr::load_cache(path)){require(a.dtype.size()>1&&a.dtype[1]!='O',"pickle/object array forbidden: "+k);r.emplace(k,umr::contiguous_array(a));}return r; }
inline size_t size(const umr::Array& a){return a.nbytes/a.itemsize;}
inline char kind(const umr::Array& a){require(a.dtype.size()>1,"invalid dtype");return a.dtype[1];}
inline bool numeric(const umr::Array& a){return kind(a)=='f'||kind(a)=='i'||kind(a)=='u';}
inline double number(const umr::Array& a,size_t i) {
 require(i<size(a),"array index out of bounds");uint64_t u=0;require(a.itemsize<=8,"unsupported numeric dtype "+a.dtype);
 auto p=reinterpret_cast<const unsigned char*>(a.data)+i*a.itemsize; bool big=a.dtype[0]=='>';
 for(size_t j=0;j<a.itemsize;++j)u|=uint64_t(p[j])<<(8*(big?a.itemsize-1-j:j));
 switch(kind(a)) {
 case 'f': if(a.itemsize==8)return std::bit_cast<double>(u);if(a.itemsize==4)return std::bit_cast<float>(uint32_t(u));if(a.itemsize==2){int e=(u>>10)&31;double v=e==31?((u&1023)?std::numeric_limits<double>::quiet_NaN():std::numeric_limits<double>::infinity()):std::ldexp(double(e?1024+(u&1023):u&1023),e?e-25:-24);return (u&32768)?-v:v;}break;
 case 'i': if(a.itemsize<8&&(u&(uint64_t(1)<<(a.itemsize*8-1))))u|=(~uint64_t(0))<<(a.itemsize*8);return double(std::bit_cast<int64_t>(u));
 case 'u': case 'b':return double(u);
 } throw std::runtime_error("unsupported numeric dtype "+a.dtype);
}
inline bool finite(const umr::Array& a){for(size_t i=0;i<size(a);++i)if(!std::isfinite(number(a,i)))return false;return true;}
inline bool byte_equal(const umr::Array& a,const umr::Array& b){return a.nbytes==b.nbytes&&(a.nbytes==0||std::memcmp(a.data,b.data,a.nbytes)==0);}
inline bool value_equal(const umr::Array& a,const umr::Array& b){if(a.shape!=b.shape)return false;if(numeric(a)&&numeric(b)){for(size_t i=0;i<size(a);++i)if(number(a,i)!=number(b,i))return false;return true;}return umr::array_item_strings(a)==umr::array_item_strings(b);}
inline double maxdiff(const umr::Array& a,const umr::Array& b,size_t first=0,size_t last=0,size_t width=0){require(a.shape==b.shape,"array shape mismatch");if(!width){width=size(a);last=width;}double m=0;if(!width)return 0;for(size_t i=0;i<size(a);++i)if(i%width>=first&&i%width<last){double d=std::abs(number(a,i)-number(b,i));if(!std::isfinite(d))return std::numeric_limits<double>::infinity();m=std::max(m,d);};return m;}
inline double meandiff(const umr::Array& a,const umr::Array& b,size_t first,size_t last,size_t width){double sum=0;size_t n=0;for(size_t i=0;i<size(a);++i)if(i%width>=first&&i%width<last){sum+=std::abs(number(a,i)-number(b,i));++n;}return n?sum/n:0;}
inline constexpr double degrees=180.0/3.14159265358979323846;
inline double quaternion_error(const umr::Array& a,const umr::Array& b,size_t width,size_t first,bool normalize=true){double maximum=0;for(size_t i=0;i<size(a);i+=width){double x[4],y[4],nx=0,ny=0,dot=0;for(int j=0;j<4;++j){x[j]=number(a,i+first+j);y[j]=number(b,i+first+j);nx+=x[j]*x[j];ny+=y[j]*y[j];}require(!normalize||(nx>0&&ny>0),"zero quaternion");for(int j=0;j<4;++j){if(normalize){x[j]/=std::sqrt(nx);y[j]/=std::sqrt(ny);}dot+=x[j]*y[j];}double minus=0,plus=0;for(int j=0;j<4;++j){y[j]*=dot<0?-1:1;minus+=(x[j]-y[j])*(x[j]-y[j]);plus+=(x[j]+y[j])*(x[j]+y[j]);}double angle=normalize?4*std::atan2(std::sqrt(minus),std::sqrt(plus)):4*std::asin(std::clamp(std::sqrt(minus)/2,0.0,1.0));maximum=std::max(maximum,angle*degrees);}return maximum;}
}
