#include "/home/ubuntu/HPX_LOCO_2/HT-MR/native/emr/diffik/xla_gram.cpp"
extern "C" void gram(const double*a,double*b,long k,long n){htmr::emr::detail::xla_avx_gram(a,b,k,n);}
extern "C" void cache(long l1,long l2,long l3){HtmrXlaEigen::setCpuCacheSizes(l1,l2,l3);}
extern "C" void blocking(long k,long n,long*out){using namespace HtmrXlaEigen;out[0]=l1CacheSize();out[1]=l2CacheSize();out[2]=l3CacheSize();internal::TensorContractionBlocking<double,double,double,long> b(k,n,n);out[3]=b.kc();out[4]=b.mc();out[5]=b.nc();}
