#include "surface_grid.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
using namespace htmr::emr;
struct Reader {
 std::ifstream f;explicit Reader(const char*p):f(p,std::ios::binary){}
 template<class T>T get(){T v;f.read(reinterpret_cast<char*>(&v),sizeof v);if(!f)throw std::runtime_error("truncated scaled sampler fixture");return v;}
};
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: scaled sampler reference");Reader r(argv[1]);char magic[8];r.f.read(magic,8);if(std::string(magic,8)!="HTSS0001")throw std::runtime_error("scaled sampler magic");
 HandSurfaceGrid grid;for(int k=0;k<3;++k)grid.shape[k]=r.get<int32_t>();for(int k=0;k<3;++k)grid.origin[k]=r.get<double>();grid.spacing=r.get<double>();grid.values.resize(grid.shape.prod());for(auto&v:grid.values)v=r.get<float>();
 auto n=r.get<uint32_t>();HandPoints points(n);for(auto&p:points)for(int k=0;k<3;++k)p[k]=r.get<double>();std::vector<double>d(n);for(auto&v:d)v=r.get<double>();HandPoints gradients(n);for(auto&p:gradients)for(int k=0;k<3;++k)p[k]=r.get<double>();
 surface_test::NumericEvidence evidence;
 for(size_t i=0;i<n;++i){auto a=sample_hand_surface_grid_mm(grid,points[i]);evidence.add("scaled-distance",a.distance,d[i]);for(int k=0;k<3;++k)evidence.add("scaled-gradient",a.gradient[k],gradients[i][k]);}
 evidence.print();return evidence.mismatches()?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
