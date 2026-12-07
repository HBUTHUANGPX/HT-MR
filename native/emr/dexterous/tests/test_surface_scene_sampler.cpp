#include "surface_grid.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
using namespace htmr::emr;
struct Reader {std::ifstream f;explicit Reader(const char*p):f(p,std::ios::binary){}template<class T>T get(){T v;f.read(reinterpret_cast<char*>(&v),sizeof v);if(!f)throw std::runtime_error("truncated scene fixture");return v;}};
int main(int argc,char**argv){try{if(argc<2||argc>3)throw std::runtime_error("usage: scene sampler reference");Reader r(argv[1]);char magic[8];r.f.read(magic,8);if(std::string(magic,8)!="HTSC0001")throw std::runtime_error("scene magic");auto cases=r.get<uint32_t>();surface_test::NumericEvidence evidence;
for(unsigned c=0;c<cases;++c){HandSurfaceScene scene;scene.frames=1;auto bodies=r.get<uint32_t>();for(unsigned b=0;b<bodies;++b){HandSurfaceGrid g;for(int k=0;k<3;++k)g.shape[k]=r.get<int32_t>();for(int k=0;k<3;++k)g.origin[k]=r.get<double>();g.spacing=r.get<double>();g.values.resize(g.shape.prod());for(auto&v:g.values)v=r.get<float>();Eigen::Matrix4d P;for(int i=0;i<4;++i)for(int j=0;j<4;++j)P(i,j)=r.get<double>();scene.grids.push_back(g);scene.poses.push_back({P});}
auto n=r.get<uint32_t>();HandPoints points(n);for(auto&p:points)for(int k=0;k<3;++k)p[k]=r.get<double>();std::vector<double>d(n);for(auto&v:d)v=r.get<double>();HandPoints gradients(n);for(auto&p:gradients)for(int k=0;k<3;++k)p[k]=r.get<double>();
auto samples=sample_hand_surface_scene_mm(scene,0,points,argc==2);for(size_t i=0;i<n;++i){auto a=samples[i];evidence.add("scene-distance-"+std::to_string(c),a.distance,d[i]);for(int k=0;k<3;++k)evidence.add("scene-gradient-"+std::to_string(c),a.gradient[k],gradients[i][k]);}}
evidence.print();return evidence.mismatches()?1:0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
