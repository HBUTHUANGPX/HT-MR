#include "surface_rows.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
using namespace htmr::emr;
struct Reader {std::ifstream f;explicit Reader(const char*p):f(p,std::ios::binary){}template<class T>T get(){T v;f.read(reinterpret_cast<char*>(&v),sizeof v);if(!f)throw std::runtime_error("truncated rows fixture");return v;}Eigen::MatrixXd mat(int r,int c){Eigen::MatrixXd a(r,c);for(int i=0;i<r;++i)for(int j=0;j<c;++j)a(i,j)=get<double>();return a;}};
int main(int argc,char**argv){try{if(argc!=2)throw std::runtime_error("usage: rows reference");Reader r(argv[1]);char magic[8];r.f.read(magic,8);if(std::string(magic,8)!="HTSR0001")throw std::runtime_error("rows magic");auto cases=r.get<uint32_t>();surface_test::NumericEvidence evidence;
for(unsigned c=0;c<cases;++c){int count=r.get<uint32_t>(),n=r.get<uint32_t>();auto jv=r.mat(count*3,n),jw=r.mat(count*3,n),d=r.mat(count,3),g=r.mat(count,3),w=r.mat(count,1),expected=r.mat(count*3,n),rows=r.mat(count,n);
for(int i=0;i<count;++i){auto actual=surface_detail::point_jacobian(jv.middleRows(3*i,3),jw.middleRows(3*i,3),d.row(i));auto row=surface_detail::weighted_surface_row(g.row(i),actual,w(i,0));for(int k=0;k<n;++k){for(int a=0;a<3;++a)evidence.add("point-jacobian",actual(a,k),expected(i*3+a,k));evidence.add("weighted-row",row[k],rows(i,k));}}}
evidence.print();return evidence.mismatches()?1:0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
