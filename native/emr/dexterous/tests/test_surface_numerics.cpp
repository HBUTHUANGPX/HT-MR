#include "surface_numerics.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
#include "emr/diffik/xla_gram.hpp"
#include "surface_vector_dot.hpp"
#include "surface_linear.hpp"
using namespace htmr::emr;
struct Reader{std::ifstream f;Reader(const char*p):f(p,std::ios::binary){}template<class T>T get(){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated linear reference");return v;}Eigen::MatrixXd mat(int r,int c){Eigen::MatrixXd a(r,c);for(int i=0;i<r;++i)for(int j=0;j<c;++j)a(i,j)=get<double>();return a;}};
int main(int argc,char**argv){try{if(argc<2||argc>3)throw std::runtime_error("usage: test-surface-numerics linear-original.bin");Reader r(argv[1]);char magic[8];r.f.read(magic,8);if(std::string(magic,8)!="HTSL0001")throw std::runtime_error("linear magic");int cases=r.get<uint32_t>();surface_test::NumericEvidence evidence;
for(int c=0;c<cases;++c){int rows=r.get<uint32_t>(),n=r.get<uint32_t>();std::string label=std::to_string(rows)+"x"+std::to_string(n);auto J=r.mat(rows,n),residual=r.mat(rows,1),H=r.mat(n,n),g=r.mat(n,1),expected=r.mat(n,1);auto gram=surface_detail::batched_gram(J);auto batched_gradient=surface_detail::batched_transposed_gemv(J,residual.col(0));
 for(int i=0;i<n;++i){for(int j=0;j<n;++j)evidence.add("gram-"+label,gram(i,j),H(i,j));
 double gradient=surface_detail::original_transposed_vector_dot
 (rows,n,[&](int k){return J(k,i);},[&](int k){return residual(k,0);});if(argc==3)gradient=batched_gradient[i];evidence.add("gradient-"+label,gradient,g(i,0));}
 auto actual=surface_detail::lapack_solve(H,-g.col(0));for(int i=0;i<n;++i)evidence.add("solve-original-Hg",actual[i],expected(i,0));}
evidence.print();return evidence.mismatches()?1:0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
