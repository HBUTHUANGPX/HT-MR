#include "joint_limits.hpp"
#include <stdexcept>
#include <cmath>
using namespace htmr::emr;
int main(){Eigen::VectorXd q(2),lo(2),hi(2),vmin(2),vmax(2);q<<.9,-1.2;lo<<-1,-1;hi<<1,1;vmax<<2,2;vmin=-vmax;auto r=joint_limits(q,lo,hi,vmin,vmax,6,10,1e6);if(r.G.rows()!=4||r.G.cols()!=8||r.G(0,6)!=1||r.G(2,6)!=-1||std::abs(r.h[0]-1)>1e-14||std::abs(r.h[3]+2)>1e-14||r.penalty[0]!=1e6)throw std::runtime_error("joint limit row mismatch");
// Original NumPy construction concatenates positive base zeros with -I.
for(int row=0;row<4;++row)for(int col=0;col<8;++col)if(r.G(row,col)==0.){bool negative=row>=2&&col>=6;if(std::signbit(r.G(row,col))!=negative)throw std::runtime_error("joint limit signed-zero mismatch");}
}
