#include "joint_limits.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){Eigen::VectorXd q(2),lo(2),hi(2),vmin(2),vmax(2);q<<.9,-1.2;lo<<-1,-1;hi<<1,1;vmax<<2,2;vmin=-vmax;auto r=joint_limits(q,lo,hi,vmin,vmax,6,10,1e6);if(r.G.rows()!=4||r.G.cols()!=8||r.G(0,6)!=1||r.G(2,6)!=-1||std::abs(r.h[0]-1)>1e-14||std::abs(r.h[3]+2)>1e-14||r.penalty[0]!=1e6)throw std::runtime_error("joint limit row mismatch");}
