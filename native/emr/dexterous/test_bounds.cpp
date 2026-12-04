#include "bounds.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;Eigen::VectorXd lo(1),hi(1),q=Eigen::VectorXd::Zero(7);lo<<-1;hi<<1;q[6]=2;auto first=feasible_box(lo,hi,q,false,.1,.2);if(first.first[6]!=-1||first.second[6]!=1)throw std::runtime_error("first box");auto next=feasible_box(lo,hi,q,true,.1,.2);if(next.first[6]!=1.8||next.second[6]!=1.8||next.second[0]!=.1)throw std::runtime_error("clamped feasible box");auto[s,t]=dexterous_segment_params({0,0,0},{1,0,0},{.5,1,0},{.5,1,0});if(s!=.5||t!=0.)throw std::runtime_error("point segment");}
