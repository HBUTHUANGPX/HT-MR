#include "htmr/emr/preprocess.hpp"
#include <stdexcept>
#include <cmath>
using namespace htmr::emr;
void check(bool x){if(!x)throw std::runtime_error("EMR preprocessing mismatch");}
int main(){check(contact_intervals({true,true,false,true},2)==std::vector<std::pair<std::size_t,std::size_t>>{{0,2}});check(farthest_points({{0,0,0},{1,0,0},{-1,0,0}},2)==std::vector<std::size_t>{0,1});check(chain_length({{0,0,0},{3,4,0}})==5.);auto w=contact_weights({{true},{true},{true},{false},{false}},3,1,1);check(std::abs(w[0][0]-.5)<1e-15&&w[1][0]==1.&&std::abs(w[3][0]-.5)<1e-15&&w[4][0]==0.);}
