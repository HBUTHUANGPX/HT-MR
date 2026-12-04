#include "clusters.hpp"
#include <stdexcept>
int main(){auto c=htmr::emr::clusters_of({{0,0,0},{1,0,0},{2,0,0},{3,0,0},{0,1,0}},{2,2,2,2,1},2,3);if(c.links!=std::vector<int>({1,2,2})||c.members[0]!=std::vector<int>({4,4,4})||c.members[1]!=std::vector<int>({0,1,0})||c.members[2]!=std::vector<int>({2,3,2})||c.mask[1]!=std::vector<bool>({true,true,false})||c.centres[1].x()!=.5||c.radii[1]!=.5)throw std::runtime_error("cluster ordering/bisection/padding");}
