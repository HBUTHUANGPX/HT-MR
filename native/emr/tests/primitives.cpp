#include "htmr/emr/primitives.hpp"
#include <iostream>
#include <cstdlib>
using namespace htmr::emr;
void check(bool value,const char* message){if(!value){std::cerr<<message<<'\n';std::exit(1);}}
int main(){
 check(runs({false,true,true,false,true})==std::vector<std::pair<size_t,size_t>>{{1,3},{4,5}},"runs");
 auto [s,e]=run_bounds({true,true,true,false,true},{false,false,true,false,false});
 check(s==std::vector<long>{0,0,2,-1,4}&&e==std::vector<long>{2,2,3,-1,5},"break bounds");
 Rows linear{{0},{1},{2},{3},{4}};check(segment_moving_average(linear,{true,true,true,true,true},5)==linear,"symmetric ends preserve linear track");
 auto filled=fill_runs({{10},{999},{20},{999},{80}}, {true,false,true,false,true},{true,true,true,false,true});
 check(filled==Rows{{10},{15},{20},{0},{80}},"segment interpolation");
 bool failed=false;try{fill_runs({{0}},{false},{true});}catch(const std::invalid_argument&){failed=true;}check(failed,"unmeasured run rejected");
 check(round_even(0.5)==0&&round_even(1.5)==2&&round_even(-0.5)==0&&round_even(-1.5)==-2,"torch rounding");
 for(auto w:std::vector<Vec3>{{0,0,0},{1e-5,-2e-5,3e-5},{0.1,-0.5,0.3},{std::numbers::pi,0,0},{0,-std::numbers::pi,0}}){
 auto matrix=axis_angle_to_matrix(w);auto recovered=axis_angle_to_matrix(matrix_to_axis_angle(matrix));for(int i=0;i<9;++i)check(std::abs(matrix[i]-recovered[i])<1e-12,"rotation roundtrip");
 }
 auto near=axis_angle_nearest({0,0,-0.1},{0,0,6.1});check(std::abs(near[2]-(2*std::numbers::pi-0.1))<1e-14,"axis angle chart");
 std::cout<<"EMR primitive invariant tests passed; not full reference parity acceptance\n";
}
