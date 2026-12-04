#include "htmr/emr/primitives.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cstring>
using namespace htmr::emr;
struct Comparison{size_t count=0,different=0;double maximum=0;void add(double a,double b){++count;different+=std::memcmp(&a,&b,sizeof(double))!=0;maximum=std::max(maximum,std::abs(a-b));}void report(const char* label){std::cout<<label<<": values="<<count<<", differing_bytes_values="<<different<<", max_abs="<<std::setprecision(17)<<maximum<<'\n';}};
int main(int argc,char** argv){if(argc!=2){std::cerr<<"fixture directory required\n";return 2;}std::ifstream rotations(std::string(argv[1])+"/rotations.txt");if(!rotations)return 2;Comparison c;
 Vec3 w;while(rotations>>w[0]>>w[1]>>w[2]){auto m=axis_angle_to_matrix(w);auto q=matrix_to_quaternion(m);auto a=matrix_to_axis_angle(m);double x;for(auto v:m){rotations>>x;c.add(v,x);}for(auto v:q){rotations>>x;c.add(v,x);}for(auto v:a){rotations>>x;c.add(v,x);}}
 std::ifstream segments(std::string(argv[1])+"/segments.txt");if(!segments)return 2;Rows values,expected;Mask active,breaks;double v;while(segments>>v){std::vector<double> row(4),want(4);row[0]=v;for(int j=1;j<4;++j)segments>>row[j];double a,b;segments>>a>>b;for(auto& x:want)segments>>x;values.push_back(row);expected.push_back(want);active.push_back(a!=0);breaks.push_back(b!=0);}
 Comparison s;auto smooth=segment_moving_average(values,active,9,breaks);for(size_t i=0;i<values.size();++i)for(int j=0;j<4;++j)s.add(smooth[i][j],expected[i][j]);c.report("rotations");s.report("segments");return (c.different||s.different)?1:0;}
