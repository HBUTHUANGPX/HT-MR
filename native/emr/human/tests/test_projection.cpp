#include "poses.hpp"
#include <fstream>
#include <cstring>
#include <iostream>
int main(int argc,char**argv){
 if(argc!=2)return 2;
 std::ifstream f(argv[1],std::ios::binary);size_t count=0,different=0;
 double row[13];
 try{
 while(f.read(reinterpret_cast<char*>(row),sizeof(row))){
  Eigen::Matrix3d r;for(int i=0;i<3;++i)for(int j=0;j<3;++j)r(i,j)=row[i*3+j];
  auto q=htmr::emr::scipy_orthogonal_quaternion(r);
  for(int i=0;i<4;++i)different+=std::memcmp(&q[i],row+9+i,sizeof(double))!=0;
  ++count;
 }
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
 std::cout<<count<<" matrices, "<<different<<" unequal quaternion values\n";
 return count==202&&different==0&&f.eof()&&f.gcount()==0?0:1;
}
