#include "robot.hpp"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unistd.h>
using namespace htmr::emr;
namespace {
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
struct Files {
 std::filesystem::path dir;
 Files(){char p[]="/tmp/htmr-mimic-XXXXXX";auto* result=mkdtemp(p);if(!result)throw std::runtime_error("mkdtemp failed");dir=result;}
 ~Files(){std::filesystem::remove_all(dir);}
 std::string put(const std::string&name,const std::string&xml){auto p=dir/name;std::ofstream f(p);f<<xml;f.close();require(bool(f),"write fixture failed");return p.string();}
};
std::string joint(const std::string&name,const std::string&parent,const std::string&type,const std::string&axis,const std::string&mimic="",const std::string&limits="-2 2 4"){
 std::istringstream in(limits);double lo,hi,v;in>>lo>>hi>>v;
 return "<joint name='"+name+"' type='"+type+"'><parent link='"+parent+"'/><child link='"+name+"'/><origin xyz='0.25 -0.125 0.5'/><axis xyz='"+axis+"'/><limit lower='"+std::to_string(lo)+"' upper='"+std::to_string(hi)+"' velocity='"+std::to_string(v)+"' effort='10'/>"+mimic+"</joint>";
}
std::string model(bool mimic){
 std::string s="<robot name='mimic'>";
 for(auto n:{"root","a","b","m1","m2","zero","copy"})s+="<link name='"+std::string(n)+"'/>";
 s+=joint("m2","m1","revolute","1 0 0",mimic?"<mimic joint='m1' multiplier='0.5' offset='0.25'/>":"");
 s+=joint("zero","root","prismatic","0 1 0",mimic?"<mimic joint='m2' multiplier='0' offset='0.125'/>":"");
 s+=joint("a","root","revolute","0 0 1");
 s+=joint("b","root","prismatic","1 0 0");
 s+=joint("m1","a","revolute","0 1 0",mimic?"<mimic joint='a' multiplier='-2' offset='0.5'/>":"","-1 1 2");
 s+=joint("copy","root","revolute","0 0 1",mimic?"<mimic joint='a'/>":"");
 return s+"</robot>";
}
void reject(Files&files,std::string xml,std::vector<std::string> order,const std::string&message){
 try{RobotKinematics::from_urdf(files.put("invalid.urdf",xml),order);}catch(const std::invalid_argument&e){require(std::string(e.what()).find(message)!=std::string::npos,"wrong validation error");return;}
 throw std::runtime_error("invalid mimic input accepted: "+message);
}
}
int main(){try{
 Files files;
 auto reduced=RobotKinematics::from_urdf(files.put("mimic.urdf",model(true)),{"b","a"});
 // Expanded order: requested independent DOFs, then mimic joints in XML order.
 auto full=RobotKinematics::from_urdf(files.put("expanded.urdf",model(false)),{"b","a","m2","zero","m1","copy"});
 require(reduced.nq()==9&&reduced.nv()==8,"mimic must not allocate independent DOFs");
 require(reduced.lower_limits()[0]==-2&&reduced.upper_limits()[0]==2,"independent order changed");
 require(reduced.lower_limits()[1]==-.25&&reduced.upper_limits()[1]==.75&&reduced.velocity_limits()[1]==1,"coupled limits not intersected");
 const int source[]={0,1,1,1,1,1};const double multiplier[]={1,1,-1,0,-2,1};const double offset[]={0,0,.5,.125,.5,0};
 size_t values=0;
 for(int sample=0;sample<25;++sample){
  Eigen::VectorXd q(9);q<<.25,-.5,.75,1,0,0,0,-.2+sample*.01,-.1+sample*.02;
  if(sample%2)q.segment<4>(3)<<.9,.1,-.2,.3;
  Eigen::VectorXd expanded(13);expanded.head(7)=q.head(7);for(int j=0;j<6;++j)expanded[7+j]=multiplier[j]*q[7+source[j]]+offset[j];
  for(int context=0;context<3;++context){
   auto p=context==0?reduced.forward(q):context==1?reduced.forward_sanity(q):reduced.forward_with_root_quaternion(q,q.segment<4>(3));
   auto pf=context==0?full.forward(expanded):context==1?full.forward_sanity(expanded):full.forward_with_root_quaternion(expanded,expanded.segment<4>(3));
   for(auto link:{"root","a","b","m1","m2","zero","copy"}){
    require(std::memcmp(p.links.at(link).data(),pf.links.at(link).data(),16*sizeof(double))==0,"expanded FK differs");values+=16;
    for(Eigen::Vector3d local:{Eigen::Vector3d::Zero().eval(),Eigen::Vector3d(.25,-.125,.5)}){
     auto J=reduced.jacobian(p,link,local),Jf=full.jacobian(pf,link,local);Eigen::MatrixXd expected(6,8);expected.leftCols(6)=Jf.leftCols(6);
     for(int row=0;row<6;++row)for(int col=0;col<2;++col){double sum=0;for(int j=0;j<6;++j)sum=std::fma(Jf(row,6+j),source[j]==col?multiplier[j]:0.,sum);expected(row,6+col)=sum;}
     require(std::memcmp(J.data(),expected.data(),J.size()*sizeof(double))==0,"expanded Jacobian reduction differs");values+=J.size();
    }
   }
  }
  // Independent calculus check; this does not derive expected columns from
  // the implementation's affine reduction or its expanded Jacobian.
  auto p=reduced.forward(q);auto J=reduced.jacobian(p,"m2",Eigen::Vector3d(.1,-.2,.3));
  for(int col=0;col<2;++col){
   constexpr double h=1e-6;auto qp=q,qm=q;qp[7+col]+=h;qm[7+col]-=h;
   auto pp=reduced.forward(qp),pm=reduced.forward(qm);
   Eigen::Vector3d derivative=(reduced.point_position(pp,"m2",Eigen::Vector3d(.1,-.2,.3))-reduced.point_position(pm,"m2",Eigen::Vector3d(.1,-.2,.3)))/(2*h);
   require((derivative-J.block<3,1>(0,6+col)).norm()<1e-9,"finite-difference position derivative failed");
   Eigen::Matrix3d angular=((pp.links.at("m2").topLeftCorner<3,3>()-pm.links.at("m2").topLeftCorner<3,3>())/(2*h))*p.links.at("m2").topLeftCorner<3,3>().transpose();
   require((Eigen::Vector3d(angular(2,1),angular(0,2),angular(1,0))-J.block<3,1>(3,6+col)).norm()<1e-9,"finite-difference angular derivative failed");
  }
 }
 auto replace=[](std::string s,const std::string&a,const std::string&b){auto n=s.find(a);require(n!=std::string::npos,"test substitution failed");s.replace(n,a.size(),b);return s;};
 reject(files,replace(model(true),"joint='a' multiplier='-2'","joint='m2' multiplier='-2'"),{"b","a"},"cycle");
 reject(files,replace(model(true),"joint='a' multiplier='-2'","joint='missing' multiplier='-2'"),{"b","a"},"missing mimic");
 reject(files,model(true),{"b","a","m1"},"ordering");
 reject(files,model(true),{"a"},"ordering");
 reject(files,replace(model(true),"joint='m2' multiplier='0'","joint='zero' multiplier='0'"),{"b","a"},"cycle");
 reject(files,replace(model(true),"name='a' type='revolute'","name='a' type='fixed'"),{"b"},"fixed mimic source");
 reject(files,replace(model(true),"offset='0.125'","offset='3'"),{"b","a"},"constant mimic");
 reject(files,replace(model(true),"offset='0.5'","offset='20'"),{"b","a"},"infeasible mimic");
 std::cout<<"mimic: 25 configurations, 3 FK contexts, "<<values<<" exact values; chain/default/negative/zero/limits/errors passed\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
