#include "trajectory_filter.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::dexterous;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("fixture required");std::ifstream in(argv[1]);std::string magic;int count;in>>magic>>count;if(!in||magic!="HTSGR001"||count!=102)throw std::runtime_error("fixture header");size_t values=0;
 for(int c=0;c<count;++c){int kind,t,n,w,o,m;double cv;in>>kind>>t>>n>>w>>o>>m>>cv;Eigen::MatrixXd x(t,n),y(t,n);for(int i=0;i<t;++i)for(int j=0;j<n;++j)in>>x(i,j);for(int i=0;i<t;++i)for(int j=0;j<n;++j)in>>y(i,j);if(!in)throw std::runtime_error("truncated fixture");auto a=kind?savgol_trajectory(x,w,o,static_cast<SavgolMode>(m)):savgol_filter(x,w,o,static_cast<SavgolMode>(m),cv);for(int i=0;i<t;++i)for(int j=0;j<n;++j){++values;if(std::memcmp(&a(i,j),&y(i,j),8))throw std::runtime_error("mismatch case "+std::to_string(c)+" row "+std::to_string(i)+" col "+std::to_string(j));}}
 Eigen::MatrixXd q=Eigen::MatrixXd::Zero(4,8);MovingFrame frame;frame.rotation.resize(3,9);frame.translation.resize(4,3);bool rejected=false;try{(void)savgol_trajectory(q,3,1,SavgolMode::Interp,&frame);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("invalid rotation frame accepted");frame.rotation.resize(4,9);frame.translation.resize(3,3);rejected=false;try{(void)savgol_trajectory(q,3,1,SavgolMode::Interp,&frame);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("invalid translation frame accepted");
 in>>std::ws;if(in.peek()!=EOF)throw std::runtime_error("trailing fixture");std::cout<<count<<" cases; "<<values<<" bitwise values; 2 invalid-frame checks passed\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
