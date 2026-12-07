#include "clusters.hpp"
#include <iostream>
#include <iomanip>
int main(){try{int n,size,pad;std::cin>>n>>size>>pad;std::vector<Eigen::Vector3d>p(n);std::vector<int>link(n);for(int i=0;i<n;++i)std::cin>>link[i]>>p[i][0]>>p[i][1]>>p[i][2];if(!std::cin)throw std::runtime_error("incomplete input");auto c=htmr::emr::clusters_of(p,link,size,pad);std::cout<<std::setprecision(17);for(size_t i=0;i<c.links.size();++i){std::cout<<c.links[i]<<' ';for(auto v:c.members[i])std::cout<<v<<' ';for(auto v:c.mask[i])std::cout<<v<<' ';for(auto v:c.centres[i])std::cout<<v<<' ';std::cout<<c.radii[i]<<'\n';}}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
