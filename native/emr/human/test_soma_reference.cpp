#include "soma.hpp"
#include <fstream>
#include <cstring>
#include <stdexcept>
int main(int argc,char**argv){if(argc<2||argc>4)return 2;std::string stem=argc>=3?argv[2]:"soma-random";auto root=std::filesystem::path(argv[1]);auto expected_root=argc==4?std::filesystem::path(argv[3]):root;auto m=htmr::emr::load_prepared_soma_npz(root/(stem+".npz"));std::ifstream f(expected_root/(stem+".bin"),std::ios::binary);for(size_t i=0;i<m.positions.size();++i){double actual[12];for(int j=0;j<3;++j)actual[j]=m.positions[i][j];for(int r=0;r<3;++r)for(int c=0;c<3;++c)actual[3+r*3+c]=m.rotations[i](r,c);double expected[12];f.read(reinterpret_cast<char*>(expected),sizeof(expected));if(!f||std::memcmp(expected,actual,sizeof(actual)))throw std::runtime_error("prepared SOMA fixture differs at joint "+std::to_string(i));}if(f.peek()!=EOF)throw std::runtime_error("unexpected oracle tail");}
