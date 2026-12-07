#include "test_parity.hpp"
int main(int argc,char** argv) try {if(argc>1&&std::string(argv[1])=="behavior")return htmr::emr::vis_test::behavior(argc,argv);return htmr::emr::vis_test::parity(argc,argv,true);}catch(const std::exception& e){return htmr::emr::vis_test::failure(e);}
