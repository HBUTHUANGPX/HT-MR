#include "oracle_import.hpp"
int main(int argc,char** argv) try{return vis_test::import_oracle(argc,argv,"render");}catch(const std::exception& e){return vis_test::failure(e);}
