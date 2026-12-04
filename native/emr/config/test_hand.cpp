#include "hand_config.hpp"
#include <iostream>
#include <stdexcept>
int main(int argc,char**argv){try{if(argc!=2)throw std::runtime_error("config root required");auto c=htmr::emr::load_hand_config("sharpa_wave",argv[1]);if(c.find("fingers")->entries.size()!=5)throw std::runtime_error("fingers");auto links=htmr::emr::semantic_links(c);if(links.empty())throw std::runtime_error("semantic links");auto fallback=htmr::emr::pad_links_of(c,"missing");if(fallback.items[0].text!="missing")throw std::runtime_error("pad fallback");std::cout<<c.json()<<'\n';}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
