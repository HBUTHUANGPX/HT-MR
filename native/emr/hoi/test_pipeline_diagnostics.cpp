#include "pipeline_diagnostics.hpp"
#include <iostream>
#include <cmath>
#include <stdexcept>
using namespace htmr::emr::hoi;
int main(){try{
 BodyStageDiagnostics d;d.pass1_s=1.;d.select_s=2.;d.init_iters=99;d.costs={5.,1.,4.,2.};d.broad_pairs=29;
 auto v=hoi_body_diagnostics(d,16);
 if(v.find("body_floor_gap_m")->kind!=umr::Value::Kind::Null||v.find("body_cost_median")->real!=3||v.find("body_floor_rows")->text!="lowest 16"||v.find("body_init_iters")->real!=99||v.find("body_track_s"))throw std::runtime_error("initial mapping");
 BodyStageDiagnostics pass;pass.pass2_s=3.;pass.init_iters_pass2=0;pass.costs={900};pass.init_iters=77;pass.broad_pairs=88;pass.selected_pairs=4;pass.full_floor_rows=true;pass.floor_gap=.02;
 update_hoi_head_resolve_diagnostics(d,pass,false);v=hoi_body_diagnostics(d,16);
 if(v.find("body_init_iters")->real!=99||v.find("body_cost_median")->real!=3||v.find("body_sc_link_pairs_broad")->text!="29"||v.find("body_init_iters_pass2")->real!=0||v.find("body_sc_link_pairs")->text!="0"||v.find("body_floor_rows")->text!="all")throw std::runtime_error("head selective merge");
 pass.pass2_s=999.;pass.init_iters_pass2=999;pass.floor_rows_resolve_s=999.;
 update_hoi_head_resolve_diagnostics(d,pass,true);
 if(d.pass2_s!=3.||d.init_iters_pass2!=0||d.selected_pairs!=4||d.floor_rows_resolve_s!=0)throw std::runtime_error("resolve must not replace absent original keys");
 BodyStageDiagnostics skipped;skipped.floor_gap=.1;
 update_hoi_head_resolve_diagnostics(d,skipped,false);
 if(d.selected_pairs!=4||std::isfinite(d.floor_gap)||d.pass2_s!=3.)throw std::runtime_error("skipped second pass original null gap");
 d.smooth_s=4.;d.track_s=5.;d.floor_rows_resolve_s=6.;v=hoi_body_diagnostics(d,16);if(v.find("body_smooth_s")->real!=4||v.find("body_track_s")->real!=5||v.find("body_floor_rows_resolve_s")->real!=6)throw std::runtime_error("stage mapping");
 std::cout<<"original BodyStage key types, phase absence, selective head merge passed\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
