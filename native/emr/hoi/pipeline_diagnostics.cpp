#include "pipeline_diagnostics.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace htmr::emr::hoi {
umr::Value hoi_body_diagnostics(const BodyStageDiagnostics&d,int floor_rows){
 using V=umr::Value;V out=V::object();
 auto time=[&](const char*k,const std::optional<double>&v){if(v)out.set(std::string("body_")+k,V::floating(*v));};
 time("pass1_s",d.pass1_s);time("select_s",d.select_s);time("pass2_s",d.pass2_s);time("smooth_s",d.smooth_s);time("track_s",d.track_s);
 if(d.init_iters)out.set("body_init_iters",V::floating(*d.init_iters));
 if(d.init_iters_pass2)out.set("body_init_iters_pass2",V::floating(*d.init_iters_pass2));
 out.set("body_floor_gap_m",std::isfinite(d.floor_gap)?V::floating(d.floor_gap):V{});
 out.set("body_floor_rows",V::string(d.full_floor_rows||floor_rows<=0?"all":"lowest "+std::to_string(floor_rows)));
 out.set("body_sc_link_pairs_broad",V::integer(std::to_string(d.broad_pairs)));
 out.set("body_sc_link_pairs",V::integer(std::to_string(d.selected_pairs)));
 if(d.floor_rows_resolve_s>0)out.set("body_floor_rows_resolve_s",V::floating(d.floor_rows_resolve_s));
 if(!d.costs.empty()){auto c=d.costs;std::sort(c.begin(),c.end());size_t n=c.size();out.set("body_cost_median",V::floating(n%2?c[n/2]:(c[n/2-1]+c[n/2])/2.));}
 return out;
}
void update_hoi_head_resolve_diagnostics(BodyStageDiagnostics&out,const BodyStageDiagnostics&next,bool moved_targets){
 // Original resolve() exposes pair selection, but not pass2 timing/iters.
 // Original second_pass() exposes pass2 fields, but not pair selection.
 if(moved_targets)out.selected_pairs=next.selected_pairs;
 else {
  if(next.pass2_s)out.pass2_s=next.pass2_s;
  if(next.init_iters_pass2)out.init_iters_pass2=next.init_iters_pass2;
 }
 out.full_floor_rows=next.full_floor_rows;
 out.floor_gap=(!moved_targets&&!next.pass2_s)?std::numeric_limits<double>::infinity():next.floor_gap;
 if(!moved_targets&&next.floor_rows_resolve_s>0)out.floor_rows_resolve_s=next.floor_rows_resolve_s;
}
}
