#pragma once
#include "runner.hpp"
namespace htmr::emr {
// Results retain input order; timing groups preserve first-seen fps order.
std::vector<LocomotionResult> retarget_many(const LocomotionRunner&,const std::vector<HumanMotion>&,int workers=1,int bucket=0);
}
